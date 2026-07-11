use std::{
    collections::HashSet,
    f64::consts::{FRAC_PI_2, PI},
};

use crate::{
    dynamics::{
        attitude::RigidBodyState,
        dynamics::{
            DynamicsState, TranslationalMassState7, TranslationalState6, VariationalState42,
        },
    },
    math::numerics::math::{add3, cross3, dot3, is_finite_vec3, scale3},
    mission::{
        attitude::AttitudeSubsystem,
        comms::CommsSubsystem,
        fov::FovGeometry,
        power::PowerSubsystem,
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::{
            normalized_unit_quat, require_in_open_interval, require_non_negative_finite,
            require_unit_quat, require_unit_vec3,
        },
    },
};
#[rustfmt::skip]
use crate::runtime::state_layout::StateLayout;

const STANDARD_GRAVITY_MPS2: f64 = 9.80665;
/// Maximum UTF-8 bytes retained by one spacecraft hardware/item name.
pub const MAX_SPACECRAFT_ITEM_NAME_BYTES: usize = 128;
/// Maximum items retained by one spacecraft hardware category.
pub const MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY: usize = 256;
/// Maximum payload declarations retained by one spacecraft.
pub const MAX_SPACECRAFT_PAYLOADS: usize = 256;
/// Maximum docking ports retained by one spacecraft.
pub const MAX_SPACECRAFT_DOCKING_PORTS: usize = 64;
/// Maximum allowed magnitude of the dot product between two body axes that are
/// required to be orthogonal (mirrors `AXIS_ORTHOGONALITY_TOLERANCE` in
/// `mission/attitude.rs`, e.g. the CMG gimbal/wheel axis check).
const AXIS_ORTHOGONALITY_TOLERANCE: f64 = 1.0e-9;

pub(crate) fn validate_item_name(name: &str, what: &str) -> LeibnizResult<()> {
    if name.trim().is_empty() {
        return Err(LeibnizError::validation(format!(
            "{what} name must be non-empty"
        )));
    }
    if name.len() > MAX_SPACECRAFT_ITEM_NAME_BYTES {
        return Err(LeibnizError::validation(format!(
            "{what} name has {} UTF-8 bytes, exceeding ceiling {MAX_SPACECRAFT_ITEM_NAME_BYTES}",
            name.len()
        )));
    }
    Ok(())
}

pub(crate) fn has_duplicate_names<'a, T>(
    items: &'a [T],
    name_for: impl Fn(&'a T) -> &'a str,
) -> bool {
    let mut seen = HashSet::with_capacity(items.len());
    for item in items {
        if !seen.insert(name_for(item).trim()) {
            return true;
        }
    }
    false
}

/// First trimmed name that appears more than once in `items`, if any.
fn first_duplicate_name<'a, T>(
    items: &'a [T],
    name_for: impl Fn(&'a T) -> &'a str,
) -> Option<&'a str> {
    let mut seen = HashSet::with_capacity(items.len());
    items
        .iter()
        .map(name_for)
        .map(str::trim)
        .find(|name| !seen.insert(*name))
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct HamiltonianState6 {
    q: [f64; 3],
    p: [f64; 3],
}

impl HamiltonianState6 {
    fn decode(state_vector: &[f64]) -> LeibnizResult<Self> {
        let values: [f64; 6] = state_vector.try_into().map_err(|_| {
            LeibnizError::validation(format!(
                "Hamiltonian6 requires state vector length 6, got {}",
                state_vector.len()
            ))
        })?;

        Ok(Self {
            q: [values[0], values[1], values[2]],
            p: [values[3], values[4], values[5]],
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PhysicalProperties {
    // Configuration/seed mass only. Runtime mass evolution belongs on
    // SpacecraftState::mass_kg when the state layout is TranslationalMass7.
    mass_kg: f64,
    area_m2: f64,
    cd: f64,
    cr: f64,
}

impl PhysicalProperties {
    pub fn new(mass_kg: f64, area_m2: f64, cd: f64, cr: f64) -> LeibnizResult<Self> {
        let properties = Self {
            mass_kg,
            area_m2,
            cd,
            cr,
        };
        properties.validate()?;
        Ok(properties)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.mass_kg.is_finite() || self.mass_kg <= 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft mass_kg must be a finite positive number",
            ));
        }
        if !self.area_m2.is_finite() || self.area_m2 < 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft area_m2 must be a finite non-negative number",
            ));
        }
        if !self.cd.is_finite() || self.cd < 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft cd must be a finite non-negative number",
            ));
        }
        if !self.cr.is_finite() || self.cr < 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft cr must be a finite non-negative number",
            ));
        }
        Ok(())
    }

    pub fn mass_kg(&self) -> f64 {
        self.mass_kg
    }

    pub fn area_m2(&self) -> f64 {
        self.area_m2
    }

    pub fn cd(&self) -> f64 {
        self.cd
    }

    pub fn cr(&self) -> f64 {
        self.cr
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ThrusterSpec {
    name: String,
    position_b: [f64; 3],
    direction_b: [f64; 3],
    max_thrust_n: f64,
    isp_s: f64,
}

impl ThrusterSpec {
    pub fn new(
        name: impl Into<String>,
        position_b: [f64; 3],
        direction_b: [f64; 3],
        max_thrust_n: f64,
        isp_s: f64,
    ) -> LeibnizResult<Self> {
        let direction_b = require_unit_vec3(direction_b, "thruster direction_b")?;
        let spec = Self {
            name: name.into(),
            position_b,
            direction_b,
            max_thrust_n,
            isp_s,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_item_name(&self.name, "thruster")?;
        if !is_finite_vec3(self.position_b) {
            return Err(LeibnizError::validation(
                "thruster position_b components must be finite",
            ));
        }
        if !self.max_thrust_n.is_finite() || self.max_thrust_n < 0.0 {
            return Err(LeibnizError::validation(
                "thruster max_thrust_n must be a finite non-negative number",
            ));
        }
        if !self.isp_s.is_finite() || self.isp_s < 0.0 {
            return Err(LeibnizError::validation(
                "thruster isp_s must be a finite non-negative number",
            ));
        }

        require_unit_vec3(self.direction_b, "thruster direction_b")?;

        Ok(())
    }

    fn force_b_at_validated_throttle(&self, throttle: f64) -> [f64; 3] {
        scale3(self.direction_b, throttle * self.max_thrust_n)
    }

    fn torque_b_at_validated_throttle(&self, throttle: f64) -> [f64; 3] {
        cross3(
            self.position_b,
            self.force_b_at_validated_throttle(throttle),
        )
    }

    fn mass_flow_rate_at_validated_throttle(&self, throttle: f64) -> f64 {
        if throttle == 0.0 || self.max_thrust_n == 0.0 {
            return 0.0;
        }

        (throttle * self.max_thrust_n) / (self.isp_s * STANDARD_GRAVITY_MPS2)
    }

    /// Full-thrust body-frame force used to build internal allocator geometry.
    /// Runtime throttle application remains behind [`PropulsionSystem`]'s
    /// fallible aggregate evaluation.
    pub(crate) fn full_thrust_force_b(&self) -> [f64; 3] {
        self.force_b_at_validated_throttle(1.0)
    }

    /// Full-thrust body-frame torque used to build internal allocator geometry.
    /// Runtime throttle application remains behind [`PropulsionSystem`]'s
    /// fallible aggregate evaluation.
    pub(crate) fn full_thrust_torque_b(&self) -> [f64; 3] {
        self.torque_b_at_validated_throttle(1.0)
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn position_b(&self) -> [f64; 3] {
        self.position_b
    }

    pub fn direction_b(&self) -> [f64; 3] {
        self.direction_b
    }

    pub fn max_thrust_n(&self) -> f64 {
        self.max_thrust_n
    }

    pub fn isp_s(&self) -> f64 {
        self.isp_s
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FuelTank {
    name: String,
    fuel_mass_kg: f64,
}

impl FuelTank {
    pub fn new(name: impl Into<String>, fuel_mass_kg: f64) -> LeibnizResult<Self> {
        let tank = Self {
            name: name.into(),
            fuel_mass_kg,
        };
        tank.validate()?;
        Ok(tank)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_item_name(&self.name, "fuel tank")?;
        if !self.fuel_mass_kg.is_finite() || self.fuel_mass_kg < 0.0 {
            return Err(LeibnizError::validation(
                "fuel tank fuel_mass_kg must be a finite non-negative number",
            ));
        }

        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn fuel_mass_kg(&self) -> f64 {
        self.fuel_mass_kg
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PropulsionSystem {
    tanks: Vec<FuelTank>,
    thrusters: Vec<ThrusterSpec>,
    thruster_tank_map: Vec<usize>,
}

impl PropulsionSystem {
    pub fn new(
        tanks: Vec<FuelTank>,
        thrusters: Vec<ThrusterSpec>,
        thruster_tank_map: Vec<usize>,
    ) -> LeibnizResult<Self> {
        let propulsion = Self {
            tanks,
            thrusters,
            thruster_tank_map,
        };
        propulsion.validate()?;
        Ok(propulsion)
    }

    fn validate_throttles(&self, throttles: &[f64]) -> LeibnizResult<()> {
        if throttles.len() != self.thrusters.len() {
            return Err(LeibnizError::validation(
                "propulsion system throttles length must match thrusters length",
            ));
        }
        for (index, throttle) in throttles.iter().enumerate() {
            if !throttle.is_finite() || !(0.0..=1.0).contains(throttle) {
                return Err(LeibnizError::validation(format!(
                    "propulsion system throttle {index} must be finite and in [0.0, 1.0]"
                )));
            }
        }
        Ok(())
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if self.thrusters.len() > MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY {
            return Err(LeibnizError::validation(format!(
                "propulsion system has {} thrusters, exceeding ceiling {MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY}",
                self.thrusters.len()
            )));
        }
        if self.tanks.len() > MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY {
            return Err(LeibnizError::validation(format!(
                "propulsion system has {} fuel tanks, exceeding ceiling {MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY}",
                self.tanks.len()
            )));
        }
        if self.thrusters.is_empty() {
            return Err(LeibnizError::validation(
                "propulsion system must contain at least one thruster",
            ));
        }
        if self.tanks.is_empty() {
            return Err(LeibnizError::validation(
                "propulsion system must contain at least one fuel tank",
            ));
        }
        if self.thruster_tank_map.len() != self.thrusters.len() {
            return Err(LeibnizError::validation(
                "propulsion system thruster_tank_map must match thrusters length",
            ));
        }
        if has_duplicate_names(&self.thrusters, |thruster| thruster.name.as_str()) {
            return Err(LeibnizError::validation(
                "propulsion system thruster names must be unique",
            ));
        }
        if has_duplicate_names(&self.tanks, |tank| tank.name.as_str()) {
            return Err(LeibnizError::validation(
                "propulsion system tank names must be unique",
            ));
        }

        for tank in &self.tanks {
            tank.validate()?;
        }
        for thruster in &self.thrusters {
            thruster.validate()?;
        }
        for &tank_index in &self.thruster_tank_map {
            if tank_index >= self.tanks.len() {
                return Err(LeibnizError::validation(
                    "propulsion system thruster_tank_map contains an out-of-bounds tank index",
                ));
            }
        }

        Ok(())
    }

    pub fn total_force_b(&self, throttles: &[f64]) -> LeibnizResult<[f64; 3]> {
        self.validate_throttles(throttles)?;
        let force = self
            .thrusters
            .iter()
            .zip(throttles.iter().copied())
            .fold([0.0, 0.0, 0.0], |sum, (thruster, throttle)| {
                add3(sum, thruster.force_b_at_validated_throttle(throttle))
            });
        if !is_finite_vec3(force) {
            return Err(LeibnizError::runtime(
                "propulsion system total force must be finite",
            ));
        }
        Ok(force)
    }

    pub fn total_torque_b(&self, throttles: &[f64]) -> LeibnizResult<[f64; 3]> {
        self.validate_throttles(throttles)?;
        let torque = self.thrusters.iter().zip(throttles.iter().copied()).fold(
            [0.0, 0.0, 0.0],
            |sum, (thruster, throttle)| {
                add3(sum, thruster.torque_b_at_validated_throttle(throttle))
            },
        );
        if !is_finite_vec3(torque) {
            return Err(LeibnizError::runtime(
                "propulsion system total torque must be finite",
            ));
        }
        Ok(torque)
    }

    pub fn total_mass_flow(&self, throttles: &[f64]) -> LeibnizResult<f64> {
        self.validate_throttles(throttles)?;
        let mass_flow = self
            .thrusters
            .iter()
            .zip(throttles.iter().copied())
            .map(|(thruster, throttle)| thruster.mass_flow_rate_at_validated_throttle(throttle))
            .sum::<f64>();
        if !mass_flow.is_finite() || mass_flow < 0.0 {
            return Err(LeibnizError::runtime(
                "propulsion system total mass flow must be finite and non-negative",
            ));
        }
        Ok(mass_flow)
    }

    pub fn total_fuel_mass(&self) -> f64 {
        self.tanks.iter().map(|tank| tank.fuel_mass_kg).sum()
    }

    pub fn tanks(&self) -> &[FuelTank] {
        &self.tanks
    }

    pub fn thrusters(&self) -> &[ThrusterSpec] {
        &self.thrusters
    }

    pub fn thruster_tank_map(&self) -> &[usize] {
        &self.thruster_tank_map
    }
}

/// Docking port fixed to the spacecraft body frame.
///
/// `position_b_m` is the body-frame lever arm in SI meters; `boresight_b` is
/// the outward approach axis and `reference_b` the roll-reference direction,
/// both in the body frame.
#[derive(Debug, Clone, PartialEq)]
pub struct DockingPort {
    name: String,
    position_b_m: [f64; 3],
    boresight_b: [f64; 3],
    reference_b: [f64; 3],
}

impl DockingPort {
    pub fn new(
        name: impl Into<String>,
        position_b_m: [f64; 3],
        boresight_b: [f64; 3],
        reference_b: [f64; 3],
    ) -> LeibnizResult<Self> {
        let boresight_b = require_unit_vec3(boresight_b, "docking port boresight_b")?;
        let reference_b = require_unit_vec3(reference_b, "docking port reference_b")?;
        let port = Self {
            name: name.into(),
            position_b_m,
            boresight_b,
            reference_b,
        };
        port.validate()?;
        Ok(port)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_item_name(&self.name, "docking port")?;
        if !is_finite_vec3(self.position_b_m) {
            return Err(LeibnizError::validation(format!(
                "docking port position_b_m components must be finite, got {:?}",
                self.position_b_m
            )));
        }
        require_unit_vec3(self.boresight_b, "docking port boresight_b")?;
        require_unit_vec3(self.reference_b, "docking port reference_b")?;
        let axis_dot = dot3(self.boresight_b, self.reference_b);
        if axis_dot.abs() > AXIS_ORTHOGONALITY_TOLERANCE {
            return Err(LeibnizError::validation(format!(
                "docking port boresight_b must be orthogonal to reference_b, got dot product \
                 {axis_dot}"
            )));
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn position_b_m(&self) -> [f64; 3] {
        self.position_b_m
    }

    pub fn boresight_b(&self) -> [f64; 3] {
        self.boresight_b
    }

    pub fn reference_b(&self) -> [f64; 3] {
        self.reference_b
    }
}

/// Pointing stability requirement over a sliding window (SI: s, rad/s, rad).
#[derive(Debug, Clone, PartialEq)]
pub struct PointingStabilityRequirement {
    window_s: f64,
    max_rate_rms_rad_s: Option<f64>,
    max_drift_rad: Option<f64>,
}

impl PointingStabilityRequirement {
    pub fn new(
        window_s: f64,
        max_rate_rms_rad_s: Option<f64>,
        max_drift_rad: Option<f64>,
    ) -> LeibnizResult<Self> {
        let requirement = Self {
            window_s,
            max_rate_rms_rad_s,
            max_drift_rad,
        };
        requirement.validate()?;
        Ok(requirement)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.window_s.is_finite() || self.window_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "pointing stability window_s must be a finite positive number, got {}",
                self.window_s
            )));
        }
        if let Some(max_rate_rms_rad_s) = self.max_rate_rms_rad_s
            && (!max_rate_rms_rad_s.is_finite() || max_rate_rms_rad_s <= 0.0)
        {
            return Err(LeibnizError::validation(format!(
                "pointing stability max_rate_rms_rad_s must be a finite positive number, got \
                 {max_rate_rms_rad_s}"
            )));
        }
        if let Some(max_drift_rad) = self.max_drift_rad
            && (!max_drift_rad.is_finite() || max_drift_rad <= 0.0)
        {
            return Err(LeibnizError::validation(format!(
                "pointing stability max_drift_rad must be a finite positive number, got \
                 {max_drift_rad}"
            )));
        }
        if self.max_rate_rms_rad_s.is_none() && self.max_drift_rad.is_none() {
            return Err(LeibnizError::validation(
                "pointing stability requirement must set at least one of max_rate_rms_rad_s or \
                 max_drift_rad",
            ));
        }
        Ok(())
    }

    pub fn window_s(&self) -> f64 {
        self.window_s
    }

    pub fn max_rate_rms_rad_s(&self) -> Option<f64> {
        self.max_rate_rms_rad_s
    }

    pub fn max_drift_rad(&self) -> Option<f64> {
        self.max_drift_rad
    }
}

/// Payload pointing requirement (accuracy in rad, optional stability).
///
/// This mission-layer declaration mirrors (but is deliberately independent
/// of) the analysis-side `StabilityConfig` in
/// `native/core/src/analysis/adcs/pointing.rs`: mission declares the
/// requirement, analysis assesses compliance against telemetry (M11 wires
/// the two together).
#[derive(Debug, Clone, PartialEq)]
pub struct PointingRequirement {
    accuracy_rad: f64,
    stability: Option<PointingStabilityRequirement>,
}

impl PointingRequirement {
    pub fn new(accuracy_rad: f64) -> LeibnizResult<Self> {
        let requirement = Self {
            accuracy_rad,
            stability: None,
        };
        requirement.validate()?;
        Ok(requirement)
    }

    pub fn with_stability(
        mut self,
        stability: PointingStabilityRequirement,
    ) -> LeibnizResult<Self> {
        self.stability = Some(stability);
        self.validate()?;
        Ok(self)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.accuracy_rad.is_finite() || self.accuracy_rad <= 0.0 || self.accuracy_rad >= PI {
            return Err(LeibnizError::validation(format!(
                "pointing requirement accuracy_rad must be a finite positive number strictly \
                 below pi, got {}",
                self.accuracy_rad
            )));
        }
        if let Some(stability) = &self.stability {
            stability.validate()?;
        }
        Ok(())
    }

    pub fn accuracy_rad(&self) -> f64 {
        self.accuracy_rad
    }

    pub fn stability(&self) -> Option<&PointingStabilityRequirement> {
        self.stability.as_ref()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PayloadSpec {
    name: String,
    boresight_b: Option<[f64; 3]>,
    reference_b: Option<[f64; 3]>,
    fov: Option<FovGeometry>,
    pointing: Option<PointingRequirement>,
    power_w: Option<f64>,
}

impl PayloadSpec {
    pub fn new(name: impl Into<String>) -> LeibnizResult<Self> {
        let payload = Self {
            name: name.into(),
            boresight_b: None,
            reference_b: None,
            fov: None,
            pointing: None,
            power_w: None,
        };
        payload.validate()?;
        Ok(payload)
    }

    /// Attaches the optional active-power draw of this payload in W
    /// (P5, finite, at least 0.0 — exactly 0.0 accepted); `None` means
    /// the payload draws no modeled power. Re-runs full spec
    /// validation (the `Spacecraft::with_power` idiom).
    pub fn with_power_w(mut self, power_w: f64) -> LeibnizResult<Self> {
        self.power_w = Some(power_w);
        self.validate()?;
        Ok(self)
    }

    pub fn with_boresight(mut self, boresight_b: [f64; 3]) -> LeibnizResult<Self> {
        self.boresight_b = Some(require_unit_vec3(boresight_b, "payload boresight_b")?);
        self.validate()?;
        Ok(self)
    }

    pub fn with_reference(mut self, reference_b: [f64; 3]) -> LeibnizResult<Self> {
        self.reference_b = Some(require_unit_vec3(reference_b, "payload reference_b")?);
        self.validate()?;
        Ok(self)
    }

    pub fn with_fov(mut self, fov: FovGeometry) -> LeibnizResult<Self> {
        self.fov = Some(fov);
        self.validate()?;
        Ok(self)
    }

    pub fn with_pointing(mut self, pointing: PointingRequirement) -> LeibnizResult<Self> {
        self.pointing = Some(pointing);
        self.validate()?;
        Ok(self)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_item_name(&self.name, "payload")?;
        if let Some(boresight_b) = self.boresight_b {
            require_unit_vec3(boresight_b, "payload boresight_b")?;
        }
        if let Some(reference_b) = self.reference_b {
            let Some(boresight_b) = self.boresight_b else {
                return Err(LeibnizError::validation(
                    "payload reference_b requires boresight_b to be set first (call \
                     with_boresight before with_reference)",
                ));
            };
            require_unit_vec3(reference_b, "payload reference_b")?;
            let axis_dot = dot3(boresight_b, reference_b);
            if axis_dot.abs() > AXIS_ORTHOGONALITY_TOLERANCE {
                return Err(LeibnizError::validation(format!(
                    "payload reference_b must be orthogonal to boresight_b, got dot product \
                     {axis_dot}"
                )));
            }
        }
        if let Some(fov) = &self.fov {
            // Mirror the angle bounds in `SensorSpec::validate`
            // (native/core/src/analysis/coverage/sensor.rs) exactly.
            match fov {
                FovGeometry::Circular { half_angle_rad } => {
                    require_in_open_interval(*half_angle_rad, 0.0, FRAC_PI_2, "half_angle_rad")?;
                }
                FovGeometry::Rectangular {
                    cross_track_rad,
                    along_track_rad,
                } => {
                    require_in_open_interval(*cross_track_rad, 0.0, FRAC_PI_2, "cross_track_rad")?;
                    require_in_open_interval(*along_track_rad, 0.0, FRAC_PI_2, "along_track_rad")?;
                }
            }
        }
        if let Some(pointing) = &self.pointing {
            pointing.validate()?;
        }
        if let Some(power_w) = self.power_w {
            // Exactly 0.0 is accepted: a zero-watt payload contributes
            // a zero channel downstream.
            require_non_negative_finite(power_w, "payload power_w")?;
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn boresight_b(&self) -> Option<[f64; 3]> {
        self.boresight_b
    }

    pub fn reference_b(&self) -> Option<[f64; 3]> {
        self.reference_b
    }

    pub fn fov(&self) -> Option<FovGeometry> {
        self.fov
    }

    pub fn pointing(&self) -> Option<&PointingRequirement> {
        self.pointing.as_ref()
    }

    /// Optional active-power draw in W (P5); `None` means no modeled
    /// power draw.
    ///
    /// P5 params-present rule: a `PayloadDuty` load source built from
    /// this spec contributes only when `power_w` is `Some` —
    /// `power/loads/payload.rs` `PayloadDutySource::from_payload`
    /// returns `None` otherwise.
    pub fn power_w(&self) -> Option<f64> {
        self.power_w
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Spacecraft {
    physical: PhysicalProperties,
    propulsion: Option<PropulsionSystem>,
    payloads: Vec<PayloadSpec>,
    attitude: Option<AttitudeSubsystem>,
    comms: Option<CommsSubsystem>,
    power: Option<PowerSubsystem>,
    docking_ports: Vec<DockingPort>,
}

impl Spacecraft {
    pub fn new(physical: PhysicalProperties) -> LeibnizResult<Self> {
        let spacecraft = Self {
            physical,
            propulsion: None,
            payloads: Vec::new(),
            attitude: None,
            comms: None,
            power: None,
            docking_ports: Vec::new(),
        };
        spacecraft.validate()?;
        Ok(spacecraft)
    }

    pub fn with_propulsion(mut self, propulsion: PropulsionSystem) -> LeibnizResult<Self> {
        self.propulsion = Some(propulsion);
        self.validate()?;
        Ok(self)
    }

    pub fn with_payloads(mut self, payloads: Vec<PayloadSpec>) -> LeibnizResult<Self> {
        self.payloads = payloads;
        self.validate()?;
        Ok(self)
    }

    pub fn with_attitude(mut self, attitude: AttitudeSubsystem) -> LeibnizResult<Self> {
        self.attitude = Some(attitude);
        self.validate()?;
        Ok(self)
    }

    pub fn with_comms(mut self, comms: CommsSubsystem) -> LeibnizResult<Self> {
        self.comms = Some(comms);
        self.validate()?;
        Ok(self)
    }

    pub fn with_power(mut self, power: PowerSubsystem) -> LeibnizResult<Self> {
        self.power = Some(power);
        self.validate()?;
        Ok(self)
    }

    pub fn with_docking_ports(mut self, docking_ports: Vec<DockingPort>) -> LeibnizResult<Self> {
        self.docking_ports = docking_ports;
        self.validate()?;
        Ok(self)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.physical.validate()?;
        if self.payloads.len() > MAX_SPACECRAFT_PAYLOADS {
            return Err(LeibnizError::validation(format!(
                "spacecraft has {} payloads, exceeding ceiling {MAX_SPACECRAFT_PAYLOADS}",
                self.payloads.len()
            )));
        }
        if self.docking_ports.len() > MAX_SPACECRAFT_DOCKING_PORTS {
            return Err(LeibnizError::validation(format!(
                "spacecraft has {} docking ports, exceeding ceiling {MAX_SPACECRAFT_DOCKING_PORTS}",
                self.docking_ports.len()
            )));
        }
        if let Some(propulsion) = &self.propulsion {
            propulsion.validate()?;
        }
        for payload in &self.payloads {
            payload.validate()?;
        }
        if let Some(attitude) = &self.attitude {
            attitude.validate()?;
        }
        if let Some(comms) = &self.comms {
            comms.validate()?;
        }
        if let Some(power) = &self.power {
            power.validate()?;
        }
        for port in &self.docking_ports {
            port.validate()?;
        }
        if has_duplicate_names(&self.docking_ports, |port| port.name.as_str()) {
            let duplicate = first_duplicate_name(&self.docking_ports, |port| port.name.as_str())
                .unwrap_or_default();
            return Err(LeibnizError::validation(format!(
                "spacecraft docking port names must be unique, got duplicate '{duplicate}'"
            )));
        }
        Ok(())
    }

    pub fn physical(&self) -> &PhysicalProperties {
        &self.physical
    }

    pub fn propulsion(&self) -> Option<&PropulsionSystem> {
        self.propulsion.as_ref()
    }

    pub fn payloads(&self) -> &[PayloadSpec] {
        &self.payloads
    }

    pub fn attitude(&self) -> Option<&AttitudeSubsystem> {
        self.attitude.as_ref()
    }

    pub fn comms(&self) -> Option<&CommsSubsystem> {
        self.comms.as_ref()
    }

    pub fn power(&self) -> Option<&PowerSubsystem> {
        self.power.as_ref()
    }

    pub fn docking_ports(&self) -> &[DockingPort] {
        &self.docking_ports
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum TimeTag {
    EphemerisTime(f64),
    RelativeSeconds(f64),
    Nondimensional(f64),
}

impl TimeTag {
    fn validate(&self) -> LeibnizResult<()> {
        let value = match self {
            Self::EphemerisTime(value)
            | Self::RelativeSeconds(value)
            | Self::Nondimensional(value) => value,
        };
        if !value.is_finite() {
            return Err(LeibnizError::validation(
                "spacecraft state time must be finite",
            ));
        }
        Ok(())
    }

    /// Resolve a request-bound physical epoch using the same semantics for
    /// propagation and objective planning.
    ///
    /// A scenario epoch anchors `RelativeSeconds(0)`. Non-zero relative tags
    /// at the request boundary are rejected because the scenario state and
    /// environment are prepared at that anchor. Nondimensional tags require a
    /// separate nondimensional time scale and therefore cannot enter a
    /// physical-seconds operation.
    pub(crate) fn physical_request_epoch(
        &self,
        scenario_epoch: Option<f64>,
        operation: &str,
    ) -> LeibnizResult<f64> {
        self.validate()?;
        match (self, scenario_epoch) {
            (Self::EphemerisTime(epoch), Some(anchor)) => {
                if (*epoch - anchor).abs() > f64::EPSILON {
                    return Err(LeibnizError::validation(format!(
                        "{operation} scenario epoch_et must match an EphemerisTime initial-state epoch"
                    )));
                }
                Ok(*epoch)
            }
            (Self::EphemerisTime(epoch), None) => Ok(*epoch),
            (Self::RelativeSeconds(offset), Some(anchor)) => {
                if offset.abs() > f64::EPSILON {
                    return Err(LeibnizError::validation(format!(
                        "{operation} scenario epoch_et requires RelativeSeconds initial-state time to be 0.0 at the request boundary"
                    )));
                }
                Ok(anchor)
            }
            (Self::RelativeSeconds(offset), None) => Ok(*offset),
            (Self::Nondimensional(_), _) => Err(LeibnizError::validation(format!(
                "{operation} uses physical seconds and does not accept a Nondimensional initial-state time"
            ))),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameSemantics {
    PhysicalCartesian,
    RotatingNondimensional,
    HamiltonianCanonical,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FrameSpec {
    name: String,
    semantics: FrameSemantics,
}

impl FrameSpec {
    pub fn physical(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            semantics: FrameSemantics::PhysicalCartesian,
        }
    }

    pub fn rotating_nondimensional(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            semantics: FrameSemantics::RotatingNondimensional,
        }
    }

    pub fn hamiltonian(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            semantics: FrameSemantics::HamiltonianCanonical,
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation(
                "spacecraft state frame name must be non-empty",
            ));
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn semantics(&self) -> FrameSemantics {
        self.semantics
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpacecraftState {
    time: TimeTag,
    frame: FrameSpec,
    state_layout: StateLayout,
    position: [f64; 3],
    velocity: [f64; 3],
    mass_kg: Option<f64>,
    attitude: Option<[f64; 4]>,
    angular_rate: Option<[f64; 3]>,
    additional_state: Vec<f64>,
}

impl SpacecraftState {
    pub fn translational(
        time: TimeTag,
        frame: FrameSpec,
        position: [f64; 3],
        velocity: [f64; 3],
    ) -> LeibnizResult<Self> {
        let state = Self {
            time,
            frame,
            state_layout: StateLayout::Translational6,
            position,
            velocity,
            mass_kg: None,
            attitude: None,
            angular_rate: None,
            additional_state: Vec::new(),
        };
        state.validate()?;
        Ok(state)
    }

    pub fn translational_mass(
        time: TimeTag,
        frame: FrameSpec,
        position: [f64; 3],
        velocity: [f64; 3],
        mass_kg: f64,
    ) -> LeibnizResult<Self> {
        let state = Self {
            time,
            frame,
            state_layout: StateLayout::TranslationalMass7,
            position,
            velocity,
            mass_kg: Some(mass_kg),
            attitude: None,
            angular_rate: None,
            additional_state: Vec::new(),
        };
        state.validate()?;
        Ok(state)
    }

    pub fn hamiltonian(
        time: TimeTag,
        frame: FrameSpec,
        q: [f64; 3],
        p: [f64; 3],
    ) -> LeibnizResult<Self> {
        let state = Self {
            time,
            frame,
            state_layout: StateLayout::Hamiltonian6,
            position: q,
            velocity: p,
            mass_kg: None,
            attitude: None,
            angular_rate: None,
            additional_state: Vec::new(),
        };
        state.validate()?;
        Ok(state)
    }

    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn rigid_body(
        time: TimeTag,
        frame: FrameSpec,
        layout: RigidBodyLayout,
        translational_km: Option<([f64; 3], [f64; 3])>,
        mass_kg: Option<f64>,
        attitude_q_bi: [f64; 4],
        angular_rate_rad_s: [f64; 3],
        wheel_momenta_nms: Vec<f64>,
        gimbal_angles_rad: Vec<f64>,
    ) -> LeibnizResult<Self> {
        let attitude_q_bi = normalized_unit_quat(attitude_q_bi, "RigidBody attitude quaternion")?;
        let (position, velocity) = match (layout.coupled(), translational_km) {
            (true, Some((position, velocity))) => (position, velocity),
            (true, None) => {
                return Err(LeibnizError::validation(
                    "coupled RigidBody layouts require translational_km position and velocity",
                ));
            }
            (false, None) => ([0.0; 3], [0.0; 3]),
            (false, Some(_)) => {
                return Err(LeibnizError::validation(
                    "attitude-only RigidBody layouts must not supply translational_km",
                ));
            }
        };
        match (layout.has_mass(), mass_kg) {
            (true, None) => {
                return Err(LeibnizError::validation(
                    "RigidBody layouts with a mass block require mass_kg",
                ));
            }
            (false, Some(_)) => {
                return Err(LeibnizError::validation(
                    "RigidBody layouts without a mass block must not supply mass_kg",
                ));
            }
            _ => {}
        }

        if wheel_momenta_nms.len() != layout.wheel_count() {
            return Err(LeibnizError::validation(format!(
                "RigidBody wheel_momenta_nms length {} does not match layout wheel count {}",
                wheel_momenta_nms.len(),
                layout.wheel_count()
            )));
        }
        if gimbal_angles_rad.len() != layout.gimbal_count() {
            return Err(LeibnizError::validation(format!(
                "RigidBody gimbal_angles_rad length {} does not match layout gimbal count {}",
                gimbal_angles_rad.len(),
                layout.gimbal_count()
            )));
        }

        let mut additional_state =
            Vec::with_capacity(wheel_momenta_nms.len() + gimbal_angles_rad.len());
        additional_state.extend_from_slice(&wheel_momenta_nms);
        additional_state.extend_from_slice(&gimbal_angles_rad);

        let state = Self {
            time,
            frame,
            state_layout: StateLayout::RigidBody(layout),
            position,
            velocity,
            mass_kg,
            attitude: Some(attitude_q_bi),
            angular_rate: Some(angular_rate_rad_s),
            additional_state,
        };
        state.validate()?;
        Ok(state)
    }

    pub fn from_state_vector(
        time: TimeTag,
        frame: FrameSpec,
        state_layout: StateLayout,
        state_vector: Vec<f64>,
    ) -> LeibnizResult<Self> {
        match state_layout {
            StateLayout::Translational6 => {
                let state = TranslationalState6::decode(&state_vector)?;
                Self::translational(time, frame, state.position, state.velocity)
            }
            StateLayout::TranslationalMass7 => {
                let state = TranslationalMassState7::decode(&state_vector)?;
                Self::translational_mass(
                    time,
                    frame,
                    state.translational.position,
                    state.translational.velocity,
                    state.mass_kg,
                )
            }
            StateLayout::Variational42 => {
                let state = VariationalState42::decode(&state_vector)?;
                let spacecraft_state = Self {
                    time,
                    frame,
                    state_layout: StateLayout::Variational42,
                    position: state.base.position,
                    velocity: state.base.velocity,
                    mass_kg: None,
                    attitude: None,
                    angular_rate: None,
                    additional_state: state.stm_flat.to_vec(),
                };
                spacecraft_state.validate()?;
                Ok(spacecraft_state)
            }
            StateLayout::Hamiltonian6 => {
                let state = HamiltonianState6::decode(&state_vector)?;
                Self::hamiltonian(time, frame, state.q, state.p)
            }
            StateLayout::RigidBody(layout) => {
                let state = RigidBodyState::decode(layout, &state_vector)?;
                let translational_km = layout
                    .coupled()
                    .then_some((state.position_km, state.velocity_km_s));
                Self::rigid_body(
                    time,
                    frame,
                    layout,
                    translational_km,
                    state.mass_kg,
                    state.q_bi,
                    state.omega_b_rad_s,
                    state.wheel_momenta_nms,
                    state.gimbal_angles_rad,
                )
            }
            StateLayout::Arbitrary => Err(LeibnizError::validation(
                "Arbitrary state layout is internal-only and cannot be constructed via the public spacecraft state API",
            )),
        }
    }

    pub fn to_state_vector(&self) -> Vec<f64> {
        let mut state = Vec::with_capacity(self.state_vector_len());
        self.append_state_vector_to(&mut state);
        state
    }

    /// Canonical flat-state width without allocating a temporary vector.
    pub fn state_vector_len(&self) -> usize {
        self.state_layout
            .expected_dim()
            .unwrap_or_else(|| self.arbitrary_dim())
    }

    /// Append the canonical flat-state encoding to an existing buffer.
    ///
    /// Output adapters use this to build a single rectangular allocation
    /// instead of allocating one temporary row per retained sample.
    pub fn append_state_vector_to(&self, state: &mut Vec<f64>) {
        match self.state_layout {
            StateLayout::Translational6 => {
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
            }
            StateLayout::TranslationalMass7 => {
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                if let Some(mass_kg) = self.mass_kg {
                    state.push(mass_kg);
                }
            }
            StateLayout::Variational42 => {
                state.extend_from_slice(&self.additional_state);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
            }
            StateLayout::Hamiltonian6 => {
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
            }
            StateLayout::RigidBody(layout) => {
                // Canonical flat order: [r, v] [m] [q, omega] [h_wheels]
                // [delta_gimbals]; attitude-only drops the leading blocks.
                // Emits exactly the fields that are present; validate()
                // rejects any layout/field mismatch via the dim check.
                if layout.coupled() {
                    state.extend_from_slice(&self.position);
                    state.extend_from_slice(&self.velocity);
                    if let Some(mass_kg) = self.mass_kg {
                        state.push(mass_kg);
                    }
                }
                if let Some(attitude) = self.attitude {
                    state.extend_from_slice(&attitude);
                }
                if let Some(angular_rate) = self.angular_rate {
                    state.extend_from_slice(&angular_rate);
                }
                state.extend_from_slice(&self.additional_state);
            }
            StateLayout::Arbitrary => {
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state.extend_from_slice(&self.additional_state);
            }
        }
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.time.validate()?;
        self.frame.validate()?;
        self.validate_layout_fields()?;
        let state_vector = self.to_state_vector();
        if let Some(expected_dim) = self.state_layout.expected_dim()
            && state_vector.len() != expected_dim
        {
            return Err(LeibnizError::validation(format!(
                "{:?} requires {} encoded values, got {}",
                self.state_layout,
                expected_dim,
                state_vector.len()
            )));
        }
        for value in state_vector {
            if !value.is_finite() {
                return Err(LeibnizError::validation(
                    "spacecraft state vector values must be finite",
                ));
            }
        }
        Ok(())
    }

    pub fn expected_dim(&self) -> Option<usize> {
        self.state_layout.expected_dim()
    }

    pub fn time(&self) -> &TimeTag {
        &self.time
    }

    pub fn frame(&self) -> &FrameSpec {
        &self.frame
    }

    pub fn state_layout(&self) -> StateLayout {
        self.state_layout
    }

    pub fn mass_kg(&self) -> Option<f64> {
        self.mass_kg
    }

    pub fn attitude(&self) -> Option<[f64; 4]> {
        self.attitude
    }

    pub fn angular_rate(&self) -> Option<[f64; 3]> {
        self.angular_rate
    }

    pub fn additional_state(&self) -> &[f64] {
        &self.additional_state
    }

    pub fn translational_components(&self) -> LeibnizResult<([f64; 3], [f64; 3])> {
        match self.state_layout {
            StateLayout::Translational6
            | StateLayout::TranslationalMass7
            | StateLayout::Variational42 => Ok((self.position, self.velocity)),
            StateLayout::RigidBody(layout) => {
                if layout.coupled() {
                    Ok((self.position, self.velocity))
                } else {
                    Err(LeibnizError::validation(
                        "attitude-only rigid-body states do not carry translational components",
                    ))
                }
            }
            StateLayout::Hamiltonian6 => Err(LeibnizError::validation(
                "Hamiltonian6 states do not expose translational position/velocity semantics",
            )),
            StateLayout::Arbitrary => Err(LeibnizError::validation(
                "Arbitrary states do not expose translational position/velocity semantics",
            )),
        }
    }

    pub fn hamiltonian_coordinates(&self) -> LeibnizResult<([f64; 3], [f64; 3])> {
        match self.state_layout {
            StateLayout::Hamiltonian6 => Ok((self.position, self.velocity)),
            _ => Err(LeibnizError::validation(
                "Hamiltonian coordinates are only available for Hamiltonian6 states",
            )),
        }
    }

    fn arbitrary_dim(&self) -> usize {
        6 + self.additional_state.len()
    }

    fn validate_layout_fields(&self) -> LeibnizResult<()> {
        match self.state_layout {
            StateLayout::Translational6 => {
                if self.mass_kg.is_some()
                    || self.attitude.is_some()
                    || self.angular_rate.is_some()
                    || !self.additional_state.is_empty()
                {
                    return Err(LeibnizError::validation(
                        "Translational6 only supports position and velocity",
                    ));
                }
            }
            StateLayout::TranslationalMass7 => {
                let mass_kg = self.mass_kg.ok_or_else(|| {
                    LeibnizError::validation("TranslationalMass7 requires mass_kg")
                })?;
                if !mass_kg.is_finite() || mass_kg <= 0.0 {
                    return Err(LeibnizError::validation(
                        "TranslationalMass7 mass_kg must be a finite positive number",
                    ));
                }
                if self.attitude.is_some()
                    || self.angular_rate.is_some()
                    || !self.additional_state.is_empty()
                {
                    return Err(LeibnizError::validation(
                        "TranslationalMass7 only supports mass_kg beyond position and velocity",
                    ));
                }
            }
            StateLayout::Variational42 => {
                if self.mass_kg.is_some() || self.attitude.is_some() || self.angular_rate.is_some()
                {
                    return Err(LeibnizError::validation(
                        "Variational42 encodes its augmented state in additional_state only",
                    ));
                }
                if self.additional_state.len() != 36 {
                    return Err(LeibnizError::validation(format!(
                        "Variational42 requires a 36-element additional_state, got {}",
                        self.additional_state.len()
                    )));
                }
            }
            StateLayout::Hamiltonian6 => {
                if self.mass_kg.is_some()
                    || self.attitude.is_some()
                    || self.angular_rate.is_some()
                    || !self.additional_state.is_empty()
                {
                    return Err(LeibnizError::validation(
                        "Hamiltonian6 only supports q1,q2,q3,p1,p2,p3 coordinates",
                    ));
                }
            }
            StateLayout::RigidBody(layout) => {
                let attitude = self.attitude.ok_or_else(|| {
                    LeibnizError::validation(
                        "RigidBody states require an attitude quaternion [qw, qx, qy, qz]",
                    )
                })?;
                require_unit_quat(attitude, "RigidBody attitude quaternion")?;
                let angular_rate = self.angular_rate.ok_or_else(|| {
                    LeibnizError::validation("RigidBody states require an angular rate (rad/s)")
                })?;
                if !is_finite_vec3(angular_rate) {
                    return Err(LeibnizError::validation(
                        "RigidBody angular rate components must be finite",
                    ));
                }
                match (layout.has_mass(), self.mass_kg) {
                    (true, Some(mass_kg)) => {
                        if !mass_kg.is_finite() || mass_kg <= 0.0 {
                            return Err(LeibnizError::validation(
                                "RigidBody mass_kg must be a finite positive number",
                            ));
                        }
                    }
                    (true, None) => {
                        return Err(LeibnizError::validation(
                            "RigidBody layouts with a mass block require mass_kg",
                        ));
                    }
                    (false, Some(_)) => {
                        return Err(LeibnizError::validation(
                            "RigidBody layouts without a mass block must not carry mass_kg",
                        ));
                    }
                    (false, None) => {}
                }
                let expected_additional = layout.wheel_count() + layout.gimbal_count();
                if self.additional_state.len() != expected_additional {
                    return Err(LeibnizError::validation(format!(
                        "RigidBody requires {} additional_state values (wheel momenta \
                         followed by gimbal angles), got {}",
                        expected_additional,
                        self.additional_state.len()
                    )));
                }
                if !layout.coupled() && (self.position != [0.0; 3] || self.velocity != [0.0; 3]) {
                    return Err(LeibnizError::validation(
                        "attitude-only RigidBody states must store zero position and velocity",
                    ));
                }
                if self.frame.semantics() != FrameSemantics::PhysicalCartesian {
                    return Err(LeibnizError::validation(
                        "RigidBody states require FrameSemantics::PhysicalCartesian",
                    ));
                }
            }
            StateLayout::Arbitrary => {
                if self.mass_kg.is_some() || self.attitude.is_some() || self.angular_rate.is_some()
                {
                    return Err(LeibnizError::validation(
                        "Arbitrary states carry only an explicit raw state vector on the closed public path",
                    ));
                }
            }
        }

        match (self.state_layout, self.frame.semantics()) {
            (StateLayout::Hamiltonian6, FrameSemantics::HamiltonianCanonical) => {}
            (StateLayout::Hamiltonian6, _) => {
                return Err(LeibnizError::validation(
                    "Hamiltonian6 requires FrameSemantics::HamiltonianCanonical",
                ));
            }
            (_, FrameSemantics::HamiltonianCanonical) => {
                return Err(LeibnizError::validation(
                    "FrameSemantics::HamiltonianCanonical is reserved for Hamiltonian6 states",
                ));
            }
            _ => {}
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::{
        dynamics::{DynamicsState, TranslationalState6, VariationalState42},
        trajectory::TrajectoryMetadata,
    };
    const MASS_FLOW_TOLERANCE: f64 = 1.0e-12;

    #[test]
    fn physical_request_epoch_has_one_ephemeris_relative_and_nondimensional_policy() {
        assert_eq!(
            TimeTag::EphemerisTime(1_000.0)
                .physical_request_epoch(Some(1_000.0), "test")
                .unwrap(),
            1_000.0
        );
        assert_eq!(
            TimeTag::RelativeSeconds(0.0)
                .physical_request_epoch(Some(1_000.0), "test")
                .unwrap(),
            1_000.0
        );
        assert!(
            TimeTag::RelativeSeconds(1.0)
                .physical_request_epoch(Some(1_000.0), "test")
                .is_err()
        );
        assert!(
            TimeTag::Nondimensional(0.0)
                .physical_request_epoch(Some(1_000.0), "test")
                .is_err()
        );
    }

    fn physical_properties() -> PhysicalProperties {
        PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties should build")
    }

    fn thruster(
        name: &str,
        position_b: [f64; 3],
        direction_b: [f64; 3],
        max_thrust_n: f64,
        isp_s: f64,
    ) -> ThrusterSpec {
        ThrusterSpec {
            name: name.to_string(),
            position_b,
            direction_b,
            max_thrust_n,
            isp_s,
        }
    }

    fn tank(name: &str, fuel_mass_kg: f64) -> FuelTank {
        FuelTank {
            name: name.to_string(),
            fuel_mass_kg,
        }
    }

    fn propulsion_system() -> PropulsionSystem {
        PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![thruster("t1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 250.0)],
            thruster_tank_map: vec![0],
        }
    }

    #[test]
    fn propulsion_and_payload_caps_accept_exact_and_reject_plus_one() {
        let thrusters = (0..MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY)
            .map(|index| {
                thruster(
                    &format!("thruster-{index}"),
                    [0.0; 3],
                    [1.0, 0.0, 0.0],
                    1.0,
                    200.0,
                )
            })
            .collect::<Vec<_>>();
        PropulsionSystem::new(
            vec![tank("main", 10.0)],
            thrusters.clone(),
            vec![0; thrusters.len()],
        )
        .expect("the exact thruster category ceiling should validate");
        let mut too_many_thrusters = thrusters;
        too_many_thrusters.push(thruster(
            "thruster-over",
            [0.0; 3],
            [1.0, 0.0, 0.0],
            1.0,
            200.0,
        ));
        assert!(
            PropulsionSystem::new(
                vec![tank("main", 10.0)],
                too_many_thrusters.clone(),
                vec![0; too_many_thrusters.len()],
            )
            .is_err()
        );

        let payloads = (0..MAX_SPACECRAFT_PAYLOADS)
            .map(|index| PayloadSpec::new(format!("payload-{index}")).expect("valid payload"))
            .collect::<Vec<_>>();
        Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_payloads(payloads.clone())
            .expect("the exact payload ceiling should validate");
        let mut too_many_payloads = payloads;
        too_many_payloads.push(PayloadSpec::new("payload-over").expect("valid payload"));
        assert!(
            Spacecraft::new(physical_properties())
                .expect("spacecraft should build")
                .with_payloads(too_many_payloads)
                .is_err()
        );
    }

    fn translational_state() -> SpacecraftState {
        SpacecraftState::translational(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.7, 0.0],
        )
        .expect("translational state should build")
    }

    fn assert_vec3_close(actual: [f64; 3], expected: [f64; 3]) {
        for i in 0..3 {
            assert!(
                (actual[i] - expected[i]).abs() < 1.0e-12,
                "component {i} mismatch: actual={}, expected={}",
                actual[i],
                expected[i]
            );
        }
    }

    #[test]
    fn thruster_spec_validate_accepts_valid_values() {
        let spec = thruster("main", [1.0, 2.0, 3.0], [0.0, 1.0, 0.0], 0.5, 300.0);

        assert!(spec.validate().is_ok());
    }

    #[test]
    fn thruster_constructor_stores_canonical_unit_direction() {
        let spec = ThrusterSpec::new(
            "main",
            [1.0, 2.0, 3.0],
            [1.0 + 5.0e-10, 0.0, 0.0],
            0.5,
            300.0,
        )
        .expect("near-unit thruster direction should be canonicalized");

        assert_eq!(spec.direction_b(), [1.0, 0.0, 0.0]);
    }

    #[test]
    fn thruster_spec_validate_rejects_zero_direction() {
        let spec = thruster("main", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0.5, 300.0);

        assert!(spec.validate().is_err());
    }

    #[test]
    fn thruster_spec_validate_rejects_negative_thrust() {
        let spec = thruster("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], -0.5, 300.0);

        assert!(spec.validate().is_err());
    }

    #[test]
    fn thruster_spec_validate_rejects_empty_name() {
        let spec = thruster("   ", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.5, 300.0);

        assert!(spec.validate().is_err());
    }

    #[test]
    fn payload_spec_validate_rejects_empty_name() {
        let spec = PayloadSpec {
            name: "   ".to_string(),
            boresight_b: None,
            reference_b: None,
            fov: None,
            pointing: None,
            power_w: None,
        };

        assert!(spec.validate().is_err());
    }

    #[test]
    fn thruster_spec_full_thrust_force_and_torque_follow_body_frame_geometry() {
        let spec = thruster("main", [2.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0, 300.0);

        assert_vec3_close(spec.full_thrust_force_b(), [0.0, 10.0, 0.0]);
        assert_vec3_close(spec.full_thrust_torque_b(), [0.0, 0.0, 20.0]);
    }

    #[test]
    fn propulsion_system_mass_flow_rate_matches_known_value() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![thruster(
                "main",
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                4.0,
                200.0,
            )],
            thruster_tank_map: vec![0],
        };
        let expected = 1.0 / (200.0 * 9.80665);

        assert!((system.total_mass_flow(&[0.25]).unwrap() - expected).abs() < MASS_FLOW_TOLERANCE);
    }

    #[test]
    fn fuel_tank_validate_accepts_valid_values() {
        let tank = tank("main", 25.0);

        assert!(tank.validate().is_ok());
    }

    #[test]
    fn fuel_tank_validate_rejects_invalid_values() {
        let tank = tank("", -1.0);

        assert!(tank.validate().is_err());
    }

    #[test]
    fn propulsion_system_validate_rejects_out_of_bounds_tank_index() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![thruster("t1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 250.0)],
            thruster_tank_map: vec![1],
        };

        assert!(system.validate().is_err());
    }

    #[test]
    fn propulsion_system_validate_rejects_duplicate_thruster_names() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![
                thruster("dup", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 250.0),
                thruster("dup", [0.0, 1.0, 0.0], [0.0, 1.0, 0.0], 2.0, 250.0),
            ],
            thruster_tank_map: vec![0, 0],
        };

        assert!(system.validate().is_err());
    }

    #[test]
    fn propulsion_system_validate_rejects_duplicate_tank_names() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0), tank("main", 3.0)],
            thrusters: vec![thruster("t1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 250.0)],
            thruster_tank_map: vec![0],
        };

        assert!(system.validate().is_err());
    }

    #[test]
    fn propulsion_system_validate_rejects_empty_thruster_list() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: Vec::new(),
            thruster_tank_map: Vec::new(),
        };

        assert!(system.validate().is_err());
    }

    #[test]
    fn propulsion_system_total_force_b_sums_thruster_vectors() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![
                thruster("tx", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0, 250.0),
                thruster("ty", [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 8.0, 250.0),
            ],
            thruster_tank_map: vec![0, 0],
        };

        assert_vec3_close(system.total_force_b(&[0.5, 0.25]).unwrap(), [5.0, 2.0, 0.0]);
    }

    #[test]
    fn propulsion_totals_reject_invalid_throttles_instead_of_clamping() {
        let system = propulsion_system();

        for throttle in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
            assert!(system.total_force_b(&[throttle]).is_err());
            assert!(system.total_torque_b(&[throttle]).is_err());
            assert!(system.total_mass_flow(&[throttle]).is_err());
        }
    }

    #[test]
    fn propulsion_system_total_torque_b_sums_cross_products() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![
                thruster("a", [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], 2.0, 250.0),
                thruster("b", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 3.0, 250.0),
            ],
            thruster_tank_map: vec![0, 0],
        };

        assert_vec3_close(system.total_torque_b(&[1.0, 1.0]).unwrap(), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn propulsion_system_total_mass_flow_and_fuel_mass_sum_component_values() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0), tank("acs", 3.0)],
            thrusters: vec![
                thruster("a", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2.0, 200.0),
                thruster("b", [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 4.0, 100.0),
            ],
            thruster_tank_map: vec![0, 1],
        };
        let expected_mass_flow = 1.0 / (200.0 * 9.80665) + 2.0 / (100.0 * 9.80665);

        assert!(
            (system.total_mass_flow(&[0.5, 0.5]).unwrap() - expected_mass_flow).abs()
                < MASS_FLOW_TOLERANCE
        );
        assert!((system.total_fuel_mass() - 15.0).abs() < MASS_FLOW_TOLERANCE);
    }

    #[test]
    fn propulsion_total_mass_flow_rejects_nonfinite_result() {
        let system = PropulsionSystem {
            tanks: vec![tank("main", 12.0)],
            thrusters: vec![thruster("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 0.0)],
            thruster_tank_map: vec![0],
        };

        let error = system
            .total_mass_flow(&[1.0])
            .expect_err("non-finite mass flow must not be returned as success");

        assert!(error.to_string().contains("mass flow"));
    }

    #[test]
    fn spacecraft_new_defaults_to_no_subsystems() {
        let spacecraft = Spacecraft::new(physical_properties()).expect("spacecraft should build");

        assert!(spacecraft.propulsion.is_none());
        assert!(spacecraft.payloads.is_empty());
    }

    #[test]
    fn spacecraft_with_propulsion_carries_spec_through() {
        let propulsion = propulsion_system();

        let spacecraft = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_propulsion(propulsion.clone())
            .expect("spacecraft should accept valid propulsion");

        assert_eq!(spacecraft.propulsion, Some(propulsion));
    }

    #[test]
    fn spacecraft_validate_catches_invalid_subsystem_specs() {
        let err = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_propulsion(PropulsionSystem {
                tanks: vec![tank("main", 10.0)],
                thrusters: vec![thruster("", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 1.0, 200.0)],
                thruster_tank_map: vec![0],
            })
            .expect_err("invalid propulsion should fail during closed construction");

        assert!(err.to_string().contains("thruster name"));

        let err = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_payloads(vec![PayloadSpec {
                name: String::new(),
                boresight_b: None,
                reference_b: None,
                fov: None,
                pointing: None,
                power_w: None,
            }])
            .expect_err("invalid payload should fail during closed construction");

        assert!(err.to_string().contains("payload name"));
    }

    #[test]
    fn translational_state_uses_shared_state_layout() {
        let state = translational_state();

        assert_eq!(
            state.state_layout,
            crate::runtime::state_layout::StateLayout::Translational6
        );
    }

    #[test]
    fn trajectory_metadata_and_spacecraft_state_share_layout_type() {
        fn assert_shared_layout_type(
            _: crate::runtime::state_layout::StateLayout,
            _: crate::runtime::state_layout::StateLayout,
        ) {
        }

        let state = translational_state();
        let metadata = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: crate::runtime::state_layout::StateLayout::Translational6,
            accepted_steps: 10,
            rejected_steps: 0,
        };

        assert_shared_layout_type(state.state_layout, metadata.state_layout);
    }

    #[test]
    fn translational_mass_constructor_round_trips_through_state_vector() {
        let state = SpacecraftState::translational_mass(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("J2000"),
            [7000.0, 1.0, -2.0],
            [0.1, 7.4, -0.3],
            512.5,
        )
        .expect("translational mass state should build");

        assert_eq!(
            state.state_layout,
            crate::runtime::state_layout::StateLayout::TranslationalMass7
        );
        assert_eq!(state.mass_kg, Some(512.5));
        assert_eq!(
            state.to_state_vector(),
            vec![7000.0, 1.0, -2.0, 0.1, 7.4, -0.3, 512.5]
        );

        let round_tripped = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::TranslationalMass7,
            state.to_state_vector(),
        )
        .expect("mass state should round-trip");

        assert_eq!(round_tripped, state);
    }

    #[test]
    fn public_state_vector_construction_rejects_arbitrary_layout() {
        let err = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Arbitrary,
            vec![7000.0, 1.0, -2.0, 0.1, 7.4, -0.3, 9.0, 10.0],
        )
        .expect_err("public arbitrary state construction should be rejected");

        assert!(err.to_string().contains("Arbitrary"));
    }

    #[test]
    fn hamiltonian_constructor_round_trips_through_state_vector() {
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 2.0, 3.0],
            [4.0, 5.0, 6.0],
        )
        .expect("hamiltonian state should build");

        assert_eq!(
            state.state_layout,
            crate::runtime::state_layout::StateLayout::Hamiltonian6
        );
        assert_eq!(state.to_state_vector(), vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        let (q, p) = state
            .hamiltonian_coordinates()
            .expect("hamiltonian state should expose canonical coordinates");
        assert_eq!(q, [1.0, 2.0, 3.0]);
        assert_eq!(p, [4.0, 5.0, 6.0]);
        assert_eq!(state.expected_dim(), Some(6));
    }

    #[test]
    fn from_state_vector_decodes_supported_layouts_explicitly() {
        let translational = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        )
        .expect("translational state should decode");
        assert_eq!(
            translational.state_layout,
            crate::runtime::state_layout::StateLayout::Translational6
        );
        assert_eq!(translational.mass_kg, None);
        assert!(translational.additional_state.is_empty());

        let translational_mass = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::TranslationalMass7,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 250.0],
        )
        .expect("translational mass state should decode");
        assert_eq!(
            translational_mass.state_layout,
            crate::runtime::state_layout::StateLayout::TranslationalMass7
        );
        assert_eq!(translational_mass.mass_kg, Some(250.0));
        assert!(translational_mass.additional_state.is_empty());

        let variational = VariationalState42::with_identity_stm(TranslationalState6 {
            position: [7.0, 8.0, 9.0],
            velocity: [0.7, 0.8, 0.9],
        });
        let decoded = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Variational42,
            variational.encode(),
        )
        .expect("variational state should decode");
        assert_eq!(
            decoded.state_layout,
            crate::runtime::state_layout::StateLayout::Variational42
        );
        assert_eq!(decoded.position, [7.0, 8.0, 9.0]);
        assert_eq!(decoded.velocity, [0.7, 0.8, 0.9]);
        assert_eq!(decoded.additional_state, variational.stm_flat.to_vec());
    }

    #[test]
    fn from_state_vector_decodes_hamiltonian_layout_explicitly() {
        let state = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            crate::runtime::state_layout::StateLayout::Hamiltonian6,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        )
        .expect("hamiltonian raw vectors should decode explicitly");

        assert_eq!(
            state.state_layout,
            crate::runtime::state_layout::StateLayout::Hamiltonian6
        );
        assert_eq!(state.to_state_vector(), vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
    }

    #[test]
    fn from_state_vector_rejects_short_hamiltonian_layout_without_panicking() {
        let err = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            crate::runtime::state_layout::StateLayout::Hamiltonian6,
            vec![1.0, 2.0, 3.0, 4.0, 5.0],
        )
        .expect_err("short Hamiltonian6 vectors should fail validation");

        assert!(err.to_string().contains("length 6"));
    }

    #[test]
    fn validate_rejects_layout_field_mismatches() {
        let err = SpacecraftState {
            time: TimeTag::RelativeSeconds(0.0),
            frame: FrameSpec::physical("J2000"),
            state_layout: crate::runtime::state_layout::StateLayout::TranslationalMass7,
            position: [1.0, 2.0, 3.0],
            velocity: [4.0, 5.0, 6.0],
            mass_kg: None,
            attitude: None,
            angular_rate: None,
            additional_state: Vec::new(),
        }
        .validate()
        .expect_err("missing mass should fail validation");
        assert!(err.to_string().contains("mass"));

        let err = SpacecraftState {
            time: TimeTag::RelativeSeconds(0.0),
            frame: FrameSpec::physical("J2000"),
            state_layout: crate::runtime::state_layout::StateLayout::Translational6,
            position: [1.0, 2.0, 3.0],
            velocity: [4.0, 5.0, 6.0],
            mass_kg: Some(100.0),
            attitude: None,
            angular_rate: None,
            additional_state: Vec::new(),
        }
        .validate()
        .expect_err("extra mass should fail validation for translational layout");
        assert!(err.to_string().contains("Translational6"));

        let err = SpacecraftState {
            time: TimeTag::RelativeSeconds(0.0),
            frame: FrameSpec::physical("J2000"),
            state_layout: crate::runtime::state_layout::StateLayout::Variational42,
            position: [1.0, 2.0, 3.0],
            velocity: [4.0, 5.0, 6.0],
            mass_kg: None,
            attitude: None,
            angular_rate: None,
            additional_state: vec![0.0; 35],
        }
        .validate()
        .expect_err("wrong STM length should fail validation");
        assert!(err.to_string().contains("36"));
    }

    /// Exactly unit-norm quaternion: 4 * 0.5^2 == 1.0 bit-exactly in f64.
    const UNIT_QUAT: [f64; 4] = [0.5, 0.5, 0.5, 0.5];

    #[test]
    fn rigid_body_constructor_stores_canonical_unit_quaternion() {
        let scale = 1.0 + 5.0e-10;
        let layout = RigidBodyLayout::new(false, false, 0, 0).expect("layout should build");
        let state = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            layout,
            None,
            None,
            [0.5 * scale; 4],
            [0.0; 3],
            Vec::new(),
            Vec::new(),
        )
        .expect("near-unit rigid-body quaternion should be canonicalized");

        assert_eq!(state.attitude(), Some(UNIT_QUAT));
    }

    #[test]
    fn rigid_body_state_roundtrips_through_state_vector() {
        let layout = RigidBodyLayout::new(true, true, 2, 0).expect("layout should build");
        let state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(120.0),
            FrameSpec::physical("J2000"),
            layout,
            Some(([7000.0, 1.0, -2.0], [0.1, 7.4, -0.3])),
            Some(512.5),
            UNIT_QUAT,
            [0.01, -0.02, 0.003],
            vec![0.15, -0.25],
            Vec::new(),
        )
        .expect("coupled rigid-body state should build");

        assert_eq!(state.state_layout(), StateLayout::RigidBody(layout));
        assert_eq!(state.expected_dim(), Some(16));
        assert_eq!(state.attitude(), Some(UNIT_QUAT));
        assert_eq!(state.angular_rate(), Some([0.01, -0.02, 0.003]));
        assert_eq!(state.mass_kg(), Some(512.5));
        assert_eq!(
            state
                .translational_components()
                .expect("coupled state has r/v"),
            ([7000.0, 1.0, -2.0], [0.1, 7.4, -0.3])
        );

        let state_vector = state.to_state_vector();
        assert_eq!(
            state_vector,
            vec![
                7000.0, 1.0, -2.0, // r (km)
                0.1, 7.4, -0.3,  // v (km/s)
                512.5, // m (kg)
                0.5, 0.5, 0.5, 0.5, // q_bi
                0.01, -0.02, 0.003, // omega (rad/s)
                0.15, -0.25, // wheel momenta (N*m*s)
            ]
        );

        let round_tripped = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(120.0),
            FrameSpec::physical("J2000"),
            StateLayout::RigidBody(layout),
            state_vector,
        )
        .expect("rigid-body state should round-trip");
        assert_eq!(round_tripped, state);
    }

    #[test]
    fn attitude_only_rigid_body_state_roundtrips_without_translational_block() {
        let layout = RigidBodyLayout::new(false, false, 0, 0).expect("layout should build");
        let state = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            layout,
            None,
            None,
            UNIT_QUAT,
            [0.05, 0.0, -0.01],
            Vec::new(),
            Vec::new(),
        )
        .expect("attitude-only rigid-body state should build");

        let err = state
            .translational_components()
            .expect_err("attitude-only states must not expose translational components");
        assert!(err.to_string().contains("attitude-only"));

        let state_vector = state.to_state_vector();
        assert_eq!(state_vector.len(), 7);
        assert_eq!(state_vector, vec![0.5, 0.5, 0.5, 0.5, 0.05, 0.0, -0.01]);

        let round_tripped = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            StateLayout::RigidBody(layout),
            state_vector,
        )
        .expect("attitude-only rigid-body state should round-trip");
        assert_eq!(round_tripped, state);
    }

    #[test]
    fn rigid_body_state_rejects_invalid_inputs() {
        let coupled_mass = RigidBodyLayout::new(true, true, 2, 0).expect("layout should build");
        let attitude_only = RigidBodyLayout::new(false, false, 0, 0).expect("layout should build");
        let translational = Some(([7000.0, 1.0, -2.0], [0.1, 7.4, -0.3]));

        // Non-unit quaternion (unit scaled by 1.001 -> norm error 1e-3,
        // far above the 1e-9 tolerance).
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            coupled_mass,
            translational,
            Some(512.5),
            [0.5005, 0.5005, 0.5005, 0.5005],
            [0.0; 3],
            vec![0.0, 0.0],
            Vec::new(),
        )
        .expect_err("non-unit quaternion must be rejected");
        assert!(err.to_string().contains("unit quaternion"), "got: {err}");

        // Missing translational block for a coupled layout.
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            coupled_mass,
            None,
            Some(512.5),
            UNIT_QUAT,
            [0.0; 3],
            vec![0.0, 0.0],
            Vec::new(),
        )
        .expect_err("coupled layout requires translational_km");
        assert!(err.to_string().contains("translational_km"), "got: {err}");

        // Supplied translational block for an attitude-only layout.
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            attitude_only,
            translational,
            None,
            UNIT_QUAT,
            [0.0; 3],
            Vec::new(),
            Vec::new(),
        )
        .expect_err("attitude-only layout must not accept translational_km");
        assert!(err.to_string().contains("attitude-only"), "got: {err}");

        // Missing mass for a mass-carrying layout.
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            coupled_mass,
            translational,
            None,
            UNIT_QUAT,
            [0.0; 3],
            vec![0.0, 0.0],
            Vec::new(),
        )
        .expect_err("mass block requires mass_kg");
        assert!(err.to_string().contains("mass_kg"), "got: {err}");

        // Negative mass.
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            coupled_mass,
            translational,
            Some(-3.0),
            UNIT_QUAT,
            [0.0; 3],
            vec![0.0, 0.0],
            Vec::new(),
        )
        .expect_err("negative mass must be rejected");
        assert!(err.to_string().contains("positive"), "got: {err}");

        // Wheel momenta length mismatch (layout expects 2).
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            coupled_mass,
            translational,
            Some(512.5),
            UNIT_QUAT,
            [0.0; 3],
            vec![0.0],
            Vec::new(),
        )
        .expect_err("wheel momenta length mismatch must be rejected");
        assert!(err.to_string().contains("wheel"), "got: {err}");

        // Rotating-nondimensional frame semantics.
        let err = SpacecraftState::rigid_body(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROTATING"),
            coupled_mass,
            translational,
            Some(512.5),
            UNIT_QUAT,
            [0.0; 3],
            vec![0.0, 0.0],
            Vec::new(),
        )
        .expect_err("non-physical frame semantics must be rejected");
        assert!(err.to_string().contains("RigidBody"), "got: {err}");
        assert!(err.to_string().contains("PhysicalCartesian"), "got: {err}");

        // NaN angular rate.
        let err = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            coupled_mass,
            translational,
            Some(512.5),
            UNIT_QUAT,
            [f64::NAN, 0.0, 0.0],
            vec![0.0, 0.0],
            Vec::new(),
        )
        .expect_err("NaN angular rate must be rejected");
        assert!(err.to_string().contains("angular rate"), "got: {err}");
    }

    #[test]
    fn legacy_layouts_still_reject_attitude_fields() {
        let translational = translational_state();
        assert_eq!(translational.attitude(), None);
        assert_eq!(translational.angular_rate(), None);
        assert!(translational.validate().is_ok());

        let translational_mass = SpacecraftState::translational_mass(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("J2000"),
            [7000.0, 1.0, -2.0],
            [0.1, 7.4, -0.3],
            512.5,
        )
        .expect("translational mass state should build");
        assert_eq!(translational_mass.attitude(), None);
        assert_eq!(translational_mass.angular_rate(), None);
        assert!(translational_mass.validate().is_ok());

        // Regression guard: legacy layouts still reject populated attitude
        // fields on the closed validation path.
        let err = SpacecraftState {
            attitude: Some(UNIT_QUAT),
            ..translational
        }
        .validate()
        .expect_err("Translational6 must reject attitude");
        assert!(err.to_string().contains("Translational6"));

        let err = SpacecraftState {
            angular_rate: Some([0.1, 0.0, 0.0]),
            ..translational_mass
        }
        .validate()
        .expect_err("TranslationalMass7 must reject angular_rate");
        assert!(err.to_string().contains("TranslationalMass7"));
    }

    // ---------------------------------------------------------------------
    // M8: DockingPort
    // ---------------------------------------------------------------------

    fn docking_port(name: &str) -> DockingPort {
        DockingPort::new(name, [1.0, 0.5, -0.25], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("valid docking port should build")
    }

    #[test]
    fn docking_port_accepts_valid_port_and_getters_round_trip() {
        let position_b_m = [1.25, -0.5, 0.75];
        let boresight_b = [0.0, 0.0, 1.0];
        let reference_b = [1.0, 0.0, 0.0];
        let port = DockingPort::new("forward", position_b_m, boresight_b, reference_b)
            .expect("valid docking port should build");

        assert_eq!(port.name(), "forward");
        assert_eq!(port.position_b_m(), position_b_m);
        assert_eq!(port.boresight_b(), boresight_b);
        assert_eq!(port.reference_b(), reference_b);
    }

    #[test]
    fn docking_port_constructor_stores_canonical_unit_axes() {
        let scale = 1.0 + 5.0e-10;
        let port = DockingPort::new("forward", [0.0; 3], [scale, 0.0, 0.0], [0.0, scale, 0.0])
            .expect("near-unit docking axes should be canonicalized");

        assert_eq!(port.boresight_b(), [1.0, 0.0, 0.0]);
        assert_eq!(port.reference_b(), [0.0, 1.0, 0.0]);
    }

    #[test]
    fn docking_port_rejects_empty_or_whitespace_name() {
        assert!(matches!(
            DockingPort::new("", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            DockingPort::new("   ", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn docking_port_rejects_non_unit_boresight_naming_boresight() {
        let result = DockingPort::new("aft", [0.0; 3], [0.9, 0.0, 0.0], [0.0, 1.0, 0.0]);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("non-unit boresight must be rejected");
        assert!(err.to_string().contains("boresight_b"), "got: {err}");
    }

    #[test]
    fn docking_port_rejects_non_unit_reference() {
        let result = DockingPort::new("aft", [0.0; 3], [1.0, 0.0, 0.0], [0.0, 2.0, 0.0]);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("non-unit reference must be rejected");
        assert!(err.to_string().contains("reference_b"), "got: {err}");
    }

    #[test]
    fn docking_port_rejects_non_orthogonal_boresight_reference_pair() {
        // Unit reference with dot(boresight, reference) = 0.1.
        let reference_b = [0.1, (1.0f64 - 0.01).sqrt(), 0.0];
        let result = DockingPort::new("aft", [0.0; 3], [1.0, 0.0, 0.0], reference_b);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("non-orthogonal pair must be rejected");
        assert!(err.to_string().contains("orthogonal"), "got: {err}");
    }

    #[test]
    fn docking_port_rejects_nan_lever_arm() {
        let result = DockingPort::new(
            "aft",
            [f64::NAN, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        );
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("NaN lever arm must be rejected");
        assert!(err.to_string().contains("position_b_m"), "got: {err}");
    }

    // ---------------------------------------------------------------------
    // M8: Spacecraft::with_docking_ports
    // ---------------------------------------------------------------------

    #[test]
    fn spacecraft_with_docking_ports_accepts_distinct_ports_in_order() {
        let spacecraft = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_docking_ports(vec![docking_port("port-a"), docking_port("port-b")])
            .expect("distinct docking ports should be accepted");

        let ports = spacecraft.docking_ports();
        assert_eq!(ports.len(), 2);
        assert_eq!(ports[0].name(), "port-a");
        assert_eq!(ports[1].name(), "port-b");
    }

    #[test]
    fn spacecraft_with_docking_ports_rejects_duplicate_trimmed_names() {
        let result = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_docking_ports(vec![docking_port("port-a"), docking_port(" port-a ")]);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("duplicate trimmed names must be rejected");
        assert!(err.to_string().contains("port-a"), "got: {err}");
    }

    #[test]
    fn spacecraft_with_empty_docking_ports_accepted_and_clone_equal() {
        let spacecraft = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_docking_ports(Vec::new())
            .expect("empty docking port list must stay accepted");
        assert!(spacecraft.docking_ports().is_empty());

        let with_ports = spacecraft
            .with_docking_ports(vec![docking_port("port-a")])
            .expect("single docking port should be accepted");
        assert_eq!(with_ports, with_ports.clone());
    }

    // ---------------------------------------------------------------------
    // M8: PointingStabilityRequirement / PointingRequirement
    // ---------------------------------------------------------------------

    #[test]
    fn pointing_stability_rejects_vacuous_requirement_with_both_bounds_absent() {
        assert!(matches!(
            PointingStabilityRequirement::new(10.0, None, None),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn pointing_stability_rejects_invalid_window() {
        for window_s in [0.0, -5.0, f64::NAN] {
            assert!(matches!(
                PointingStabilityRequirement::new(window_s, Some(1.0e-4), None),
                Err(LeibnizError::Validation(_))
            ));
        }
    }

    #[test]
    fn pointing_stability_rejects_negative_bound() {
        assert!(matches!(
            PointingStabilityRequirement::new(10.0, Some(-1.0e-4), None),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            PointingStabilityRequirement::new(10.0, None, Some(-1.0e-3)),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn pointing_stability_accepts_valid_single_bound() {
        let requirement = PointingStabilityRequirement::new(10.0, Some(1.0e-4), None)
            .expect("single rate bound should be accepted");
        assert_eq!(requirement.window_s(), 10.0);
        assert_eq!(requirement.max_rate_rms_rad_s(), Some(1.0e-4));
        assert_eq!(requirement.max_drift_rad(), None);

        let requirement = PointingStabilityRequirement::new(30.0, None, Some(1.0e-3))
            .expect("single drift bound should be accepted");
        assert_eq!(requirement.max_rate_rms_rad_s(), None);
        assert_eq!(requirement.max_drift_rad(), Some(1.0e-3));
    }

    #[test]
    fn pointing_requirement_rejects_invalid_accuracy() {
        for accuracy_rad in [0.0, -1.0e-3, f64::NAN, PI] {
            assert!(matches!(
                PointingRequirement::new(accuracy_rad),
                Err(LeibnizError::Validation(_))
            ));
        }
    }

    #[test]
    fn pointing_requirement_accepts_valid_accuracy_and_chains_stability() {
        let requirement =
            PointingRequirement::new(1.0e-3).expect("valid accuracy should be accepted");
        assert_eq!(requirement.accuracy_rad(), 1.0e-3);
        assert!(requirement.stability().is_none());

        let stability = PointingStabilityRequirement::new(10.0, Some(1.0e-4), Some(2.0e-4))
            .expect("stability requirement should build");
        let requirement = requirement
            .with_stability(stability.clone())
            .expect("with_stability should chain");
        assert_eq!(requirement.stability(), Some(&stability));
    }

    // ---------------------------------------------------------------------
    // M8: PayloadSpec extension
    // ---------------------------------------------------------------------

    #[test]
    fn payload_spec_new_stays_backward_compatible_with_all_extensions_none() {
        let payload = PayloadSpec::new("camera").expect("name-only payload should build");
        assert_eq!(payload.name(), "camera");
        assert_eq!(payload.boresight_b(), None);
        assert_eq!(payload.reference_b(), None);
        assert_eq!(payload.fov(), None);
        assert!(payload.pointing().is_none());
        assert_eq!(payload, payload.clone());

        assert!(matches!(
            PayloadSpec::new("   "),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn payload_spec_rejects_reference_before_boresight_naming_ordering() {
        let result = PayloadSpec::new("camera")
            .expect("payload should build")
            .with_reference([0.0, 1.0, 0.0]);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("reference without boresight must be rejected");
        assert!(
            err.to_string()
                .contains("with_boresight before with_reference"),
            "got: {err}"
        );
    }

    #[test]
    fn payload_spec_rejects_non_unit_boresight() {
        let result = PayloadSpec::new("camera")
            .expect("payload should build")
            .with_boresight([0.9, 0.0, 0.0]);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("non-unit boresight must be rejected");
        assert!(err.to_string().contains("boresight_b"), "got: {err}");
    }

    #[test]
    fn payload_spec_rejects_non_orthogonal_reference() {
        let result = PayloadSpec::new("camera")
            .expect("payload should build")
            .with_boresight([1.0, 0.0, 0.0])
            .expect("unit boresight should be accepted")
            .with_reference([0.1, (1.0f64 - 0.01).sqrt(), 0.0]);
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("non-orthogonal reference must be rejected");
        assert!(err.to_string().contains("orthogonal"), "got: {err}");
    }

    #[test]
    fn payload_spec_rejects_out_of_range_fov_with_sensor_spec_bound() {
        // Same open-interval bound as SensorSpec::validate: (0, pi/2).
        let result = PayloadSpec::new("camera")
            .expect("payload should build")
            .with_fov(FovGeometry::Circular {
                half_angle_rad: FRAC_PI_2,
            });
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
        let err = result.expect_err("half angle at pi/2 must be rejected");
        assert!(err.to_string().contains("half_angle_rad"), "got: {err}");

        assert!(matches!(
            PayloadSpec::new("camera")
                .expect("payload should build")
                .with_fov(FovGeometry::Rectangular {
                    cross_track_rad: FRAC_PI_2,
                    along_track_rad: 0.1,
                }),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn payload_spec_full_builder_chain_round_trips_through_getters() {
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.1,
        };
        let stability = PointingStabilityRequirement::new(10.0, Some(1.0e-4), None)
            .expect("stability requirement should build");
        let pointing = PointingRequirement::new(1.0e-3)
            .expect("pointing requirement should build")
            .with_stability(stability)
            .expect("with_stability should chain");

        let payload = PayloadSpec::new("camera")
            .expect("payload should build")
            .with_boresight([1.0, 0.0, 0.0])
            .expect("boresight should be accepted")
            .with_reference([0.0, 1.0, 0.0])
            .expect("reference should be accepted")
            .with_fov(fov)
            .expect("fov should be accepted")
            .with_pointing(pointing.clone())
            .expect("pointing should be accepted");

        assert_eq!(payload.boresight_b(), Some([1.0, 0.0, 0.0]));
        assert_eq!(payload.reference_b(), Some([0.0, 1.0, 0.0]));
        assert_eq!(payload.fov(), Some(fov));
        assert_eq!(payload.pointing(), Some(&pointing));
    }

    #[test]
    fn payload_builder_stores_canonical_unit_axes() {
        let scale = 1.0 + 5.0e-10;
        let payload = PayloadSpec::new("camera")
            .expect("payload should build")
            .with_boresight([scale, 0.0, 0.0])
            .expect("near-unit boresight should be canonicalized")
            .with_reference([0.0, scale, 0.0])
            .expect("near-unit reference should be canonicalized");

        assert_eq!(payload.boresight_b(), Some([1.0, 0.0, 0.0]));
        assert_eq!(payload.reference_b(), Some([0.0, 1.0, 0.0]));
    }
}
