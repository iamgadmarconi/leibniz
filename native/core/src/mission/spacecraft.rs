use std::collections::HashSet;

use crate::{
    dynamics::{
        attitude::RigidBodyState,
        dynamics::{
            DynamicsState, TranslationalMassState7, TranslationalState6, VariationalState42,
        },
    },
    math::numerics::{
        math::{add3, cross3, is_finite_vec3, norm3, normalize3, scale3},
        quaternion::quat_norm,
    },
    mission::{attitude::AttitudeSubsystem, comms::CommsSubsystem, power::PowerSubsystem},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};
#[rustfmt::skip]
use crate::runtime::state_layout::StateLayout;

const STANDARD_GRAVITY_MPS2: f64 = 9.80665;
const UNIT_VECTOR_TOLERANCE: f64 = 1.0e-9;
/// Maximum allowed deviation of a stored rigid-body attitude quaternion from
/// unit norm (inputs are validated tightly; RHS-internal drift is handled by
/// project-on-read instead).
const RIGID_BODY_QUAT_NORM_TOL: f64 = 1.0e-9;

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

    fn normalized_direction_b(&self) -> Option<[f64; 3]> {
        normalize3(self.direction_b)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation("thruster name must be non-empty"));
        }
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

        let direction_norm = norm3(self.direction_b);
        let _direction_b = self.normalized_direction_b().ok_or_else(|| {
            LeibnizError::validation("thruster direction_b must be a non-zero finite vector")
        })?;
        if (direction_norm - 1.0).abs() > UNIT_VECTOR_TOLERANCE {
            return Err(LeibnizError::validation(
                "thruster direction_b must be a unit vector",
            ));
        }

        Ok(())
    }

    pub fn force_b(&self, throttle: f64) -> [f64; 3] {
        let direction_b = self.normalized_direction_b().unwrap_or([0.0; 3]);
        scale3(direction_b, throttle.clamp(0.0, 1.0) * self.max_thrust_n)
    }

    pub fn torque_b(&self, throttle: f64) -> [f64; 3] {
        cross3(self.position_b, self.force_b(throttle))
    }

    pub fn mass_flow_rate(&self, throttle: f64) -> f64 {
        let clamped_throttle = throttle.clamp(0.0, 1.0);
        if clamped_throttle == 0.0 || self.max_thrust_n == 0.0 {
            return 0.0;
        }

        (clamped_throttle * self.max_thrust_n) / (self.isp_s * STANDARD_GRAVITY_MPS2)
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
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation("fuel tank name must be non-empty"));
        }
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

    fn validate_throttle_count(&self, throttles: &[f64]) -> LeibnizResult<()> {
        if throttles.len() != self.thrusters.len() {
            return Err(LeibnizError::validation(
                "propulsion system throttles length must match thrusters length",
            ));
        }
        Ok(())
    }

    pub fn validate(&self) -> LeibnizResult<()> {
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
        self.validate_throttle_count(throttles)?;
        Ok(self
            .thrusters
            .iter()
            .zip(throttles.iter().copied())
            .fold([0.0, 0.0, 0.0], |sum, (thruster, throttle)| {
                add3(sum, thruster.force_b(throttle))
            }))
    }

    pub fn total_torque_b(&self, throttles: &[f64]) -> LeibnizResult<[f64; 3]> {
        self.validate_throttle_count(throttles)?;
        Ok(self
            .thrusters
            .iter()
            .zip(throttles.iter().copied())
            .fold([0.0, 0.0, 0.0], |sum, (thruster, throttle)| {
                add3(sum, thruster.torque_b(throttle))
            }))
    }

    pub fn total_mass_flow(&self, throttles: &[f64]) -> LeibnizResult<f64> {
        self.validate_throttle_count(throttles)?;
        Ok(self
            .thrusters
            .iter()
            .zip(throttles.iter().copied())
            .map(|(thruster, throttle)| thruster.mass_flow_rate(throttle))
            .sum())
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

#[derive(Debug, Clone, PartialEq)]
pub struct PayloadSpec {
    name: String,
}

impl PayloadSpec {
    pub fn new(name: impl Into<String>) -> LeibnizResult<Self> {
        let payload = Self { name: name.into() };
        payload.validate()?;
        Ok(payload)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation("payload name must be non-empty"));
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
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

    pub fn validate(&self) -> LeibnizResult<()> {
        self.physical.validate()?;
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

    #[allow(clippy::too_many_arguments)]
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
        match self.state_layout {
            StateLayout::Translational6 => {
                let mut state = Vec::with_capacity(6);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            StateLayout::TranslationalMass7 => {
                let mut state = Vec::with_capacity(7);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                if let Some(mass_kg) = self.mass_kg {
                    state.push(mass_kg);
                }
                state
            }
            StateLayout::Variational42 => {
                let mut state = Vec::with_capacity(42);
                state.extend_from_slice(&self.additional_state);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            StateLayout::Hamiltonian6 => {
                let mut state = Vec::with_capacity(6);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            StateLayout::RigidBody(layout) => {
                // Canonical flat order: [r, v] [m] [q, omega] [h_wheels]
                // [delta_gimbals]; attitude-only drops the leading blocks.
                // Emits exactly the fields that are present; validate()
                // rejects any layout/field mismatch via the dim check.
                let mut state = Vec::with_capacity(layout.dim());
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
                state
            }
            StateLayout::Arbitrary => {
                let mut state = Vec::with_capacity(self.arbitrary_dim());
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state.extend_from_slice(&self.additional_state);
                state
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
                if attitude.iter().any(|component| !component.is_finite()) {
                    return Err(LeibnizError::validation(
                        "RigidBody attitude quaternion components must be finite",
                    ));
                }
                if (quat_norm(attitude) - 1.0).abs() > RIGID_BODY_QUAT_NORM_TOL {
                    return Err(LeibnizError::validation(format!(
                        "RigidBody attitude quaternion must be unit-norm within \
                         {RIGID_BODY_QUAT_NORM_TOL:e} (norm = {})",
                        quat_norm(attitude)
                    )));
                }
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
        };

        assert!(spec.validate().is_err());
    }

    #[test]
    fn thruster_spec_force_and_torque_follow_body_frame_geometry() {
        let spec = thruster("main", [2.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0, 300.0);

        assert_vec3_close(spec.force_b(0.5), [0.0, 5.0, 0.0]);
        assert_vec3_close(spec.torque_b(0.5), [0.0, 0.0, 10.0]);
    }

    #[test]
    fn thruster_spec_mass_flow_rate_matches_known_value() {
        let spec = thruster("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 4.0, 200.0);
        let expected = 1.0 / (200.0 * 9.80665);

        assert!((spec.mass_flow_rate(0.25) - expected).abs() < MASS_FLOW_TOLERANCE);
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
        assert!(err.to_string().contains("unit-norm"), "got: {err}");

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
}
