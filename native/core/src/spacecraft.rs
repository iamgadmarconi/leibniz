use std::collections::HashSet;

use crate::{
    dynamics::{DynamicsState, TranslationalMassState7, TranslationalState6, VariationalState42},
    errors::{LeibnizError, LeibnizResult},
    numerics::math::{add3, cross3, is_finite_vec3, norm3, normalize3, scale3},
};
#[rustfmt::skip]
use crate::state_layout::StateLayout;

const STANDARD_GRAVITY_MPS2: f64 = 9.80665;
const UNIT_VECTOR_TOLERANCE: f64 = 1.0e-9;

fn has_duplicate_names<'a, T>(items: &'a [T], name_for: impl Fn(&'a T) -> &'a str) -> bool {
    let mut seen = HashSet::with_capacity(items.len());
    for item in items {
        if !seen.insert(name_for(item).trim()) {
            return true;
        }
    }
    false
}

#[derive(Debug, Clone, PartialEq)]
pub struct PhysicalProperties {
    pub mass_kg: f64,
    pub area_m2: f64,
    pub cd: f64,
    pub cr: f64,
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
}

#[derive(Debug, Clone, PartialEq)]
pub struct ThrusterSpec {
    pub name: String,
    pub position_b: [f64; 3],
    pub direction_b: [f64; 3],
    pub max_thrust_n: f64,
    pub isp_s: f64,
}

impl ThrusterSpec {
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
}

#[derive(Debug, Clone, PartialEq)]
pub struct FuelTank {
    pub name: String,
    pub fuel_mass_kg: f64,
}

impl FuelTank {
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
}

#[derive(Debug, Clone, PartialEq)]
pub struct PropulsionSystem {
    pub tanks: Vec<FuelTank>,
    pub thrusters: Vec<ThrusterSpec>,
    pub thruster_tank_map: Vec<usize>,
}

impl PropulsionSystem {
    fn validate_throttle_count(&self, throttles: &[f64]) {
        assert_eq!(
            throttles.len(),
            self.thrusters.len(),
            "propulsion system throttles length must match thrusters length"
        );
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

    pub fn total_force_b(&self, throttles: &[f64]) -> [f64; 3] {
        self.validate_throttle_count(throttles);
        self.thrusters
            .iter()
            .zip(throttles.iter().copied())
            .fold([0.0, 0.0, 0.0], |sum, (thruster, throttle)| {
                add3(sum, thruster.force_b(throttle))
            })
    }

    pub fn total_torque_b(&self, throttles: &[f64]) -> [f64; 3] {
        self.validate_throttle_count(throttles);
        self.thrusters
            .iter()
            .zip(throttles.iter().copied())
            .fold([0.0, 0.0, 0.0], |sum, (thruster, throttle)| {
                add3(sum, thruster.torque_b(throttle))
            })
    }

    pub fn total_mass_flow(&self, throttles: &[f64]) -> f64 {
        self.validate_throttle_count(throttles);
        self.thrusters
            .iter()
            .zip(throttles.iter().copied())
            .map(|(thruster, throttle)| thruster.mass_flow_rate(throttle))
            .sum()
    }

    pub fn total_fuel_mass(&self) -> f64 {
        self.tanks.iter().map(|tank| tank.fuel_mass_kg).sum()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PayloadSpec {
    pub name: String,
}

impl PayloadSpec {
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation("payload name must be non-empty"));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Spacecraft {
    pub physical: PhysicalProperties,
    pub propulsion: Option<PropulsionSystem>,
    pub payloads: Vec<PayloadSpec>,
}

impl Spacecraft {
    pub fn new(physical: PhysicalProperties) -> LeibnizResult<Self> {
        let spacecraft = Self {
            physical,
            propulsion: None,
            payloads: Vec::new(),
        };
        spacecraft.validate()?;
        Ok(spacecraft)
    }

    pub fn with_propulsion(mut self, propulsion: PropulsionSystem) -> Self {
        self.propulsion = Some(propulsion);
        self
    }

    pub fn with_payloads(mut self, payloads: Vec<PayloadSpec>) -> Self {
        self.payloads = payloads;
        self
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.physical.validate()?;
        if let Some(propulsion) = &self.propulsion {
            propulsion.validate()?;
        }
        for payload in &self.payloads {
            payload.validate()?;
        }
        Ok(())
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
}

#[derive(Debug, Clone, PartialEq)]
pub struct FrameSpec {
    pub name: String,
    pub semantics: FrameSemantics,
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

    fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation(
                "spacecraft state frame name must be non-empty",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpacecraftState {
    pub time: TimeTag,
    pub frame: FrameSpec,
    pub state_layout: StateLayout,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub mass_kg: Option<f64>,
    pub attitude: Option<[f64; 4]>,
    pub angular_rate: Option<[f64; 3]>,
    pub additional_state: Vec<f64>,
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

    pub fn arbitrary(
        time: TimeTag,
        frame: FrameSpec,
        position: [f64; 3],
        velocity: [f64; 3],
        mass_kg: Option<f64>,
        attitude: Option<[f64; 4]>,
        angular_rate: Option<[f64; 3]>,
        additional_state: Vec<f64>,
    ) -> LeibnizResult<Self> {
        let state = Self {
            time,
            frame,
            state_layout: StateLayout::Arbitrary,
            position,
            velocity,
            mass_kg,
            attitude,
            angular_rate,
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
            StateLayout::Arbitrary => Err(LeibnizError::validation(
                "Arbitrary state layout requires explicit SpacecraftState::arbitrary(...) construction",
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
            StateLayout::Arbitrary => {
                let mut state = Vec::with_capacity(self.arbitrary_dim());
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                if let Some(mass_kg) = self.mass_kg {
                    state.push(mass_kg);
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

    fn arbitrary_dim(&self) -> usize {
        6 + usize::from(self.mass_kg.is_some())
            + self.attitude.map_or(0, |_| 4)
            + self.angular_rate.map_or(0, |_| 3)
            + self.additional_state.len()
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
            StateLayout::Arbitrary => {}
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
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

        assert_vec3_close(system.total_force_b(&[0.5, 0.25]), [5.0, 2.0, 0.0]);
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

        assert_vec3_close(system.total_torque_b(&[1.0, 1.0]), [0.0, 0.0, 1.0]);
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
            (system.total_mass_flow(&[0.5, 0.5]) - expected_mass_flow).abs() < MASS_FLOW_TOLERANCE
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
            .with_propulsion(propulsion.clone());

        assert_eq!(spacecraft.propulsion, Some(propulsion));
    }

    #[test]
    fn spacecraft_validate_catches_invalid_subsystem_specs() {
        let spacecraft = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_propulsion(PropulsionSystem {
                tanks: vec![tank("main", 10.0)],
                thrusters: vec![thruster("", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 1.0, 200.0)],
                thruster_tank_map: vec![0],
            })
            .with_payloads(vec![PayloadSpec {
                name: String::new(),
            }]);

        assert!(spacecraft.validate().is_err());
    }

    #[test]
    fn translational_state_uses_shared_state_layout() {
        let state = translational_state();

        assert_eq!(
            state.state_layout,
            crate::state_layout::StateLayout::Translational6
        );
    }

    #[test]
    fn trajectory_metadata_and_spacecraft_state_share_layout_type() {
        fn assert_shared_layout_type(
            _: crate::state_layout::StateLayout,
            _: crate::state_layout::StateLayout,
        ) {
        }

        let state = translational_state();
        let metadata = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: crate::state_layout::StateLayout::Translational6,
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
            crate::state_layout::StateLayout::TranslationalMass7
        );
        assert_eq!(state.mass_kg, Some(512.5));
        assert_eq!(
            state.to_state_vector(),
            vec![7000.0, 1.0, -2.0, 0.1, 7.4, -0.3, 512.5]
        );

        let round_tripped = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::TranslationalMass7,
            state.to_state_vector(),
        )
        .expect("mass state should round-trip");

        assert_eq!(round_tripped, state);
    }

    #[test]
    fn arbitrary_constructor_preserves_encoded_state_vector() {
        let state = SpacecraftState::arbitrary(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("J2000"),
            [7000.0, 1.0, -2.0],
            [0.1, 7.4, -0.3],
            None,
            None,
            None,
            vec![9.0, 10.0],
        )
        .expect("arbitrary state should build");

        assert_eq!(
            state.state_layout,
            crate::state_layout::StateLayout::Arbitrary
        );
        assert_eq!(
            state.to_state_vector(),
            vec![7000.0, 1.0, -2.0, 0.1, 7.4, -0.3, 9.0, 10.0]
        );
        assert_eq!(state.expected_dim(), None);
    }

    #[test]
    fn arbitrary_constructor_supports_full_logical_state_surface() {
        let state = SpacecraftState::arbitrary(
            TimeTag::RelativeSeconds(15.0),
            FrameSpec::physical("BODY_FIXED"),
            [7000.0, 1.0, -2.0],
            [0.1, 7.4, -0.3],
            Some(512.5),
            Some([1.0, 0.0, 0.0, 0.0]),
            Some([0.1, 0.2, 0.3]),
            vec![9.0, 10.0],
        )
        .expect("full logical arbitrary state should build");

        assert_eq!(
            state.state_layout,
            crate::state_layout::StateLayout::Arbitrary
        );
        assert_eq!(state.mass_kg, Some(512.5));
        assert_eq!(state.attitude, Some([1.0, 0.0, 0.0, 0.0]));
        assert_eq!(state.angular_rate, Some([0.1, 0.2, 0.3]));
        assert_eq!(state.additional_state, vec![9.0, 10.0]);
        assert_eq!(
            state.to_state_vector(),
            vec![
                7000.0, 1.0, -2.0, 0.1, 7.4, -0.3, 512.5, 1.0, 0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 9.0,
                10.0,
            ]
        );
        assert_eq!(state.expected_dim(), None);
    }

    #[test]
    fn from_state_vector_decodes_supported_layouts_explicitly() {
        let translational = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::Translational6,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        )
        .expect("translational state should decode");
        assert_eq!(
            translational.state_layout,
            crate::state_layout::StateLayout::Translational6
        );
        assert_eq!(translational.mass_kg, None);
        assert!(translational.additional_state.is_empty());

        let translational_mass = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::TranslationalMass7,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 250.0],
        )
        .expect("translational mass state should decode");
        assert_eq!(
            translational_mass.state_layout,
            crate::state_layout::StateLayout::TranslationalMass7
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
            crate::state_layout::StateLayout::Variational42,
            variational.encode(),
        )
        .expect("variational state should decode");
        assert_eq!(
            decoded.state_layout,
            crate::state_layout::StateLayout::Variational42
        );
        assert_eq!(decoded.position, [7.0, 8.0, 9.0]);
        assert_eq!(decoded.velocity, [0.7, 0.8, 0.9]);
        assert_eq!(decoded.additional_state, variational.stm_flat.to_vec());
    }

    #[test]
    fn from_state_vector_rejects_arbitrary_layout_without_explicit_decoder() {
        let err = SpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            crate::state_layout::StateLayout::Arbitrary,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        )
        .expect_err("arbitrary raw vectors should require an explicit constructor");

        assert!(err.to_string().contains("Arbitrary"));
    }

    #[test]
    fn validate_rejects_layout_field_mismatches() {
        let err = SpacecraftState {
            time: TimeTag::RelativeSeconds(0.0),
            frame: FrameSpec::physical("J2000"),
            state_layout: crate::state_layout::StateLayout::TranslationalMass7,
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
            state_layout: crate::state_layout::StateLayout::Translational6,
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
            state_layout: crate::state_layout::StateLayout::Variational42,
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
}
