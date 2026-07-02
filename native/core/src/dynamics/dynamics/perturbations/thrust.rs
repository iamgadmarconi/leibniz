use super::Perturbation;
use crate::{
    dynamics::dynamics::{
        DynamicsState, ManeuverForceSpec, TranslationalMassState7, request::ThrustForceConfig,
    },
    math::numerics::math::{norm3, normalize3, scale3},
    runtime::errors::LeibnizResult,
};

const NEWTON_TO_KM_KG_S2: f64 = 1.0e-3;
const FUEL_DEPLETION_TOLERANCE_KG: f64 = 1.0e-12;

pub struct ThrustPerturbation {
    propulsion: crate::mission::spacecraft::PropulsionSystem,
    throttles: Vec<f64>,
    guidance: crate::dynamics::maneuvers::SharedGuidanceLaw,
    reference_mass_kg: f64,
}

impl ThrustPerturbation {
    pub fn new(config: ThrustForceConfig) -> LeibnizResult<Self> {
        config.validate()?;
        Ok(Self {
            propulsion: config.propulsion,
            throttles: config.throttles,
            guidance: config.guidance,
            reference_mass_kg: config.reference_mass_kg,
        })
    }

    pub fn from_maneuver_force(spec: ManeuverForceSpec) -> LeibnizResult<Self> {
        match spec {
            ManeuverForceSpec::Thrust(config) => Self::new(config),
        }
    }

    fn dry_mass_kg(&self) -> f64 {
        (self.reference_mass_kg - self.propulsion.total_fuel_mass()).max(0.0)
    }

    fn current_mass_kg(&self, state: &[f64]) -> f64 {
        TranslationalMassState7::decode(state)
            .map(|mass_state| mass_state.mass_kg)
            .unwrap_or(self.reference_mass_kg)
    }

    fn fuel_depleted(&self, current_mass_kg: f64) -> bool {
        current_mass_kg <= self.dry_mass_kg() + FUEL_DEPLETION_TOLERANCE_KG
            || self.propulsion.total_fuel_mass() <= FUEL_DEPLETION_TOLERANCE_KG
    }

    fn effective_throttles(&self, t: f64, state: &[f64]) -> Option<Vec<f64>> {
        let current_mass_kg = self.current_mass_kg(state);
        if !current_mass_kg.is_finite()
            || current_mass_kg <= 0.0
            || self.fuel_depleted(current_mass_kg)
        {
            return None;
        }

        let guidance_throttle = self.guidance.throttle(t, state).clamp(0.0, 1.0);
        if guidance_throttle <= 0.0 {
            return None;
        }

        Some(
            self.throttles
                .iter()
                .map(|throttle| (throttle * guidance_throttle).clamp(0.0, 1.0))
                .collect(),
        )
    }

    fn inertial_direction(&self, t: f64, state: &[f64]) -> Option<[f64; 3]> {
        normalize3(self.guidance.direction(t, state))
    }

    fn acceleration_from_state(&self, t: f64, state: &[f64]) -> [f64; 3] {
        let Some(effective_throttles) = self.effective_throttles(t, state) else {
            return [0.0; 3];
        };
        let Some(direction) = self.inertial_direction(t, state) else {
            return [0.0; 3];
        };
        let current_mass_kg = self.current_mass_kg(state);
        let Ok(total_force_b) = self.propulsion.total_force_b(&effective_throttles) else {
            return [0.0; 3];
        };
        let force_magnitude_n = norm3(total_force_b);
        if force_magnitude_n <= 0.0 {
            return [0.0; 3];
        }

        scale3(
            direction,
            (force_magnitude_n / current_mass_kg) * NEWTON_TO_KM_KG_S2,
        )
    }

    fn mass_flow_from_state(&self, t: f64, state: &[f64]) -> f64 {
        if TranslationalMassState7::decode(state).is_err() {
            return 0.0;
        }

        let Some(effective_throttles) = self.effective_throttles(t, state) else {
            return 0.0;
        };
        match self.propulsion.total_mass_flow(&effective_throttles) {
            Ok(mass_flow) => -mass_flow,
            Err(_) => 0.0,
        }
    }
}

impl Perturbation for ThrustPerturbation {
    fn term_id(&self) -> &'static str {
        "thrust"
    }

    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]) {
        let state = [r[0], r[1], r[2], v[0], v[1], v[2]];
        let accel = self.acceleration_from_state(t, &state);
        a_out[0] += accel[0];
        a_out[1] += accel[1];
        a_out[2] += accel[2];
    }

    fn acceleration_for_state(&self, t: f64, state: &[f64], a_out: &mut [f64; 3]) {
        let accel = self.acceleration_from_state(t, state);
        a_out[0] += accel[0];
        a_out[1] += accel[1];
        a_out[2] += accel[2];
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        _step: &mut super::PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        self.acceleration_for_state(t, state, a_out);
    }

    fn mass_derivative_for_state(&self, t: f64, state: &[f64]) -> f64 {
        self.mass_flow_from_state(t, state)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::ThrustPerturbation;
    use crate::{
        dynamics::{
            dynamics::{
                DynamicsState, ManeuverForceSpec, TranslationalMassState7, TranslationalState6,
                perturbations::Perturbation, request::ThrustForceConfig,
            },
            maneuvers::FixedGuidance,
        },
        mission::spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
    };

    fn propulsion_system(fuel_mass_kg: f64) -> PropulsionSystem {
        PropulsionSystem::new(
            vec![FuelTank::new("main", fuel_mass_kg).expect("fuel tank should build")],
            vec![
                ThrusterSpec::new("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2000.0, 200.0)
                    .expect("thruster should build"),
            ],
            vec![0],
        )
        .expect("propulsion system should build")
    }

    fn thrust(reference_mass_kg: f64, fuel_mass_kg: f64) -> ThrustPerturbation {
        ThrustPerturbation::from_maneuver_force(ManeuverForceSpec::Thrust(ThrustForceConfig {
            propulsion: propulsion_system(fuel_mass_kg),
            throttles: vec![1.0],
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
            reference_mass_kg,
        }))
        .expect("thrust perturbation should build")
    }

    #[test]
    fn acceleration_uses_guidance_direction_and_current_mass() {
        let thrust = thrust(100.0, 10.0);
        let mut accel = [0.0_f64; 3];

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [7000.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 95.0,
        };

        thrust.acceleration_for_state(0.0, &state.encode(), &mut accel);

        assert!((accel[0] - 0.0).abs() < 1.0e-12);
        assert!((accel[1] - (2000.0 / 95.0) * 1.0e-3).abs() < 1.0e-12);
        assert!((accel[2] - 0.0).abs() < 1.0e-12);
    }

    #[test]
    fn mass_derivative_matches_propulsion_flow_rate() {
        let thrust = thrust(100.0, 10.0);
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [7000.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 95.0,
        };

        let mass_dot = thrust.mass_derivative_for_state(0.0, &state.encode());

        assert!((mass_dot + 2000.0 / (200.0 * 9.80665)).abs() < 1.0e-12);
    }

    #[test]
    fn zero_fuel_cutoff_disables_acceleration_and_mass_flow() {
        let thrust = thrust(100.0, 10.0);
        let mut accel = [0.0_f64; 3];
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [7000.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 90.0,
        };

        thrust.acceleration_for_state(0.0, &state.encode(), &mut accel);
        let mass_dot = thrust.mass_derivative_for_state(0.0, &state.encode());

        assert_eq!(accel, [0.0; 3]);
        assert_eq!(mass_dot, 0.0);
    }
}
