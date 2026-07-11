use super::{Perturbation, PerturbationEvaluation};
use crate::{
    dynamics::dynamics::{
        DynamicsState, ManeuverForceSpec, TranslationalMassState7, request::ThrustForceConfig,
    },
    math::numerics::math::{is_finite_vec3, norm3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const NEWTON_TO_KM_KG_S2: f64 = 1.0e-3;
const FUEL_DEPLETION_TOLERANCE_KG: f64 = 1.0e-12;

pub struct ThrustPerturbation {
    propulsion: crate::mission::spacecraft::PropulsionSystem,
    throttles: Vec<f64>,
    guidance: crate::dynamics::maneuvers::SharedGuidanceLaw,
    reference_mass_kg: f64,
}

struct ActiveThrust {
    current_mass_kg: f64,
    throttles: Vec<f64>,
    direction: [f64; 3],
}

struct ThrustStateEvaluation {
    acceleration: [f64; 3],
    mass_derivative_kg_s: f64,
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
        self.reference_mass_kg - self.propulsion.total_fuel_mass()
    }

    fn current_mass_kg(&self, state: &[f64]) -> LeibnizResult<f64> {
        let current_mass_kg = match state.len() {
            6 => self.reference_mass_kg,
            7 => TranslationalMassState7::decode(state)?.mass_kg,
            actual => {
                return Err(LeibnizError::validation(format!(
                    "thrust evaluation requires a translational 6-state or translational-mass 7-state, got {actual} components"
                )));
            }
        };
        if !current_mass_kg.is_finite() || current_mass_kg <= 0.0 {
            return Err(LeibnizError::validation(
                "thrust evaluation current mass must be finite and positive",
            ));
        }
        Ok(current_mass_kg)
    }

    fn fuel_depleted(&self, current_mass_kg: f64) -> bool {
        current_mass_kg <= self.dry_mass_kg() + FUEL_DEPLETION_TOLERANCE_KG
            || self.propulsion.total_fuel_mass() <= FUEL_DEPLETION_TOLERANCE_KG
    }

    fn active_thrust(&self, t: f64, state: &[f64]) -> LeibnizResult<Option<ActiveThrust>> {
        let current_mass_kg = self.current_mass_kg(state)?;
        if self.fuel_depleted(current_mass_kg) {
            return Ok(None);
        }

        let command = self.guidance.evaluate(t, state)?;
        if command.throttle() == 0.0 {
            return Ok(None);
        }

        let throttles = self
            .throttles
            .iter()
            .map(|throttle| throttle * command.throttle())
            .collect::<Vec<_>>();
        if throttles
            .iter()
            .any(|throttle| !throttle.is_finite() || !(0.0..=1.0).contains(throttle))
        {
            return Err(LeibnizError::runtime(
                "validated thrust throttles produced an invalid effective throttle",
            ));
        }
        Ok(Some(ActiveThrust {
            current_mass_kg,
            throttles,
            direction: command.direction(),
        }))
    }

    fn evaluate_state(
        &self,
        t: f64,
        state: &[f64],
        include_mass_flow: bool,
    ) -> LeibnizResult<ThrustStateEvaluation> {
        let Some(active) = self.active_thrust(t, state)? else {
            return Ok(ThrustStateEvaluation {
                acceleration: [0.0; 3],
                mass_derivative_kg_s: 0.0,
            });
        };
        let total_force_b = self.propulsion.total_force_b(&active.throttles)?;
        if !is_finite_vec3(total_force_b) {
            return Err(LeibnizError::runtime(
                "propulsion force evaluation produced a non-finite vector",
            ));
        }
        let force_magnitude_n = norm3(total_force_b);
        if !force_magnitude_n.is_finite() {
            return Err(LeibnizError::runtime(
                "propulsion force evaluation produced a non-finite magnitude",
            ));
        }
        let acceleration = if force_magnitude_n == 0.0 {
            [0.0; 3]
        } else {
            scale3(
                active.direction,
                (force_magnitude_n / active.current_mass_kg) * NEWTON_TO_KM_KG_S2,
            )
        };
        if !is_finite_vec3(acceleration) {
            return Err(LeibnizError::runtime(
                "thrust acceleration evaluation produced a non-finite vector",
            ));
        }
        let mass_derivative_kg_s = if include_mass_flow {
            let mass_flow = self.propulsion.total_mass_flow(&active.throttles)?;
            if !mass_flow.is_finite() || mass_flow < 0.0 {
                return Err(LeibnizError::runtime(
                    "propulsion mass-flow evaluation must produce a finite non-negative value",
                ));
            }
            -mass_flow
        } else {
            0.0
        };

        Ok(ThrustStateEvaluation {
            acceleration,
            mass_derivative_kg_s,
        })
    }

    fn acceleration_from_state(&self, t: f64, state: &[f64]) -> LeibnizResult<[f64; 3]> {
        Ok(self.evaluate_state(t, state, false)?.acceleration)
    }

    fn mass_flow_from_state(&self, t: f64, state: &[f64]) -> LeibnizResult<f64> {
        if state.len() == 6 {
            return Ok(0.0);
        }
        if state.len() != 7 {
            return Err(LeibnizError::validation(format!(
                "thrust mass-flow evaluation requires a translational-mass 7-state, got {} components",
                state.len()
            )));
        }

        Ok(self.evaluate_state(t, state, true)?.mass_derivative_kg_s)
    }
}

impl Perturbation for ThrustPerturbation {
    fn term_id(&self) -> &'static str {
        "thrust"
    }

    fn acceleration(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        let state = [r[0], r[1], r[2], v[0], v[1], v[2]];
        let accel = self.acceleration_from_state(t, &state)?;
        a_out[0] += accel[0];
        a_out[1] += accel[1];
        a_out[2] += accel[2];
        Ok(PerturbationEvaluation::default())
    }

    fn acceleration_for_state(
        &self,
        t: f64,
        state: &[f64],
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        let accel = self.acceleration_from_state(t, state)?;
        a_out[0] += accel[0];
        a_out[1] += accel[1];
        a_out[2] += accel[2];
        Ok(PerturbationEvaluation::default())
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        _step: &mut super::PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        self.acceleration_for_state(t, state, a_out)
    }

    fn mass_derivative_for_state(&self, t: f64, state: &[f64]) -> LeibnizResult<f64> {
        self.mass_flow_from_state(t, state)
    }

    fn evaluate_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        _step: &mut super::PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<(PerturbationEvaluation, f64)> {
        let evaluation = self.evaluate_state(t, state, state.len() == 7)?;
        a_out[0] += evaluation.acceleration[0];
        a_out[1] += evaluation.acceleration[1];
        a_out[2] += evaluation.acceleration[2];
        Ok((
            PerturbationEvaluation::default(),
            evaluation.mass_derivative_kg_s,
        ))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    };

    use super::ThrustPerturbation;
    use crate::{
        dynamics::{
            dynamics::{
                DynamicsState, ManeuverForceSpec, TranslationalMassState7, TranslationalState6,
                perturbations::{Perturbation, PerturbationStepContext},
                request::ThrustForceConfig,
            },
            maneuvers::{FixedGuidance, GuidanceCommand, GuidanceLaw, SharedGuidanceLaw},
        },
        mission::spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        runtime::errors::{LeibnizError, LeibnizResult},
    };

    #[derive(Debug)]
    struct RuntimeGuidance {
        direction: [f64; 3],
        throttle: f64,
    }

    impl GuidanceLaw for RuntimeGuidance {
        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn evaluate(&self, _t: f64, _state: &[f64]) -> LeibnizResult<GuidanceCommand> {
            GuidanceCommand::new(self.direction, self.throttle)
        }
    }

    #[derive(Debug)]
    struct FailingGuidance;

    impl GuidanceLaw for FailingGuidance {
        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn evaluate(&self, _t: f64, _state: &[f64]) -> LeibnizResult<GuidanceCommand> {
            Err(LeibnizError::runtime("guidance provider failed"))
        }
    }

    #[derive(Debug)]
    struct CountingGuidance {
        calls: Arc<AtomicUsize>,
    }

    impl GuidanceLaw for CountingGuidance {
        fn validate(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn evaluate(&self, _t: f64, _state: &[f64]) -> LeibnizResult<GuidanceCommand> {
            self.calls.fetch_add(1, Ordering::SeqCst);
            GuidanceCommand::new([0.0, 1.0, 0.0], 0.5)
        }
    }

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
        thrust_with_guidance(
            reference_mass_kg,
            propulsion_system(fuel_mass_kg),
            Arc::new(
                FixedGuidance::new([0.0, 1.0, 0.0], 1.0).expect("fixed guidance should build"),
            ),
        )
    }

    fn thrust_with_guidance(
        reference_mass_kg: f64,
        propulsion: PropulsionSystem,
        guidance: SharedGuidanceLaw,
    ) -> ThrustPerturbation {
        ThrustPerturbation::from_maneuver_force(ManeuverForceSpec::Thrust(ThrustForceConfig {
            propulsion,
            throttles: vec![1.0],
            guidance,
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

        thrust
            .acceleration_for_state(0.0, &state.encode(), &mut accel)
            .expect("thrust should evaluate");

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

        let mass_dot = thrust
            .mass_derivative_for_state(0.0, &state.encode())
            .expect("mass flow should evaluate");

        assert!((mass_dot + 2000.0 / (200.0 * 9.80665)).abs() < 1.0e-12);
    }

    #[test]
    fn combined_force_and_mass_evaluation_samples_guidance_once() {
        let calls = Arc::new(AtomicUsize::new(0));
        let thrust = thrust_with_guidance(
            100.0,
            propulsion_system(10.0),
            Arc::new(CountingGuidance {
                calls: Arc::clone(&calls),
            }),
        );
        let mut acceleration = [0.0; 3];
        let mut step = PerturbationStepContext::default();

        let (_, mass_derivative) = thrust
            .evaluate_for_state_with_context(
                0.0,
                &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0],
                &mut step,
                &mut acceleration,
            )
            .expect("combined thrust evaluation should succeed");

        assert_eq!(calls.load(Ordering::SeqCst), 1);
        assert!((acceleration[1] - (1000.0 / 95.0) * 1.0e-3).abs() < 1.0e-12);
        assert!((mass_derivative + 1000.0 / (200.0 * 9.80665)).abs() < 1.0e-12);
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

        thrust
            .acceleration_for_state(0.0, &state.encode(), &mut accel)
            .expect("depleted thrust should be a successful no-op");
        let mass_dot = thrust
            .mass_derivative_for_state(0.0, &state.encode())
            .expect("depleted mass flow should be a successful no-op");

        assert_eq!(accel, [0.0; 3]);
        assert_eq!(mass_dot, 0.0);
    }

    #[test]
    fn acceleration_propagates_guidance_provider_failure() {
        let thrust =
            thrust_with_guidance(100.0, propulsion_system(10.0), Arc::new(FailingGuidance));
        let mut acceleration = [0.0; 3];

        let error = thrust
            .acceleration_for_state(
                0.0,
                &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0],
                &mut acceleration,
            )
            .expect_err("guidance provider failure must escape thrust evaluation");

        assert!(error.to_string().contains("guidance provider failed"));
        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn acceleration_rejects_runtime_zero_direction_without_substitution() {
        let thrust = thrust_with_guidance(
            100.0,
            propulsion_system(10.0),
            Arc::new(RuntimeGuidance {
                direction: [0.0; 3],
                throttle: 0.5,
            }),
        );
        let mut acceleration = [0.0; 3];

        let error = thrust
            .acceleration_for_state(
                0.0,
                &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0],
                &mut acceleration,
            )
            .expect_err("zero runtime direction must not become zero acceleration");

        assert!(error.to_string().contains("direction"));
        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn acceleration_rejects_runtime_throttle_outside_unit_interval_without_clamping() {
        let thrust = thrust_with_guidance(
            100.0,
            propulsion_system(10.0),
            Arc::new(RuntimeGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.5,
            }),
        );
        let mut acceleration = [0.0; 3];

        let error = thrust
            .acceleration_for_state(
                0.0,
                &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0],
                &mut acceleration,
            )
            .expect_err("out-of-range runtime throttle must not be clamped");

        assert!(error.to_string().contains("throttle"));
        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn acceleration_propagates_propulsion_force_evaluation_failure() {
        let mut thrust = thrust(100.0, 10.0);
        thrust.throttles.clear();
        let mut acceleration = [0.0; 3];

        let error = thrust
            .acceleration_for_state(
                0.0,
                &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0],
                &mut acceleration,
            )
            .expect_err("propulsion throttle-count failure must escape");

        assert!(error.to_string().contains("throttles length"));
        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn mass_derivative_rejects_nonfinite_propulsion_mass_flow() {
        let propulsion = PropulsionSystem::new(
            vec![FuelTank::new("main", 10.0).expect("fuel tank should build")],
            vec![
                ThrusterSpec::new("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2000.0, 0.0)
                    .expect("zero-Isp thruster is accepted by the propulsion spec"),
            ],
            vec![0],
        )
        .expect("propulsion system should build");
        let thrust = thrust_with_guidance(
            100.0,
            propulsion,
            Arc::new(
                FixedGuidance::new([0.0, 1.0, 0.0], 1.0).expect("fixed guidance should build"),
            ),
        );

        let error = thrust
            .mass_derivative_for_state(0.0, &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 95.0])
            .expect_err("non-finite propulsion mass flow must escape");

        assert!(error.to_string().contains("mass flow"));
    }

    #[test]
    fn thrust_rejects_nonfinite_current_mass_instead_of_cutting_off() {
        let thrust = thrust(100.0, 10.0);
        let mut acceleration = [0.0; 3];

        let error = thrust
            .acceleration_for_state(
                0.0,
                &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, f64::NAN],
                &mut acceleration,
            )
            .expect_err("non-finite mass must not become zero thrust");

        assert!(error.to_string().contains("current mass"));
        assert_eq!(acceleration, [0.0; 3]);
    }
}
