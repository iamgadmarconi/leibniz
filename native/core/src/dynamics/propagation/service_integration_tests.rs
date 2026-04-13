//! Integration tests for the propagation service.
//!
//! Separated from service.rs to keep the service module under the
//! 1,500 LOC target. These tests validate end-to-end propagation
//! scenarios, maneuver execution, event handling, and environment
//! resolution.

use std::sync::Arc;

use super::{
    ManeuverOutcomeStatus, PreparedBurnTrigger, PreparedRuntimeCommand, PropagationService,
    SharedPropagationContext,
};
use crate::{
    dynamics::propagation::response::should_resample_maneuver_output_to_grid,
    environment::bodies::BodyRegistry,
    runtime::context::Context,
    dynamics::cr3bp::Cr3bpDynamicSystem,
    dynamics::dynamics::{PerturbationTransform, context::UnitSystem},
    runtime::errors::{LeibnizError, LeibnizResult},
    environment::frames::{Frame, FrameOrigin},
    dynamics::integrators::{IntegratorConfig, IntegratorMethod},
    dynamics::maneuvers::{
        BurnFrame, BurnTrigger, EventCondition, EventTrigger, FiniteBurnDuration,
        FiniteBurnSpec, FixedGuidance, FrameOriginRef, FrameReference, ManeuverCommand,
        types::{ImpulsiveBurnSpec, ManeuverPlan},
    },
    math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
    dynamics::propagation::{
        EventOptions, OutputSampling,
        diagnostics::DiagnosticsOptions,
        options::PropagationOptions,
        request::{NativeEventConfig, PropagationRequest},
    },
    mission::scenario::{
        AtmosphereModelId, BodyId, DragPerturbationDecl, DynamicsSpec, GravityPerturbationDecl,
        PerturbationSpec, ScenarioSpec, SrpPerturbationDecl,
    },
    mission::spacecraft::{
        FrameSpec, FuelTank, PhysicalProperties, PropulsionSystem, Spacecraft, SpacecraftState,
        ThrusterSpec, TimeTag,
    },
    environment::spice::SpiceBackend,
    runtime::state_layout::StateLayout,
    dynamics::trajectory::{Trajectory, TrajectoryMetadata},
};

    fn harmonic_oscillator_system() -> PolynomialSystem {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        PolynomialSystem::from_poly(&h, &tables, 1e-12).expect("model should build")
    }

    fn integrator_config() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 4,
            rtol: 1e-10,
            atol: 1e-10,
            max_step: 0.1,
            min_step: 1e-12,
            max_steps: 1000,
        }
    }

    fn final_q0_p0(response: &super::PropagationResponse) -> (f64, f64) {
        let sf = response.trajectory.states_flat();
        let tail = &sf[sf.len() - 6..];
        (tail[0], tail[3])
    }

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    fn propagation_options(t_eval: Vec<f64>) -> PropagationOptions {
        PropagationOptions::new(
            t_eval,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1.0e-12,
                atol: 1.0e-12,
                max_step: 120.0,
                min_step: 1.0e-12,
                max_steps: 10_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("propagation options should build")
    }

    fn translational_spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 12.0, 2.2, 1.3)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build")
    }

    fn propulsive_spacecraft() -> Spacecraft {
        translational_spacecraft()
            .with_propulsion(
                PropulsionSystem::new(
                    vec![FuelTank::new("main", 10.0).expect("fuel tank should build")],
                    vec![
                        ThrusterSpec::new("main", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2000.0, 200.0)
                            .expect("thruster should build"),
                    ],
                    vec![0],
                )
                .expect("propulsion system should build"),
            )
            .expect("spacecraft should accept propulsion")
    }

    fn inertial_translational_state() -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("translational state should build")
    }

    fn srp_two_body_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("srp scenario should build")
    }

    fn drag_two_body_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("drag scenario should build")
    }

    fn hamiltonian_request(system: &PolynomialSystem, t_eval: Vec<f64>) -> PropagationRequest {
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Hamiltonian {
                    jac_h: system.jac_h.clone(),
                    clmo: system.clmo.clone(),
                },
                "CANONICAL",
                None,
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("explicit hamiltonian scenario should build"),
            translational_spacecraft(),
            state,
            propagation_options(t_eval),
            ManeuverPlan::default(),
        )
        .expect("explicit hamiltonian request should build")
    }

    fn shared_hamiltonian_context(system: &PolynomialSystem) -> SharedPropagationContext {
        let model = crate::dynamics::dynamics::hamiltonian::HamiltonianModel::from_runtime_parts(
            system.jac_h.clone(),
            system.clmo.clone(),
        )
        .expect("hamiltonian model should build");
        SharedPropagationContext::from_registered_model(&model).expect(
            "registered hamiltonian model should produce a model-only shared propagation context",
        )
    }

    fn finite_burn_plan(thruster_name: &str, duration: FiniteBurnDuration) -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![(thruster_name.to_string(), 1.0)],
            trigger: BurnTrigger::Epoch(0.0),
            duration,
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            guidance: Arc::new(FixedGuidance {
                direction: [0.0, 1.0, 0.0],
                throttle: 1.0,
            }),
        })])
        .expect("finite burn plan should build")
        .into_inner()
    }

    fn impulsive_plan(burns: Vec<ImpulsiveBurnSpec>) -> ManeuverPlan {
        ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
            .expect("impulsive maneuver plan should build")
            .into_inner()
    }

    #[test]
    fn maneuver_plan_overlap_fails_before_prepare_or_run() {
        let err = ManeuverPlan::new(vec![
            ManeuverCommand::Finite(FiniteBurnSpec {
                thruster_throttles: vec![("main".into(), 1.0)],
                trigger: BurnTrigger::Epoch(60.0),
                duration: FiniteBurnDuration::FixedSeconds(120.0),
                frame: FrameReference::integration_origin(BurnFrame::Inertial),
                guidance: Arc::new(FixedGuidance {
                    direction: [0.0, 1.0, 0.0],
                    throttle: 1.0,
                }),
            }),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(100.0, [0.0, 0.05, 0.0])),
        ])
        .err()
        .expect("overlapping commands should fail during plan validation")
        .to_string();

        assert!(
            err.contains("overlaps an earlier active segment"),
            "unexpected overlap error: {err}"
        );
    }

    #[test]
    fn finite_burn_prepare_lowers_into_propagation_runtime_segments() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 10.0, 20.0]),
            finite_burn_plan("main", FiniteBurnDuration::FixedSeconds(20.0)),
        )
        .expect("scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("finite-burn request should prepare");

        assert_eq!(prepared.execution_plan.commands().len(), 1);
        let PreparedRuntimeCommand::Finite(finite) = &prepared.execution_plan.commands()[0] else {
            panic!("prepared runtime command should be finite");
        };
        assert_eq!(finite.dynamics.model.dim(), 7);
        assert_eq!(
            finite.dynamics.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert!(matches!(
            finite.dynamics.model.context().perturbation_transform,
            crate::dynamics::dynamics::PerturbationTransform::Identity
        ));
    }

    #[test]
    fn srp_prepare_promotes_runtime_state_to_translational_mass7() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            srp_two_body_scenario(),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("srp scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("srp request should prepare");

        assert_eq!(
            prepared.dynamics.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert_eq!(prepared.y0.len(), 7);
        assert_eq!(prepared.y0[6], 500.0);
    }

    #[test]
    fn drag_prepare_promotes_runtime_state_to_translational_mass7() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            drag_two_body_scenario(),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("drag scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("drag request should prepare");

        assert_eq!(
            prepared.dynamics.model.context().state_layout,
            StateLayout::TranslationalMass7
        );
        assert_eq!(prepared.y0.len(), 7);
        assert_eq!(prepared.y0[6], 500.0);
    }

    #[test]
    fn shared_context_hamiltonian_prepare_runs_through_prepared_boundary() {
        let system = harmonic_oscillator_system();
        let response = PropagationService::prepare_with_shared_context(
            hamiltonian_request(&system, vec![0.0, 0.1]),
            shared_hamiltonian_context(&system),
        )
        .and_then(PropagationService::run)
        .expect("shared-context Hamiltonian propagation should succeed");
        let (q0, p0) = final_q0_p0(&response);
        assert!((q0 - 0.9950041652780258).abs() < 1e-6);
        assert!((p0 + 0.09983341664682815).abs() < 1e-6);
        assert_eq!(response.trajectory.dim(), 6);
        assert_eq!(response.trajectory.n_points(), 2);
        assert!(response.trajectory.metadata().epoch_et.is_none());
    }

    #[test]
    fn scenario_hamiltonian_path_uses_shared_boundary_and_keeps_opaque_history() {
        let system = harmonic_oscillator_system();
        let shared_response = PropagationService::prepare_with_shared_context(
            hamiltonian_request(&system, vec![0.0, 0.1]),
            shared_hamiltonian_context(&system),
        )
        .and_then(PropagationService::run)
        .expect("shared-context Hamiltonian propagation should succeed");

        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h,
                clmo: system.clmo,
            },
            "CANONICAL",
            None,
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario-backed Hamiltonian dynamics should validate");
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        let spec_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::dynamics::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("hamiltonian propagation options should build"),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed Hamiltonian request should build");
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spec_prepared = PropagationService::prepare_with_context(spec_request, ctx)
            .expect("scenario request should prepare");
        let spec_response = PropagationService::run(spec_prepared)
            .expect("scenario Hamiltonian propagation should succeed");

        let (shared_q0, shared_p0) = final_q0_p0(&shared_response);
        let (spec_q0, spec_p0) = final_q0_p0(&spec_response);
        assert!((shared_q0 - spec_q0).abs() < 1e-12);
        assert!((shared_p0 - spec_p0).abs() < 1e-12);

        assert_eq!(
            shared_response.trajectory.n_points(),
            spec_response.trajectory.n_points()
        );
        assert_eq!(
            shared_response.trajectory.dim(),
            spec_response.trajectory.dim()
        );
        assert_eq!(
            shared_response.trajectory.metadata().state_layout,
            StateLayout::Hamiltonian6
        );
        assert_eq!(
            spec_response.trajectory.metadata().state_layout,
            StateLayout::Hamiltonian6
        );

        let materialized_state = spec_response
            .trajectory
            .state_at(0.05)
            .expect("hamiltonian history should materialize explicit canonical coordinates");
        assert_eq!(materialized_state.state_layout(), StateLayout::Hamiltonian6);
        let (q, p) = materialized_state
            .hamiltonian_coordinates()
            .expect("typed Hamiltonian state should expose q/p coordinates");
        assert!(q.iter().all(|value| value.is_finite()));
        assert!(p.iter().all(|value| value.is_finite()));

        let resampled = spec_response
            .trajectory
            .sample_at(&[0.0, 0.05, 0.1])
            .expect("resampling should preserve canonical trajectory ownership");
        assert_eq!(resampled.metadata().state_layout, StateLayout::Hamiltonian6);
    }

    #[test]
    fn scenario_hamiltonian_request_rejects_maneuver_plan_before_prepare_with_context() {
        let system = harmonic_oscillator_system();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h,
                clmo: system.clmo,
            },
            "CANONICAL",
            None,
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario-backed Hamiltonian dynamics should validate");
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        let trigger = EventTrigger {
            condition: EventCondition::TrueAnomaly { angle_deg: 45.0 },
            occurrence: 1,
            window: None,
            offset: 0.0,
        };
        let maneuver_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(trigger, [0.0, 0.01, 0.0], BurnFrame::Inertial),
        )])
        .expect("maneuver plan should validate")
        .into_inner();
        let err = match PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::dynamics::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("hamiltonian propagation options should build"),
            maneuver_plan,
        ) {
            Ok(_) => {
                panic!("Hamiltonian request should reject maneuver plans before preparation")
            }
            Err(err) => err.to_string(),
        };

        assert!(err.contains("translational initial_state layout"));
    }

    #[test]
    fn scenario_hamiltonian_path_uses_canonical_origin_when_body_metadata_is_opaque() {
        let system = harmonic_oscillator_system();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h,
                clmo: system.clmo,
            },
            "CANONICAL",
            None,
            None,
            Vec::new(),
            Vec::new(),
        )
        .expect("scenario-backed Hamiltonian dynamics should validate");
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("hamiltonian state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            PropagationOptions::new(
                vec![0.0, 0.1],
                integrator_config(),
                crate::dynamics::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("hamiltonian propagation options should build"),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed Hamiltonian request should build");
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = PropagationService::propagate(request, ctx)
            .expect("scenario Hamiltonian propagation should succeed");

        assert_eq!(
            response.trajectory.frame().origin,
            FrameOrigin::Opaque("CANONICAL".into())
        );
        assert_eq!(
            response.trajectory.metadata().state_layout,
            StateLayout::Hamiltonian6
        );
    }

    #[test]
    fn scenario_backed_cr3bp_runs_through_canonical_entrypoint() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spacecraft = translational_spacecraft();
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            StateLayout::Translational6,
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Cr3bp {
                    system: Cr3bpDynamicSystem::named("earth_moon")
                        .expect("earth_moon should resolve"),
                },
                "EM_ROT",
                None,
                None,
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("cr3bp scenario should build"),
            spacecraft,
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("cr3bp propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 3);
        assert_eq!(response.trajectory.dim(), 6);
        assert!(matches!(
            response.trajectory.frame().origin,
            crate::environment::frames::FrameOrigin::SystemBarycenter { .. }
        ));
    }

    #[test]
    fn scenario_backed_cr3bp_resolves_system_barycenter_body_names() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spacecraft = translational_spacecraft();
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            StateLayout::Translational6,
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Cr3bp {
                    system: Cr3bpDynamicSystem::named("earth_moon")
                        .expect("earth_moon should resolve"),
                },
                "EM_ROT",
                None,
                None,
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("cr3bp scenario should build"),
            spacecraft,
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("cr3bp propagation should succeed");

        assert_eq!(
            response.trajectory.frame().origin,
            crate::environment::frames::FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            }
        );
    }

    #[test]
    fn cr3bp_scenario_resolution_uses_environment_model_spec() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Cr3bpDynamicSystem::named("earth_moon").expect("earth_moon should resolve"),
            },
            "EM_ROT",
            None,
            None,
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("cr3bp scenario should build");

        let shared_context =
            SharedPropagationContext::from_scenario(&scenario, &[0.0, 0.25, 0.5], ctx)
                .expect("scenario should resolve");

        assert!(matches!(
            shared_context
                .require_environment("cr3bp scenario should expose a resolved environment")
                .expect("cr3bp scenario should expose a resolved environment")
                .dynamics(),
            crate::dynamics::dynamics::providers::ResolvedDynamicsData::Cr3bp { .. }
        ));
        let earth_moon =
            crate::dynamics::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        let model_spec = shared_context.model_spec().clone();
        match model_spec {
            crate::dynamics::dynamics::ModelSpec::Cr3bp { mu, scaling } => {
                assert!((mu.raw() - earth_moon.mu).abs() < 1.0e-12);
                let scaling = scaling.expect("named-system cr3bp should preserve scaling");
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            _ => panic!("expected cr3bp model spec"),
        }
    }

    #[test]
    fn hamiltonian_scenario_resolution_uses_declared_model_spec() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let system = harmonic_oscillator_system();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian {
                jac_h: system.jac_h.clone(),
                clmo: system.clmo.clone(),
            },
            "CANONICAL",
            None,
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("Hamiltonian scenario should build");

        let shared_context =
            SharedPropagationContext::from_scenario(&scenario, &[0.0, 0.25, 0.5], ctx)
                .expect("Hamiltonian scenario should resolve");

        assert!(matches!(
            shared_context
                .require_environment("hamiltonian scenario should expose a resolved environment")
                .expect("hamiltonian scenario should expose a resolved environment")
                .dynamics(),
            crate::dynamics::dynamics::providers::ResolvedDynamicsData::None
        ));
        let model_spec = shared_context.model_spec().clone();
        match model_spec {
            crate::dynamics::dynamics::ModelSpec::Hamiltonian { jac_h, clmo } => {
                assert_eq!(jac_h, system.jac_h);
                assert_eq!(clmo, system.clmo);
            }
            _ => panic!("expected Hamiltonian model spec"),
        }
    }

    #[test]
    fn scenario_backed_cr3bp_with_perturbations_prepares_with_named_system_scaling() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = BodyId::new("earth").expect("body id should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Cr3bpDynamicSystem::named("earth_moon").expect("earth_moon should resolve"),
            },
            "EM_ROT",
            Some(0.0),
            Some(earth.clone()),
            vec![
                earth.clone(),
                BodyId::new("moon").expect("body id should build"),
            ],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth,
                degree: 2,
            })],
        )
        .expect("cr3bp scenario should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.0),
            FrameSpec::rotating_nondimensional("EM_ROT"),
            StateLayout::Translational6,
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            translational_spacecraft(),
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("cr3bp perturbation preparation should succeed");
        let earth_moon =
            crate::dynamics::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        match prepared.dynamics.model.context().perturbation_transform {
            PerturbationTransform::Cr3bpSynodicToInertial { scaling } => {
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            other => panic!("expected CR3BP perturbation transform, got {other:?}"),
        }
    }

    #[test]
    fn pre_resolved_scenario_request_prepares_successfully() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("scenario-backed request should prepare");
        let response =
            PropagationService::run(prepared).expect("pre-resolved propagation should succeed");

        assert_eq!(response.trajectory.dim(), 6);
        assert_eq!(response.trajectory.n_points(), 2);
    }

    #[test]
    fn propagated_trajectory_state_at_round_trips_interpolated_flat_state() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0, 120.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("two-body propagation should succeed");
        let interpolated = response
            .trajectory
            .sample_at(&[30.0])
            .expect("midpoint interpolation should succeed");
        let materialized = response
            .trajectory
            .state_at(30.0)
            .expect("typed midpoint query should succeed");

        assert_eq!(
            materialized.state_layout(),
            crate::runtime::state_layout::StateLayout::Translational6
        );
        assert_eq!(materialized.to_state_vector(), interpolated.states_flat());
    }

    #[test]
    fn scenario_backed_request_uses_current_scenario_for_metadata() {
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 60.0]),
            ManeuverPlan::default(),
        )
        .expect("scenario request should build");
        let updated_scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(123.0),
            Some(BodyId::new("moon").expect("body id should build")),
            vec![BodyId::new("moon").expect("body id should build")],
            Vec::new(),
        )
        .expect("updated scenario should build");
        let updated_state = crate::mission::spacecraft::SpacecraftState::from_state_vector(
            crate::mission::spacecraft::TimeTag::EphemerisTime(123.0),
            crate::mission::spacecraft::FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("updated state should build");
        let (spacecraft, _initial_state, _scenario, maneuver_plan, options) = request.into_parts();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            updated_scenario,
            spacecraft,
            updated_state,
            options,
            maneuver_plan,
        )
        .expect("updated scenario request should rebuild");
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("updated scenario request should prepare");
        let response =
            PropagationService::run(prepared).expect("updated scenario propagation should succeed");

        assert_eq!(response.trajectory.metadata().epoch_et, Some(123.0));
        assert_eq!(
            response.trajectory.frame().origin,
            crate::environment::frames::FrameOrigin::CentralBody("moon".into())
        );
    }

    #[test]
    fn maneuver_propagation_resamples_to_requested_output_grid() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0]),
            impulsive_plan(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("maneuver propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 4);
        assert_eq!(response.trajectory.times(), [0.0, 120.0, 240.0, 360.0]);
        assert_eq!(
            response
                .maneuver_report
                .expect("maneuver propagation should report execution")
                .outcomes[0]
                .executed_epoch_et,
            Some(180.0)
        );
    }

    #[test]
    fn maneuver_propagation_can_preserve_runtime_samples_via_output_policy() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0])
                .with_output_sampling(OutputSampling::RuntimeAcceptedSteps),
            impulsive_plan(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("maneuver propagation should succeed");

        assert!(
            response.trajectory.n_points() > 4,
            "runtime-sample output policy should preserve maneuver-generated history"
        );
        assert!(
            response
                .trajectory
                .times()
                .iter()
                .any(|time| (*time - 180.0).abs() <= 1.0e-9),
            "runtime-sample output policy should preserve the maneuver epoch"
        );
    }

    #[test]
    fn maneuver_report_preserves_command_identity_for_matching_event_triggered_impulses() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let r: f64 = 7000.0;
        let v = (398600.4418 / r).sqrt() * 1.3;
        let a = r / (2.0 - r * v * v / 398600.4418);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / 398600.4418).sqrt();
        let t_eval: Vec<f64> = (0..=16)
            .map(|index| 2.5 * period * index as f64 / 16.0)
            .collect();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                StateLayout::Translational6,
                vec![r, 0.0, 0.0, 0.0, v, 0.0],
            )
            .expect("eccentric state should build"),
            PropagationOptions::new(
                t_eval,
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-12,
                    atol: 1.0e-12,
                    max_step: 120.0,
                    min_step: 1.0e-12,
                    max_steps: 10_000,
                },
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )
            .expect("propagation options should build"),
            ManeuverPlan::new(vec![
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 2,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
            ])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        let report = response
            .maneuver_report
            .expect("maneuvered propagation should produce a maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].command_index, 0);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Executed);
        assert_eq!(report.outcomes[1].status, ManeuverOutcomeStatus::Executed);
        let first_epoch = report.outcomes[0]
            .executed_epoch_et
            .expect("first event command should execute");
        let second_epoch = report.outcomes[1]
            .executed_epoch_et
            .expect("second event command should execute");
        assert!(
            second_epoch > first_epoch + 0.5 * period,
            "matching event-triggered commands must keep distinct execution epochs"
        );
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(first_epoch));
        assert_eq!(report.outcomes[1].executed_epoch_et, Some(second_epoch));
        assert!((report.executed_delta_v_mps - 100.0).abs() < 1.0e-9);
    }

    #[test]
    fn maneuver_report_preserves_declaration_order_for_fixed_and_event_commands() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let r: f64 = 7000.0;
        let v = (398600.4418 / r).sqrt() * 1.3;
        let a = r / (2.0 - r * v * v / 398600.4418);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / 398600.4418).sqrt();
        let t_eval: Vec<f64> = (0..=16)
            .map(|index| 2.5 * period * index as f64 / 16.0)
            .collect();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                StateLayout::Translational6,
                vec![r, 0.0, 0.0, 0.0, v, 0.0],
            )
            .expect("eccentric state should build"),
            PropagationOptions::new(
                t_eval,
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-12,
                    atol: 1.0e-12,
                    max_step: 120.0,
                    min_step: 1.0e-12,
                    max_steps: 10_000,
                },
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )
            .expect("propagation options should build"),
            ManeuverPlan::new(vec![
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(60.0, [0.0, 0.02, 0.0])),
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
            ])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        let report = response
            .maneuver_report
            .expect("maneuvered propagation should produce a maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].command_index, 0);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[0].scheduled_epoch_et, Some(60.0));
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(60.0));
        let event_epoch = report.outcomes[1]
            .executed_epoch_et
            .expect("event-triggered command should execute");
        assert!(event_epoch > 60.0);
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(60.0));
        assert_eq!(report.outcomes[1].executed_epoch_et, Some(event_epoch));
    }

    #[test]
    fn maneuver_report_distinguishes_unresolved_and_skipped_commands() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let r: f64 = 7000.0;
        let v = (398600.4418 / r).sqrt() * 1.3;
        let a = r / (2.0 - r * v * v / 398600.4418);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / 398600.4418).sqrt();
        let t_eval: Vec<f64> = (0..=16)
            .map(|index| 2.0 * period * index as f64 / 16.0)
            .collect();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                StateLayout::Translational6,
                vec![r, 0.0, 0.0, 0.0, v, 0.0],
            )
            .expect("eccentric state should build"),
            PropagationOptions::new(
                t_eval,
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-12,
                    atol: 1.0e-12,
                    max_step: 120.0,
                    min_step: 1.0e-12,
                    max_steps: 10_000,
                },
                NativeEventConfig::from_parts(
                    Some("plane_crossing"),
                    1,
                    1000.0,
                    EventOptions::default(),
                ),
                DiagnosticsOptions::default(),
            )
            .expect("propagation options should build"),
            ManeuverPlan::new(vec![
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec {
                    trigger: BurnTrigger::Event(EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: Some([0.0, 10.0]),
                        offset: 0.0,
                    }),
                    delta_v: [0.0, 0.05, 0.0],
                    frame: Default::default(),
                }),
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
            ])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        let report = response
            .maneuver_report
            .expect("maneuvered propagation should produce a maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].command_index, 0);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Unresolved);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[1].status, ManeuverOutcomeStatus::Skipped);
        assert_eq!(report.unresolved_command_count, 1);
        assert_eq!(report.outcomes[0].executed_epoch_et, None);
        assert_eq!(report.outcomes[1].executed_epoch_et, None);
    }

    #[test]
    fn declaration_order_skips_fixed_epoch_commands_after_late_event_resolution() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let r: f64 = 7000.0;
        let v = (398600.4418 / r).sqrt() * 1.3;
        let a = r / (2.0 - r * v * v / 398600.4418);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / 398600.4418).sqrt();
        let t_eval: Vec<f64> = (0..=16)
            .map(|index| 2.0 * period * index as f64 / 16.0)
            .collect();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            SpacecraftState::from_state_vector(
                TimeTag::EphemerisTime(0.0),
                FrameSpec::physical("J2000"),
                StateLayout::Translational6,
                vec![r, 0.0, 0.0, 0.0, v, 0.0],
            )
            .expect("eccentric state should build"),
            PropagationOptions::new(
                t_eval,
                IntegratorConfig {
                    method: IntegratorMethod::Dop853,
                    order: 4,
                    rtol: 1.0e-12,
                    atol: 1.0e-12,
                    max_step: 120.0,
                    min_step: 1.0e-12,
                    max_steps: 10_000,
                },
                NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                DiagnosticsOptions::default(),
            )
            .expect("propagation options should build"),
            ManeuverPlan::new(vec![
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Apoapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Inertial,
                )),
                ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(60.0, [0.0, 0.02, 0.0])),
            ])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");
        let report = response
            .maneuver_report
            .expect("maneuvered propagation should produce a maneuver report");

        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].command_index, 0);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Executed);
        assert_eq!(report.outcomes[1].command_index, 1);
        assert_eq!(report.outcomes[1].status, ManeuverOutcomeStatus::Skipped);
        assert_eq!(report.outcomes[1].scheduled_epoch_et, Some(60.0));
        let first_epoch = report.outcomes[0]
            .executed_epoch_et
            .expect("event-triggered command should execute");
        assert!(
            first_epoch > 60.0,
            "event-triggered command should resolve after the later fixed epoch"
        );
        assert_eq!(report.outcomes[1].executed_epoch_et, None);
    }

    #[test]
    fn maneuvered_runs_preserve_step_counts_on_trajectory_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 120.0, 240.0, 360.0]),
            impulsive_plan(vec![ImpulsiveBurnSpec::new(180.0, [0.0, 0.05, 0.0])]),
        )
        .expect("scenario request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("maneuver propagation should run");

        assert!(
            response.trajectory.metadata().accepted_steps > 0,
            "maneuvered propagation must preserve accepted step counts on the canonical response path"
        );
    }

    #[test]
    fn maneuver_output_is_resampled_when_time_grid_differs_at_same_length() {
        let trajectory = Trajectory::new_internal(
            vec![0.0, 1.0],
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0],
            3,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Arbitrary,
                accepted_steps: 1,
                rejected_steps: 0,
            },
            None,
        )
        .expect("synthetic trajectory should build");

        assert!(should_resample_maneuver_output_to_grid(
            &trajectory,
            &[0.0, 2.0]
        ));
    }

    #[test]
    fn mixed_maneuver_plans_run_through_prepared_propagation() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let mixed_plan = ManeuverPlan::new(vec![
            ManeuverCommand::Finite(FiniteBurnSpec {
                thruster_throttles: vec![("main".to_string(), 1.0)],
                trigger: BurnTrigger::Epoch(0.0),
                duration: FiniteBurnDuration::FixedSeconds(30.0),
                frame: FrameReference::integration_origin(BurnFrame::Inertial),
                guidance: Arc::new(FixedGuidance {
                    direction: [0.0, 1.0, 0.0],
                    throttle: 1.0,
                }),
            }),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(60.0, [0.0, 0.05, 0.0])),
        ])
        .expect("mixed maneuver plan should build")
        .into_inner();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 30.0, 60.0, 90.0]),
            mixed_plan,
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("mixed maneuver propagation should succeed");

        assert_eq!(
            response.trajectory.metadata().state_layout,
            StateLayout::TranslationalMass7
        );
        let report = response
            .maneuver_report
            .expect("mixed maneuver propagation should expose the canonical maneuver report");
        assert_eq!(report.outcomes.len(), 2);
        assert_eq!(report.outcomes[0].executed_epoch_et, Some(0.0));
        assert_eq!(report.outcomes[1].executed_epoch_et, Some(60.0));
    }

    #[test]
    fn finite_burn_plan_augments_state_and_surfaces_thrust_derivatives() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 10.0, 20.0, 30.0]),
            finite_burn_plan("main", FiniteBurnDuration::FixedSeconds(30.0)),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");

        assert_eq!(response.trajectory.dim(), 7);
        assert_eq!(
            response.trajectory.metadata().state_layout,
            StateLayout::TranslationalMass7
        );
        let derivatives = response
            .trajectory
            .derivatives_flat()
            .expect("finite burn trajectory should carry derivatives");
        assert!(
            derivatives[4] > 0.003,
            "expected positive thrust acceleration in vy derivative, got {}",
            derivatives[4]
        );
    }

    #[test]
    fn finite_burn_plan_depletes_mass_during_propagation() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 30.0, 60.0]),
            finite_burn_plan("main", FiniteBurnDuration::FixedSeconds(60.0)),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");
        let final_state = response
            .trajectory
            .final_state()
            .expect("final finite-burn state should materialize");

        assert_eq!(final_state.state_layout(), StateLayout::TranslationalMass7);
        assert!(
            final_state.mass_kg().expect("mass state should be present") < 500.0,
            "finite burn should consume propellant, got {:?}",
            final_state.mass_kg()
        );
    }

    #[test]
    fn finite_burn_vnb_guidance_is_rotated_into_inertial_frame() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![("main".to_string(), 1.0)],
            trigger: BurnTrigger::Epoch(0.0),
            duration: FiniteBurnDuration::FixedSeconds(60.0),
            frame: FrameReference::integration_origin(BurnFrame::Vnb),
            guidance: Arc::new(FixedGuidance {
                direction: [1.0, 0.0, 0.0],
                throttle: 1.0,
            }),
        })])
        .expect("finite burn plan should build")
        .into_inner();
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 30.0, 60.0]),
            plan,
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");
        let derivatives = response
            .trajectory
            .derivatives_flat()
            .expect("finite burn trajectory should carry derivatives");
        let expected_gravity_x = -398600.4418 / (6678.0 * 6678.0);

        assert!(
            (derivatives[3] - expected_gravity_x).abs() < 1.0e-8,
            "VNB-aligned finite thrust should preserve the baseline radial gravity term, got {}",
            derivatives[3],
        );
        assert!(
            derivatives[4] > 0.003,
            "VNB-aligned finite thrust should accelerate along inertial velocity, got {}",
            derivatives[4]
        );
    }

    #[test]
    fn finite_burn_with_unknown_thruster_name_is_rejected() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 10.0]),
            finite_burn_plan("missing", FiniteBurnDuration::FixedSeconds(10.0)),
        )
        .expect("scenario request should build");

        let err = match PropagationService::propagate(request, ctx) {
            Ok(_) => panic!("unknown finite-burn thruster should fail"),
            Err(err) => err.to_string(),
        };

        assert!(
            err.contains("thruster") && err.contains("missing"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn until_depletion_finite_burn_stops_consuming_propellant_when_tank_runs_dry() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("scenario should build"),
            propulsive_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 200.0, 400.0]),
            finite_burn_plan("main", FiniteBurnDuration::UntilDepletion),
        )
        .expect("scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("finite burn propagation should succeed");
        let final_state = response
            .trajectory
            .final_state()
            .expect("final finite-burn state should materialize");

        assert_eq!(final_state.state_layout(), StateLayout::TranslationalMass7);
        assert!(
            final_state.mass_kg().expect("mass state should be present") <= 490.0 + 1.0e-6,
            "until-depletion burn should stop at dry mass, got {:?}",
            final_state.mass_kg()
        );
    }

    #[test]
    fn scenario_backed_nbody_prepare_exposes_prepared_model_and_environment() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");

        assert_eq!(prepared.dynamics.model.dim(), 6);
        assert!(
            prepared
                .dynamics
                .environment
                .as_ref()
                .and_then(|environment| environment.nbody_ephemeris())
                .is_some()
        );
        assert_eq!(prepared.y0.len(), 6);
    }

    #[test]
    fn resolved_environment_propagation_runs_through_the_same_service_contract() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");
        let inputs = request.execution_inputs().expect("inputs should derive");
        let shared_context = SharedPropagationContext::from_scenario(
            request.scenario_spec().as_ref(),
            &inputs.t_eval,
            ctx,
        )
        .expect("scenario should resolve");

        let response = PropagationService::prepare_with_shared_context(request, shared_context)
            .and_then(PropagationService::run)
            .expect("pre-resolved propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 3);
        assert_eq!(response.trajectory.dim(), 6);
    }

    #[test]
    fn scenario_backed_nbody_prepare_resolves_named_body_soi_and_frame_origin_runtime() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::new(vec![ManeuverCommand::Impulsive({
                let mut burn = ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::SoiEntry {
                            body: crate::dynamics::maneuvers::EventBodyRef::name("moon"),
                        },
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Vnb,
                );
                burn.frame = crate::dynamics::maneuvers::FrameReference {
                    basis: BurnFrame::Vnb,
                    origin: crate::dynamics::maneuvers::FrameOriginRef::Body("moon".into()),
                };
                burn
            })])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");
        let environment = prepared
            .dynamics
            .environment
            .as_ref()
            .expect("scenario-backed preparation should keep its resolved environment");
        let moon = BodyId::new("moon").expect("body id should build");
        let moon_position = environment
            .body_provider(&moon)
            .expect("prepared environment should expose moon provider")
            .position_at(0.0);
        let moon_soi = environment
            .soi_radius_km(&moon)
            .expect("prepared environment should expose moon SOI");

        let PreparedRuntimeCommand::Impulsive(impulsive) = &prepared.execution_plan.commands()[0]
        else {
            panic!("prepared runtime command should be impulsive");
        };
        let PreparedBurnTrigger::Event(trigger) = &impulsive.trigger else {
            panic!("prepared runtime command should keep an event trigger");
        };
        let mut soi_entry = crate::dynamics::maneuvers::event_conditions::build_event_fn(&trigger.condition)
            .expect("prepared SOI-entry trigger should build");
        let outside_value = (soi_entry.func)(
            0.0,
            &[
                moon_position[0] + moon_soi + 10.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
        )
        .expect("prepared SOI-entry trigger should evaluate outside the SOI");
        let inside_value = (soi_entry.func)(
            0.0,
            &[
                moon_position[0] + moon_soi - 10.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
        )
        .expect("prepared SOI-entry trigger should evaluate inside the SOI");
        assert!(outside_value > 0.0);
        assert!(inside_value < 0.0);

        let moon_origin = crate::dynamics::maneuvers::event_conditions::resolve_frame_origin(
            &impulsive.frame_resolver,
            &[
                moon_position[0] + moon_soi + 5.0,
                moon_position[1],
                moon_position[2],
                0.0,
                0.0,
                0.0,
            ],
            0.0,
        );
        assert_eq!(moon_origin[0], moon_position[0]);
        assert_eq!(moon_origin[1], moon_position[1]);
        assert_eq!(moon_origin[2], moon_position[2]);
    }

    #[test]
    fn scenario_backed_prepare_enriches_runtime_for_named_event_and_frame_origin_bodies() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let moon = BodyId::new("moon").expect("body id should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![BodyId::new("earth").expect("body id should build")],
                Vec::new(),
            )
            .expect("two-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::new(vec![ManeuverCommand::Impulsive({
                let mut burn = ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::SoiEntry {
                            body: crate::dynamics::maneuvers::EventBodyRef::name("moon"),
                        },
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.05, 0.0],
                    BurnFrame::Vnb,
                );
                burn.frame = FrameReference {
                    basis: BurnFrame::Vnb,
                    origin: FrameOriginRef::Body("moon".into()),
                };
                burn
            })])
            .expect("maneuver plan should build")
            .into_inner(),
        )
        .expect("two-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("named maneuver runtime should prepare through environment resolution");
        let environment = prepared
            .dynamics
            .environment
            .as_ref()
            .expect("scenario-backed preparation should keep its resolved environment");

        assert!(environment.body_provider(&moon).is_some());
        assert!(environment.soi_radius_km(&moon).is_some());
    }

    #[test]
    fn scenario_backed_nbody_prepare_resolves_symbolic_eclipse_runtime() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::NBody,
                "J2000",
                Some(0.0),
                Some(BodyId::new("earth").expect("body id should build")),
                vec![
                    BodyId::new("earth").expect("body id should build"),
                    BodyId::new("moon").expect("body id should build"),
                    BodyId::new("sun").expect("body id should build"),
                ],
                Vec::new(),
            )
            .expect("n-body scenario should build"),
            translational_spacecraft(),
            inertial_translational_state(),
            propagation_options(vec![0.0, 300.0, 600.0]),
            ManeuverPlan::default(),
        )
        .expect("n-body scenario request should build");

        let prepared = PropagationService::prepare_with_context(request, ctx)
            .expect("n-body scenario should prepare");
        let environment = prepared
            .dynamics
            .environment
            .as_ref()
            .expect("scenario-backed preparation should keep its resolved environment");
        let moon = BodyId::new("moon").expect("body id should build");
        let sun = BodyId::new("sun").expect("body id should build");
        let moon_position = environment
            .body_provider(&moon)
            .expect("prepared environment should expose moon provider")
            .position_at(0.0);
        let sun_position = environment
            .body_provider(&sun)
            .expect("prepared environment should expose sun provider")
            .position_at(0.0);
        let occulting_radius = environment
            .resolved_body(&moon)
            .expect("prepared environment should expose moon metadata")
            .radius_km;
        let axis = [
            moon_position[0] - sun_position[0],
            moon_position[1] - sun_position[1],
            moon_position[2] - sun_position[2],
        ];
        let axis_norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
            .sqrt()
            .max(1.0);
        let spacecraft_state = [
            moon_position[0] + axis[0] * (occulting_radius + 10.0) / axis_norm,
            moon_position[1] + axis[1] * (occulting_radius + 10.0) / axis_norm,
            moon_position[2] + axis[2] * (occulting_radius + 10.0) / axis_norm,
            0.0,
            0.0,
            0.0,
        ];

        let prepared_entry = crate::dynamics::maneuvers::event_conditions::prepare_event_condition(
            &crate::dynamics::maneuvers::types::EventCondition::EclipseEntry {
                occulting_body: crate::dynamics::maneuvers::types::EventBodyRef::name("moon"),
                sun: crate::dynamics::maneuvers::types::EventBodyRef::name("sun"),
            },
            environment.as_ref(),
        )
        .expect("prepared eclipse-entry trigger should resolve");
        let mut eclipse_entry = crate::dynamics::maneuvers::event_conditions::build_event_fn(&prepared_entry)
            .expect("prepared eclipse-entry trigger should build");
        let entry_value = (eclipse_entry.func)(0.0, &spacecraft_state)
            .expect("prepared eclipse-entry trigger should evaluate");
        assert!(entry_value.is_finite());

        let prepared_exit = crate::dynamics::maneuvers::event_conditions::prepare_event_condition(
            &crate::dynamics::maneuvers::types::EventCondition::EclipseExit {
                occulting_body: crate::dynamics::maneuvers::types::EventBodyRef::name("moon"),
                sun: crate::dynamics::maneuvers::types::EventBodyRef::name("sun"),
            },
            environment.as_ref(),
        )
        .expect("prepared eclipse-exit trigger should resolve");
        let mut eclipse_exit = crate::dynamics::maneuvers::event_conditions::build_event_fn(&prepared_exit)
            .expect("prepared eclipse-exit trigger should build");
        let exit_value = (eclipse_exit.func)(0.0, &spacecraft_state)
            .expect("prepared eclipse-exit trigger should evaluate");
        assert!(exit_value.is_finite());
    }

    #[test]
    fn registered_model_analysis_uses_supplied_environment_for_central_body_frames() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("two-body scenario should build");
        let shared_context =
            SharedPropagationContext::from_scenario(&scenario, &[0.0, 30.0, 60.0], ctx)
                .expect("scenario should resolve");
        let model = crate::dynamics::dynamics::two_body::TwoBody::new(398600.4418);
        let mut burn = ImpulsiveBurnSpec::new(30.0, [0.0, 0.01, 0.0]);
        burn.frame = FrameReference::new(BurnFrame::Lvlh, FrameOriginRef::CentralBody);
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(burn)])
            .expect("analysis maneuver plan should validate")
            .into_inner();

        let response = PropagationService::propagate_registered_model_analysis(
            &model,
            &[6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            &plan,
            vec![0.0, 30.0, 60.0],
            integrator_config(),
            shared_context.clone(),
        )
        .expect("registered-model analysis should honor the supplied environment");

        let report = response
            .maneuver_report
            .expect("registered-model analysis should emit a maneuver report");
        assert_eq!(report.outcomes.len(), 1);
        assert_eq!(report.outcomes[0].status, ManeuverOutcomeStatus::Executed);
    }

