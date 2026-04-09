use super::{diagnostics::collect_requested_accel_diagnostics, request::PropagationRequest};
use crate::{
    context::Context,
    dynamics::{
        DynamicsRequest, DynamicsService, PropagationDynamics, build_n_body_model_spec,
        cache::CacheStats,
        context::StateFrame,
        perturbations::{AccelDiagnostics, egm_service::egm_cache_snapshot},
        providers::{ProviderCacheStats, ResolvedEnvironment},
    },
    errors::LeibnizResult,
    integrators::{self, IntegrationResult},
    jit::JitSystem,
    maneuvers::{
        event_conditions::EventContext, sequence::propagate_with_maneuvers_ctx, types::ManeuverPlan,
    },
    observability::run_observed,
    trajectory::{Frame, FrameAxes, FrameOrigin, InertialAxes, Trajectory, TrajectoryMetadata},
    validation::{Validatable, Validated},
};

/// Outcome of an event detection during propagation.
///
/// Produced when an event function's zero-crossing is detected and located.
/// `None` at the `PropagationResponse` level means no event was triggered.
#[derive(Debug, Clone)]
pub struct EventOutcome {
    /// Time at which the event surface was crossed.
    pub time: f64,
    /// State vector at the event epoch.
    pub state: Vec<f64>,
    /// Direction of the zero-crossing (rising, falling, or at-surface).
    pub edge: crate::events::EventEdge,
    /// Switching function value at the refined event time (should be near zero).
    pub value: f64,
}

pub struct PropagationResponse {
    pub trajectory: Trajectory,
    pub event: Option<EventOutcome>,
    pub accel_diagnostics: Option<AccelDiagnostics>,
    pub resolved_maneuver_epochs: Vec<f64>,
    pub provider_cache_stats: ProviderCacheStats,
    pub egm_cache_stats: CacheStats,
}

/// Consume an `IntegrationResult`, moving times/states/derivatives into a
/// `Trajectory` and returning the remaining fields.
fn build_trajectory_owned(
    result: IntegrationResult,
    model: &dyn PropagationDynamics,
    epoch_et: Option<f64>,
    origin: FrameOrigin,
) -> LeibnizResult<(Trajectory, Option<EventOutcome>)> {
    let ctx = model.context();
    let event = if result.event_hit {
        Some(EventOutcome {
            time: result.event_time.unwrap_or(f64::NAN),
            state: result.event_state.unwrap_or_default(),
            edge: result
                .event_edge
                .unwrap_or(crate::events::EventEdge::AtSurface),
            value: result.event_value.unwrap_or(f64::NAN),
        })
    } else {
        None
    };
    // Map DynamicsContext.frame (StateFrame) → FrameAxes
    let axes = match ctx.frame {
        StateFrame::InertialCartesian => FrameAxes::Inertial(InertialAxes::J2000),
        StateFrame::Cr3bpRotating => match &origin {
            FrameOrigin::SystemBarycenter { primary, secondary } => FrameAxes::Synodic {
                primary: primary.clone(),
                secondary: secondary.clone(),
            },
            _ => FrameAxes::Synodic {
                primary: "unknown".into(),
                secondary: "unknown".into(),
            },
        },
        StateFrame::Unknown => FrameAxes::Unknown,
    };
    let frame = Frame::new(origin, axes);
    let trajectory = Trajectory::new(
        result.times,
        result.states_flat,
        result.dim,
        frame,
        ctx.units,
        TrajectoryMetadata {
            epoch_et,
            state_layout: ctx.state_layout,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
        },
        Some(result.derivatives_flat),
    )?;
    Ok((trajectory, event))
}

pub struct PropagationService;

impl PropagationService {
    pub fn propagate(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PropagationResponse> {
        let prepared = Self::prepare_with_context(request, ctx)?;
        Self::run(prepared)
    }

    pub fn prepare(request: PropagationRequest) -> LeibnizResult<PreparedPropagation> {
        let validated = Validatable::validate(request)?;
        PreparedPropagation::from_request(validated)
    }

    pub fn prepare_with_context(
        request: PropagationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedPropagation> {
        let validated = Validatable::validate(request)?;
        PreparedPropagation::from_request_with_context(validated, ctx)
    }

    pub fn run(prepared: PreparedPropagation) -> LeibnizResult<PropagationResponse> {
        run_observed(
            "propagation.run",
            || -> LeibnizResult<PropagationResponse> {
                if prepared.maneuver_plan.is_empty() {
                    Self::run_continuous(prepared)
                } else {
                    Self::run_with_maneuvers(prepared)
                }
            },
        )
    }

    fn run_continuous(mut prepared: PreparedPropagation) -> LeibnizResult<PropagationResponse> {
        let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
        let result = integrators::dispatch(
            prepared.integrator,
            &mut rhs_cb,
            &prepared.y0,
            &prepared.t_eval,
            prepared.diagnostics.return_accel_diagnostics,
            prepared.event.as_mut(),
            &prepared.event_options,
        )?;
        // Collect diagnostics before consuming the integration result (needs
        // internal_times/internal_states_flat which are not kept on Trajectory).
        let accel_diagnostics = collect_requested_accel_diagnostics(
            prepared.diagnostics,
            &result,
            prepared.model.as_ref(),
        );
        let (trajectory, event) = build_trajectory_owned(
            result,
            prepared.model.as_ref(),
            prepared.epoch_et,
            prepared.origin,
        )?;
        let provider_cache_stats = prepared.environment.cache_stats();
        let egm_cache_stats = egm_cache_snapshot().stats;
        Ok(PropagationResponse {
            trajectory,
            event,
            accel_diagnostics,
            resolved_maneuver_epochs: Vec::new(),
            provider_cache_stats,
            egm_cache_stats,
        })
    }

    fn run_with_maneuvers(prepared: PreparedPropagation) -> LeibnizResult<PropagationResponse> {
        let t_start = prepared.t_eval[0];
        let t_end = prepared.t_eval[prepared.t_eval.len() - 1];
        let steps_per_segment = prepared.t_eval.len().max(2);

        let traj = propagate_with_maneuvers_ctx(
            prepared.model.as_ref(),
            &prepared.y0,
            prepared.maneuver_plan.burns(),
            [t_start, t_end],
            prepared.integrator,
            steps_per_segment,
            prepared.event,
            prepared.event_options,
            &prepared.event_context,
        )?;

        // Build resolved epoch list matching original burn order
        let resolved_maneuver_epochs: Vec<f64> = prepared
            .maneuver_plan
            .burns()
            .iter()
            .map(|orig| {
                use crate::maneuvers::types::BurnTrigger;
                if let BurnTrigger::Epoch(ep) = &orig.trigger {
                    return *ep;
                }
                traj.burns
                    .iter()
                    .find(|ab| {
                        ab.delta_v == orig.delta_v
                            && ab.frame == orig.frame
                            && ab.is_event_trigger()
                    })
                    .and_then(|ab| ab.resolved_epoch)
                    .unwrap_or(f64::NAN)
            })
            .collect();

        let result = traj.to_integration_result(prepared.model.as_ref());
        // Collect diagnostics before consuming the integration result.
        let accel_diagnostics = collect_requested_accel_diagnostics(
            prepared.diagnostics,
            &result,
            prepared.model.as_ref(),
        );
        let (trajectory, event) = build_trajectory_owned(
            result,
            prepared.model.as_ref(),
            prepared.epoch_et,
            prepared.origin,
        )?;
        let provider_cache_stats = prepared.environment.cache_stats();
        let egm_cache_stats = egm_cache_snapshot().stats;
        Ok(PropagationResponse {
            trajectory,
            event,
            accel_diagnostics,
            resolved_maneuver_epochs,
            provider_cache_stats,
            egm_cache_stats,
        })
    }
}

pub struct PreparedPropagation {
    y0: Vec<f64>,
    t_eval: Vec<f64>,
    integrator: crate::integrators::IntegratorConfig,
    event: Option<crate::integrators::EventFn<'static>>,
    event_options: super::events::EventOptions,
    model: Box<dyn PropagationDynamics>,
    diagnostics: super::diagnostics::DiagnosticsOptions,
    environment: ResolvedEnvironment,
    maneuver_plan: ManeuverPlan,
    event_context: EventContext,
    epoch_et: Option<f64>,
    origin: crate::trajectory::FrameOrigin,
}

impl PreparedPropagation {
    fn from_request(validated: Validated<PropagationRequest>) -> LeibnizResult<Self> {
        Self::from_request_inner(validated, None)
    }

    fn from_request_with_context(
        validated: Validated<PropagationRequest>,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        Self::from_request_inner(validated, Some(ctx))
    }

    fn from_request_inner(
        validated: Validated<PropagationRequest>,
        ctx: Option<Context<'_>>,
    ) -> LeibnizResult<Self> {
        let request = validated.into_inner();
        let legacy_environment = request.legacy_environment();
        let event = request.build_event_fn()?;
        let epoch_et = request.epoch_et;
        let origin = request.frame_origin();
        let super::request::PropagationRequest {
            model,
            spacecraft: _,
            initial_state: _,
            scenario: _,
            options: _,
            y0,
            t_eval,
            integrator,
            perturbations,
            event: _,
            event_options,
            diagnostics,
            maneuver_plan,
            event_context,
            epoch_et: _,
            central_body: _,
            ..
        } = request;
        let (model, environment) = match model {
            super::request::PropagationModel::Spec(model_spec) => {
                let validated_dynamics = Validatable::validate(DynamicsRequest::new(
                    model_spec,
                    legacy_environment.unwrap_or_default(),
                    perturbations,
                ))?;
                let prepared = DynamicsService::prepare(validated_dynamics)?;
                (prepared.model, prepared.environment)
            }
            super::request::PropagationModel::Scenario(scenario) => match &scenario.dynamics {
                crate::scenario::DynamicsSpec::Custom {
                    equations,
                    constants,
                } => {
                    let expr_refs = equations.iter().map(String::as_str).collect::<Vec<_>>();
                    let model = JitSystem::compile(&expr_refs, constants)?;
                    let model: Box<dyn PropagationDynamics> = Box::new(model);
                    (model, ResolvedEnvironment::empty())
                }
                crate::scenario::DynamicsSpec::TwoBody { .. }
                | crate::scenario::DynamicsSpec::Cr3bp { .. }
                | crate::scenario::DynamicsSpec::NBody => {
                    let ctx = ctx.ok_or_else(|| {
                        crate::errors::LeibnizError::runtime(
                            "scenario-backed propagation requires Context-backed preparation",
                        )
                    })?;
                    let environment = ctx.resolve_environment(&scenario, &t_eval)?;
                    let model_spec = match &scenario.dynamics {
                        crate::scenario::DynamicsSpec::TwoBody { .. }
                        | crate::scenario::DynamicsSpec::Cr3bp { .. } => {
                            scenario.to_model_spec()?
                        }
                        crate::scenario::DynamicsSpec::NBody => {
                            let nbody = environment.nbody_ephemeris().ok_or_else(|| {
                                crate::errors::LeibnizError::runtime(
                                    "n-body environment resolution did not produce ephemeris data",
                                )
                            })?;
                            build_n_body_model_spec(
                                nbody.central_mu,
                                nbody.third_body_mus.clone(),
                                std::sync::Arc::<[f64]>::from(
                                    nbody.third_body_positions_flat.clone(),
                                ),
                                std::sync::Arc::<[f64]>::from(nbody.sample_times_rel.clone()),
                            )?
                        }
                        crate::scenario::DynamicsSpec::Custom { .. } => unreachable!(),
                    };
                    let validated_dynamics = Validatable::validate(DynamicsRequest::new(
                        model_spec,
                        environment,
                        perturbations,
                    ))?;
                    let prepared = DynamicsService::prepare(validated_dynamics)?;
                    (prepared.model, prepared.environment)
                }
            },
            super::request::PropagationModel::Custom(model) => {
                (model, ResolvedEnvironment::empty())
            }
        };
        Ok(Self {
            y0,
            t_eval,
            integrator,
            event,
            event_options,
            model,
            diagnostics,
            environment,
            maneuver_plan,
            event_context,
            epoch_et,
            origin,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::{collections::HashMap, sync::Arc};

    use super::PropagationService;
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        dynamics::{
            HamiltonianModel, NBodyEphemerisData, build_nbody_ephemeris_from_registry,
            perturbations::srp::EclipseModel,
            providers::{
                ProviderBundleSpec, ProviderKey, ProviderSpec, ResolvedEnvironment,
                SampledVectorProviderSpec,
            },
        },
        errors::{LeibnizError, LeibnizResult},
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::{event_conditions::EventContext, types::ManeuverPlan},
        polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        propagation::{
            diagnostics::DiagnosticsOptions,
            events::EventOptions,
            options::PropagationOptions,
            request::{
                HamiltonianInputs, NBodyInputs, NativeEventConfig, PropagationParams,
                PropagationRequest,
            },
        },
        scenario::{BodyId, DynamicsSpec, PerturbationSpec, ScenarioSpec, SrpPerturbationSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        spice::SpiceBackend,
        units::{BodyRadiusKm, GravParam},
    };

    fn harmonic_oscillator_model() -> HamiltonianModel {
        HamiltonianModel::from_polynomial_system(harmonic_oscillator_system())
    }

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

    fn translational_state(epoch_et: f64) -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(epoch_et),
            FrameSpec::physical("J2000"),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("spacecraft state should build")
    }

    fn srp_two_body_scenario() -> ScenarioSpec {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationSpec {
                body: BodyId::new("earth").expect("body id should build"),
                occulting_body_radius_km: BodyRadiusKm::new(6378.137),
                sun_radius_km: BodyRadiusKm::new(695700.0),
                eclipse_model: EclipseModel::Conical,
            })],
        )
        .expect("two-body SRP scenario should build")
    }

    fn symbolic_nbody_scenario() -> ScenarioSpec {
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
        .expect("symbolic n-body scenario should build")
    }

    fn legacy_spice_provider_bundle(
        central_body_spice_id: &str,
        epoch_et: f64,
        t_span: (f64, f64),
        spice: &dyn SpiceBackend,
    ) -> ProviderBundleSpec {
        const SPICE_PROVIDER_SAMPLES: usize = 200;

        let sample_times_rel: Vec<f64> = if SPICE_PROVIDER_SAMPLES <= 1 {
            vec![t_span.0]
        } else {
            (0..SPICE_PROVIDER_SAMPLES)
                .map(|i| {
                    t_span.0
                        + (t_span.1 - t_span.0) * (i as f64) / ((SPICE_PROVIDER_SAMPLES - 1) as f64)
                })
                .collect()
        };
        let sample_times_abs: Vec<f64> = sample_times_rel.iter().map(|&t| epoch_et + t).collect();
        let times = Arc::<[f64]>::from(sample_times_rel);

        let mut providers = ProviderBundleSpec::default();
        if central_body_spice_id == "10" {
            let zeros = Arc::<[f64]>::from(vec![0.0; SPICE_PROVIDER_SAMPLES * 3]);
            providers.insert(
                ProviderKey::Sun,
                ProviderSpec::Vector(SampledVectorProviderSpec::new(zeros.clone(), times.clone())),
            );
            providers.insert(
                ProviderKey::CentralBody,
                ProviderSpec::Vector(SampledVectorProviderSpec::new(zeros, times)),
            );
            return providers;
        }

        let sun_states = spice
            .spkezr_batch(
                "10",
                &sample_times_abs,
                "ECLIPJ2000",
                "NONE",
                central_body_spice_id,
            )
            .expect("mock spice should provide Sun states");
        let mut sun_positions = Vec::with_capacity(sun_states.len() * 3);
        for state in &sun_states {
            sun_positions.extend_from_slice(&state[..3]);
        }

        providers.insert(
            ProviderKey::Sun,
            ProviderSpec::Vector(SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(sun_positions),
                times.clone(),
            )),
        );
        providers.insert(
            ProviderKey::CentralBody,
            ProviderSpec::Vector(SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(vec![0.0; SPICE_PROVIDER_SAMPLES * 3]),
                times,
            )),
        );
        providers
    }

    fn legacy_nbody_provider_bundle(data: &NBodyEphemerisData) -> ProviderBundleSpec {
        let positions = Arc::<[f64]>::from(data.all_positions_flat.clone());
        let times = Arc::<[f64]>::from(data.sample_times_rel.clone());
        let n_samples = data.sample_times_rel.len();
        let mut providers = ProviderBundleSpec::default();

        if let Some(sun_body_index) = data.sun_body_index {
            providers.insert(
                ProviderKey::Sun,
                ProviderSpec::Vector(
                    SampledVectorProviderSpec::new(positions.clone(), times.clone())
                        .with_offset(sun_body_index * n_samples * 3),
                ),
            );
        }

        if let Some(central_body_index) = data.central_body_index {
            providers.insert(
                ProviderKey::CentralBody,
                ProviderSpec::Vector(
                    SampledVectorProviderSpec::new(positions, times)
                        .with_offset(central_body_index * n_samples * 3),
                ),
            );
        }

        providers
    }

    fn final_state(response: &super::PropagationResponse) -> [f64; 6] {
        let states = response.trajectory.states_flat();
        let tail = &states[states.len() - 6..];
        [tail[0], tail[1], tail[2], tail[3], tail[4], tail[5]]
    }

    fn assert_state_close(lhs: [f64; 6], rhs: [f64; 6], tol: f64) {
        for (left, right) in lhs.into_iter().zip(rhs) {
            assert!(
                (left - right).abs() <= tol,
                "state mismatch: left={left}, right={right}, tol={tol}"
            );
        }
    }

    #[test]
    fn runs_custom_hamiltonian_model_through_propagation_service() {
        let request = PropagationRequest::from_custom_model_unvalidated(
            Box::new(harmonic_oscillator_model()),
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![0.0, 0.1],
            integrator_config(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("request should build");

        let prepared = PropagationService::prepare(request).expect("request should prepare");
        let response = PropagationService::run(prepared)
            .expect("custom Hamiltonian propagation should succeed");
        let (q0, p0) = final_q0_p0(&response);

        assert!((q0 - 0.9950041652780258).abs() < 1e-6);
        assert!((p0 + 0.09983341664682815).abs() < 1e-6);
        assert_eq!(response.trajectory.dim(), 6);
        assert_eq!(response.trajectory.n_points(), 2);
        assert!(response.trajectory.metadata().epoch_et.is_none());
    }

    #[test]
    fn spec_hamiltonian_path_matches_custom_path() {
        let system = harmonic_oscillator_system();
        let custom_request = PropagationRequest::from_custom_model_unvalidated(
            Box::new(HamiltonianModel::from_polynomial_system(system.clone())),
            vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            vec![0.0, 0.1],
            integrator_config(),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        )
        .expect("custom request should build");
        let custom_prepared =
            PropagationService::prepare(custom_request).expect("custom request should prepare");
        let custom_response = PropagationService::run(custom_prepared)
            .expect("custom Hamiltonian propagation should succeed");

        let spec_request = PropagationRequest::from_hamiltonian_inputs(
            HamiltonianInputs {
                jac_h: system.jac_h,
                clmo: system.clmo,
            },
            PropagationParams {
                y0: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                t_eval: vec![0.0, 0.1],
                integrator: integrator_config(),
                perturbations: Vec::new(),
                event: crate::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                diagnostics: DiagnosticsOptions::default(),
                maneuver_plan: ManeuverPlan::default(),
                event_context: crate::maneuvers::event_conditions::EventContext::default(),
            },
        )
        .expect("descriptor-backed Hamiltonian request should build");
        let spec_prepared =
            PropagationService::prepare(spec_request).expect("spec request should prepare");
        let spec_response = PropagationService::run(spec_prepared)
            .expect("spec Hamiltonian propagation should succeed");

        let (custom_q0, custom_p0) = final_q0_p0(&custom_response);
        let (spec_q0, spec_p0) = final_q0_p0(&spec_response);
        assert!((custom_q0 - spec_q0).abs() < 1e-12);
        assert!((custom_p0 - spec_p0).abs() < 1e-12);

        // Both trajectories should have matching data
        assert_eq!(
            custom_response.trajectory.n_points(),
            spec_response.trajectory.n_points()
        );
        assert_eq!(
            custom_response.trajectory.dim(),
            spec_response.trajectory.dim()
        );
    }

    #[test]
    fn scenario_backed_custom_dynamics_runs_through_canonical_entrypoint() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let spacecraft = translational_spacecraft();
        let request = PropagationRequest::from_custom_scenario_with_raw_state(
            ScenarioSpec::new(
                DynamicsSpec::Custom {
                    equations: vec!["y[2]".into(), "y[3]".into(), "-y[0]".into(), "-y[1]".into()],
                    constants: HashMap::new(),
                },
                "J2000",
                Some(0.0),
                None,
                Vec::new(),
                Vec::new(),
            )
            .expect("custom scenario should build"),
            spacecraft,
            vec![1.0, 0.0, 0.0, 1.0],
            propagation_options(vec![0.0, 0.1]),
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("custom scenario request should build");

        let response = PropagationService::propagate(request, ctx)
            .expect("custom scenario propagation should succeed");
        let states = response.trajectory.states_flat();
        let tail = &states[states.len() - 4..];

        assert!((tail[0] - 0.9950041652780258).abs() < 1e-6);
        assert!((tail[1] - 0.09983341664682815).abs() < 1e-6);
        assert!((tail[2] + 0.09983341664682815).abs() < 1e-6);
        assert!((tail[3] - 0.9950041652780258).abs() < 1e-6);
        assert_eq!(response.trajectory.dim(), 4);
        assert_eq!(response.trajectory.n_points(), 2);
    }

    #[test]
    fn scenario_backed_two_body_matches_legacy_provider_bundle_path() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let scenario = srp_two_body_scenario();
        let spacecraft = translational_spacecraft();
        let state = translational_state(0.0);
        let legacy_options = propagation_options(vec![0.0, 600.0, 1200.0]);
        let scenario_options = propagation_options(vec![0.0, 600.0, 1200.0]);

        let legacy_request = PropagationRequest::from_model_spec_with_spacecraft_state_unvalidated(
            scenario
                .to_model_spec()
                .expect("two-body model should build"),
            spacecraft.clone(),
            state.clone(),
            PropagationParams {
                y0: Vec::new(),
                t_eval: legacy_options.t_eval.clone(),
                integrator: legacy_options.integrator,
                perturbations: scenario.to_perturbation_configs(&spacecraft),
                event: legacy_options.event,
                diagnostics: legacy_options.diagnostics,
                maneuver_plan: ManeuverPlan::default(),
                event_context: EventContext::default(),
            },
        )
        .expect("legacy request should build")
        .with_legacy_environment(
            ResolvedEnvironment::from_legacy_bundle(&legacy_spice_provider_bundle(
                "399",
                0.0,
                (0.0, 1200.0),
                &spice,
            ))
            .expect("legacy environment should build"),
        );
        let legacy_response = PropagationService::run(
            PropagationService::prepare(legacy_request).expect("legacy request should prepare"),
        )
        .expect("legacy propagation should succeed");

        let scenario_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state,
            scenario_options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("scenario-backed request should build");
        let scenario_response = PropagationService::propagate(scenario_request, ctx)
            .expect("scenario-backed propagation should succeed");

        assert_state_close(
            final_state(&legacy_response),
            final_state(&scenario_response),
            1.0e-9,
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
            vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
        )
        .expect("cr3bp state should build");
        let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            ScenarioSpec::new(
                DynamicsSpec::Cr3bp {
                    system: Some("earth_moon".into()),
                    mu: None,
                },
                "EM_ROT",
                None,
                None,
                Vec::new(),
                Vec::new(),
            )
            .expect("cr3bp scenario should build"),
            spacecraft,
            state,
            propagation_options(vec![0.0, 0.25, 0.5]),
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("scenario-backed cr3bp request should build");

        let response =
            PropagationService::propagate(request, ctx).expect("cr3bp propagation should succeed");

        assert_eq!(response.trajectory.n_points(), 3);
        assert_eq!(response.trajectory.dim(), 6);
        assert!(matches!(
            response.trajectory.frame().origin,
            crate::trajectory::FrameOrigin::SystemBarycenter { .. }
        ));
    }

    #[test]
    fn scenario_backed_nbody_matches_legacy_ephemeris_bundle_path() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let spacecraft = translational_spacecraft();
        let state = translational_state(0.0);
        let legacy_options = propagation_options(vec![0.0, 300.0, 600.0]);
        let scenario_options = propagation_options(vec![0.0, 300.0, 600.0]);
        let data = build_nbody_ephemeris_from_registry(
            &["earth", "moon", "sun"],
            "earth",
            0.0,
            0.0,
            600.0,
            256,
            8192,
            1.0,
            &ctx,
        )
        .expect("legacy n-body ephemeris should build");

        let legacy_request =
            PropagationRequest::from_nbody_inputs_with_spacecraft_state_unvalidated(
                NBodyInputs {
                    central_mu: data.central_mu,
                    mus: data.third_body_mus.clone(),
                    positions: Arc::<[f64]>::from(data.third_body_positions_flat.clone()),
                    sample_times: Arc::<[f64]>::from(data.sample_times_rel.clone()),
                },
                spacecraft.clone(),
                state.clone(),
                PropagationParams {
                    y0: Vec::new(),
                    t_eval: legacy_options.t_eval.clone(),
                    integrator: legacy_options.integrator,
                    perturbations: Vec::new(),
                    event: legacy_options.event,
                    diagnostics: legacy_options.diagnostics,
                    maneuver_plan: ManeuverPlan::default(),
                    event_context: EventContext::default(),
                },
            )
            .expect("legacy n-body request should build")
            .with_legacy_environment(
                ResolvedEnvironment::from_legacy_bundle(&legacy_nbody_provider_bundle(&data))
                    .expect("legacy environment should build"),
            );
        let legacy_response = PropagationService::run(
            PropagationService::prepare(legacy_request)
                .expect("legacy n-body request should prepare"),
        )
        .expect("legacy n-body propagation should succeed");

        let scenario_request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
            symbolic_nbody_scenario(),
            spacecraft,
            state,
            scenario_options,
            ManeuverPlan::default(),
            EventContext::default(),
        )
        .expect("scenario-backed n-body request should build");
        let scenario_response = PropagationService::propagate(scenario_request, ctx)
            .expect("scenario-backed n-body propagation should succeed");

        assert_state_close(
            final_state(&legacy_response),
            final_state(&scenario_response),
            1.0e-9,
        );
    }
}
