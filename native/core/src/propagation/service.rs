use super::{diagnostics::collect_requested_accel_diagnostics, request::PropagationRequest};
use crate::{
    dynamics::{
        DynamicsRequest, DynamicsService, PropagationDynamics,
        cache::CacheStats,
        context::StateFrame,
        perturbations::{AccelDiagnostics, egm_service::egm_cache_snapshot},
        providers::{ProviderCacheStats, ProviderRuntimeSet},
    },
    errors::LeibnizResult,
    integrators::{self, IntegrationResult},
    maneuvers::{
        event_conditions::EventContext, sequence::propagate_with_maneuvers_ctx,
        types::ImpulsiveBurnSpec,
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
    pub fn run(validated: Validated<PropagationRequest>) -> LeibnizResult<PropagationResponse> {
        run_observed(
            "propagation.run",
            || -> LeibnizResult<PropagationResponse> {
                let prepared = Self::prepare(validated)?;

                if prepared.burns.is_empty() {
                    Self::run_continuous(prepared)
                } else {
                    Self::run_with_maneuvers(prepared)
                }
            },
        )
    }

    pub fn prepare(validated: Validated<PropagationRequest>) -> LeibnizResult<PreparedPropagation> {
        PreparedPropagation::from_request(validated)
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
        let provider_cache_stats = prepared.providers.cache_stats();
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
            &prepared.burns,
            [t_start, t_end],
            prepared.integrator,
            steps_per_segment,
            prepared.event,
            prepared.event_options,
            &prepared.event_context,
        )?;

        // Build resolved epoch list matching original burn order
        let resolved_maneuver_epochs: Vec<f64> = prepared
            .burns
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
        let provider_cache_stats = prepared.providers.cache_stats();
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
    providers: ProviderRuntimeSet,
    burns: Vec<ImpulsiveBurnSpec>,
    event_context: EventContext,
    epoch_et: Option<f64>,
    origin: crate::trajectory::FrameOrigin,
}

impl PreparedPropagation {
    fn from_request(validated: Validated<PropagationRequest>) -> LeibnizResult<Self> {
        let request = validated.into_inner();
        let event = request.build_event_fn()?;
        let epoch_et = request.epoch_et;
        let origin = request.frame_origin();
        let super::request::PropagationRequest {
            model,
            spacecraft: _,
            initial_state: _,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event: _,
            event_options,
            diagnostics,
            burns,
            event_context,
            epoch_et: _,
            central_body: _,
        } = request;
        let (model, providers) = match model {
            super::request::PropagationModel::Spec(model_spec) => {
                let validated_dynamics = Validatable::validate(DynamicsRequest::new(
                    model_spec,
                    providers,
                    perturbations,
                ))?;
                let prepared = DynamicsService::prepare(validated_dynamics)?;
                (prepared.model, prepared.providers)
            }
            super::request::PropagationModel::Custom(model) => {
                (model, ProviderRuntimeSet::default())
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
            providers,
            burns,
            event_context,
            epoch_et,
            origin,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::PropagationService;
    use crate::{
        dynamics::HamiltonianModel,
        integrators::{IntegratorConfig, IntegratorMethod},
        polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        propagation::{
            diagnostics::DiagnosticsOptions,
            events::EventOptions,
            request::{HamiltonianInputs, PropagationModel, PropagationParams, PropagationRequest},
        },
        validation::Validatable,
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

    #[test]
    fn runs_custom_hamiltonian_model_through_propagation_service() {
        let request = PropagationRequest {
            model: PropagationModel::Custom(Box::new(harmonic_oscillator_model())),
            spacecraft: None,
            initial_state: None,
            y0: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            t_eval: vec![0.0, 0.1],
            integrator: integrator_config(),
            perturbations: Vec::new(),
            providers: crate::dynamics::providers::ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
            burns: Vec::new(),
            event_context: crate::maneuvers::event_conditions::EventContext::default(),
            epoch_et: None,
            central_body: None,
        };

        let validated = Validatable::validate(request).expect("request should validate");
        let response = PropagationService::run(validated)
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
        let custom_request = PropagationRequest {
            model: PropagationModel::Custom(Box::new(HamiltonianModel::from_polynomial_system(
                system.clone(),
            ))),
            spacecraft: None,
            initial_state: None,
            y0: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            t_eval: vec![0.0, 0.1],
            integrator: integrator_config(),
            perturbations: Vec::new(),
            providers: crate::dynamics::providers::ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
            burns: Vec::new(),
            event_context: crate::maneuvers::event_conditions::EventContext::default(),
            epoch_et: None,
            central_body: None,
        };
        let custom_validated =
            Validatable::validate(custom_request).expect("custom request should validate");
        let custom_response = PropagationService::run(custom_validated)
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
                providers: crate::dynamics::providers::ProviderBundleSpec::default(),
                event: crate::propagation::request::NativeEventConfig::from_parts(
                    None,
                    0,
                    0.0,
                    EventOptions::default(),
                ),
                diagnostics: DiagnosticsOptions::default(),
                burns: Vec::new(),
                event_context: crate::maneuvers::event_conditions::EventContext::default(),
            },
        )
        .expect("descriptor-backed Hamiltonian request should build");
        let spec_validated =
            Validatable::validate(spec_request).expect("spec request should validate");
        let spec_response = PropagationService::run(spec_validated)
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
}
