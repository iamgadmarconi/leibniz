use std::sync::Arc;

use crate::dynamics::PropagationDynamics;
use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::factory::{self, PerturbationProviders};
use crate::dynamics::perturbations::rotation::RotationProvider;
use crate::dynamics::perturbations::{AccelDiagnostics, compose_dynamics};
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegrationResult};

use super::request::{PropagationRequest, ProviderBundleSpec, VectorProviderRole};

pub struct PropagationResponse {
    pub result: IntegrationResult,
    pub accel_diagnostics: Option<AccelDiagnostics>,
}

pub struct PropagationService;

impl PropagationService {
    pub fn run(request: PropagationRequest) -> LeibnizResult<PropagationResponse> {
        request.validate()?;

        let cr3bp_scaling = request.cr3bp_scaling();
        let mut event = request.event_fn();
        let super::request::PropagationRequest {
            model,
            y0,
            t_eval,
            integrator,
            perturbations,
            providers,
            event: _,
            event_options,
            diagnostics,
        } = request;

        let model = model.build()?;
        let final_model = Self::compose_model(model, &providers, &perturbations, cr3bp_scaling)?;

        let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| final_model.rhs(t, y, out);
        let result = integrators::dispatch(
            integrator,
            &mut rhs_cb,
            &y0,
            &t_eval,
            event.as_mut(),
            event_options.direction,
            event_options.terminal,
            event_options.xtol,
            event_options.gtol,
        )?;

        let accel_diagnostics = if diagnostics.return_accel_diagnostics {
            let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
            let sample_states = result
                .internal_states_flat
                .as_ref()
                .unwrap_or(&result.states_flat);
            Some(crate::dynamics::perturbations::collect_accel_diagnostics(
                final_model.as_ref(),
                sample_times,
                sample_states,
                result.dim,
                diagnostics.max_points.max(1),
            ))
        } else {
            None
        };

        Ok(PropagationResponse {
            result,
            accel_diagnostics,
        })
    }

    fn compose_model(
        base: Box<dyn PropagationDynamics>,
        providers: &ProviderBundleSpec,
        perturbations: &[factory::PerturbationConfig],
        cr3bp_scaling: Option<crate::dynamics::Cr3bpScaling>,
    ) -> LeibnizResult<Box<dyn PropagationDynamics>> {
        if perturbations.is_empty() {
            return Ok(base);
        }

        let providers = Self::build_providers(providers)?;
        let perturbations = perturbations
            .iter()
            .cloned()
            .map(|config| factory::build(config, &providers))
            .collect::<LeibnizResult<Vec<_>>>()?;
        compose_dynamics(base, perturbations, cr3bp_scaling)
    }

    fn build_providers(providers: &ProviderBundleSpec) -> LeibnizResult<PerturbationProviders> {
        Ok(PerturbationProviders {
            sun: providers
                .vector(VectorProviderRole::Sun)
                .as_ref()
                .map(|spec| EphemerisProvider::new(spec.positions.clone(), spec.times.clone()))
                .transpose()?
                .map(Arc::new),
            central_body: providers
                .vector(VectorProviderRole::CentralBody)
                .as_ref()
                .map(|spec| EphemerisProvider::new(spec.positions.clone(), spec.times.clone()))
                .transpose()?
                .map(Arc::new),
            rotation: providers
                .rotation
                .as_ref()
                .map(|spec| {
                    RotationProvider::new_sampled(spec.matrices.clone(), spec.times.clone())
                })
                .transpose()?
                .map(Arc::new),
        })
    }
}
