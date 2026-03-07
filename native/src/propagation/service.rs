use std::sync::Arc;

use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::factory::{self, PerturbationProviders};
use crate::dynamics::perturbations::rotation::RotationProvider;
use crate::dynamics::perturbations::{AccelDiagnostics, compose_dynamics};
use crate::dynamics::{DynamicsModel, ModelFactory};
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegrationResult};

use super::request::{PropagationRequest, ProviderBundleSpec};

pub struct PropagationResponse {
    pub result: IntegrationResult,
    pub accel_diagnostics: Option<AccelDiagnostics>,
}

pub struct PropagationService;

impl PropagationService {
    pub fn run(request: PropagationRequest) -> LeibnizResult<PropagationResponse> {
        request.validate()?;

        let model = ModelFactory::build(&request.model)?;
        let final_model = Self::compose_model(
            model,
            &request.providers,
            &request.perturbations,
            request.cr3bp_scaling(),
        )?;

        let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| final_model.rhs(t, y, out);
        let result = integrators::dispatch(
            request.integrator,
            &mut rhs_cb,
            &request.y0,
            &request.t_eval,
            None,
            0,
            true,
            1e-12,
            1e-12,
        )?;

        let accel_diagnostics = if request.diagnostics.return_accel_diagnostics {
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
                request.diagnostics.max_points.max(1),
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
        base: Box<dyn DynamicsModel>,
        providers: &ProviderBundleSpec,
        perturbations: &[factory::PerturbationConfig],
        cr3bp_scaling: Option<crate::dynamics::Cr3bpScaling>,
    ) -> LeibnizResult<Box<dyn DynamicsModel>> {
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
                .sun
                .as_ref()
                .map(|spec| EphemerisProvider::new(spec.positions.clone(), spec.times.clone()))
                .transpose()?
                .map(Arc::new),
            central_body: providers
                .central_body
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
