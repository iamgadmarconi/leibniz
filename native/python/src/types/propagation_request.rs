use std::sync::Arc;

use native_core::{
    dynamics::{ModelSpec, providers::ProviderBundleSpec},
    integrators::IntegratorConfig,
    maneuvers::{
        event_conditions::EventContext,
        types::{BurnFrame as CoreBurnFrame, BurnTrigger, ImpulsiveBurnSpec},
    },
    propagation::{
        DiagnosticsOptions, EventOptions, NBodyInputs, NativeEventConfig, PropagationParams,
        PropagationRequest,
    },
    spice::global_native_spice,
    units::GravParam,
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    bindings::{
        provider_inputs::{build_nbody_provider_bundle, build_provider_bundle_from_spice},
        py_errors::to_py_err,
    },
    types::{
        burn::ImpulsiveBurn, integrator::Integrator, perturbation::extract_perturbation_configs,
    },
};

// ---------------------------------------------------------------------------
// Model spec types
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TwoBodyModel {
    pub(crate) mu: f64,
}

#[pymethods]
impl TwoBodyModel {
    #[new]
    fn new(mu: f64) -> PyResult<Self> {
        if mu <= 0.0 || !mu.is_finite() {
            return Err(PyValueError::new_err("mu must be a finite positive number"));
        }
        Ok(Self { mu })
    }

    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }

    fn __repr__(&self) -> String {
        format!("TwoBodyModel(mu={})", self.mu)
    }
}

impl TwoBodyModel {
    pub(crate) fn to_model_spec(&self) -> ModelSpec {
        ModelSpec::TwoBody {
            mu: GravParam::new(self.mu),
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpModel {
    pub(crate) mu: f64,
}

#[pymethods]
impl Cr3bpModel {
    #[new]
    fn new(mu: f64) -> PyResult<Self> {
        if mu <= 0.0 || mu >= 1.0 {
            return Err(PyValueError::new_err(
                "mu must be in the open interval (0, 1)",
            ));
        }
        Ok(Self { mu })
    }

    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }

    fn __repr__(&self) -> String {
        format!("Cr3bpModel(mu={})", self.mu)
    }
}

impl Cr3bpModel {
    pub(crate) fn to_model_spec(&self) -> ModelSpec {
        ModelSpec::Cr3bp {
            mu: GravParam::new(self.mu),
            scaling: None,
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct NBodyModel {
    pub(crate) central_mu: f64,
    pub(crate) third_body_mus: Vec<f64>,
    pub(crate) third_body_positions_flat: Vec<f64>,
    pub(crate) sample_times: Vec<f64>,
    pub(crate) n_third_bodies: usize,
    pub(crate) all_positions_flat: Option<Vec<f64>>,
    pub(crate) all_n_bodies: Option<usize>,
    pub(crate) sun_body_index: Option<usize>,
    pub(crate) central_body_index: Option<usize>,
}

#[pymethods]
impl NBodyModel {
    #[new]
    #[pyo3(signature = (
        central_mu,
        third_body_mus,
        third_body_positions_flat,
        sample_times,
        n_third_bodies,
        all_positions_flat = None,
        all_n_bodies = None,
        sun_body_index = None,
        central_body_index = None,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        central_mu: f64,
        third_body_mus: Vec<f64>,
        third_body_positions_flat: Vec<f64>,
        sample_times: Vec<f64>,
        n_third_bodies: usize,
        all_positions_flat: Option<Vec<f64>>,
        all_n_bodies: Option<usize>,
        sun_body_index: Option<usize>,
        central_body_index: Option<usize>,
    ) -> PyResult<Self> {
        if third_body_mus.len() != n_third_bodies {
            return Err(PyValueError::new_err(format!(
                "third_body_mus length ({}) != n_third_bodies ({})",
                third_body_mus.len(),
                n_third_bodies
            )));
        }
        Ok(Self {
            central_mu,
            third_body_mus,
            third_body_positions_flat,
            sample_times,
            n_third_bodies,
            all_positions_flat,
            all_n_bodies,
            sun_body_index,
            central_body_index,
        })
    }

    #[getter]
    fn central_mu(&self) -> f64 {
        self.central_mu
    }

    #[getter]
    fn n_third_bodies(&self) -> usize {
        self.n_third_bodies
    }

    fn __repr__(&self) -> String {
        format!(
            "NBodyModel(central_mu={}, n_third_bodies={})",
            self.central_mu, self.n_third_bodies
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct DiagnosticsConfig {
    pub(crate) enabled: bool,
    pub(crate) max_points: usize,
}

#[pymethods]
impl DiagnosticsConfig {
    #[new]
    #[pyo3(signature = (enabled = false, max_points = 4000))]
    fn new(enabled: bool, max_points: usize) -> Self {
        Self {
            enabled,
            max_points,
        }
    }

    #[getter]
    fn enabled(&self) -> bool {
        self.enabled
    }

    #[getter]
    fn max_points(&self) -> usize {
        self.max_points
    }

    fn __repr__(&self) -> String {
        format!(
            "DiagnosticsConfig(enabled={}, max_points={})",
            self.enabled, self.max_points
        )
    }
}

impl DiagnosticsConfig {
    pub(crate) fn to_options(&self) -> DiagnosticsOptions {
        DiagnosticsOptions {
            return_accel_diagnostics: self.enabled,
            max_points: self.max_points,
        }
    }
}

// ---------------------------------------------------------------------------
// Internal model variant enum (not exposed to Python)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub(crate) enum ModelVariant {
    TwoBody(TwoBodyModel),
    Cr3bp(Cr3bpModel),
    NBody(NBodyModel),
}

// ---------------------------------------------------------------------------
// PyPropagationRequest
// ---------------------------------------------------------------------------

#[pyclass]
pub struct PyPropagationRequest {
    pub(crate) model: ModelVariant,
    pub(crate) y0: Vec<f64>,
    pub(crate) t_eval: Vec<f64>,
    pub(crate) integrator: Integrator,
    pub(crate) perturbations: Vec<Py<PyAny>>,
    pub(crate) burns: Vec<ImpulsiveBurn>,
    pub(crate) diagnostics: DiagnosticsConfig,
    pub(crate) epoch_et: Option<f64>,
    pub(crate) central_body: Option<String>,
    pub(crate) central_body_spice_id: Option<String>,
}

#[pymethods]
impl PyPropagationRequest {
    #[new]
    #[pyo3(signature = (
        model,
        y0,
        t_eval,
        integrator = None,
        perturbations = None,
        burns = None,
        diagnostics = None,
        epoch_et = None,
        central_body = None,
        central_body_spice_id = None,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        model: &Bound<'_, PyAny>,
        y0: Vec<f64>,
        t_eval: Vec<f64>,
        integrator: Option<Integrator>,
        perturbations: Option<Vec<Py<PyAny>>>,
        burns: Option<Vec<ImpulsiveBurn>>,
        diagnostics: Option<DiagnosticsConfig>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        central_body_spice_id: Option<String>,
    ) -> PyResult<Self> {
        let variant = if let Ok(m) = model.extract::<TwoBodyModel>() {
            ModelVariant::TwoBody(m)
        } else if let Ok(m) = model.extract::<Cr3bpModel>() {
            ModelVariant::Cr3bp(m)
        } else if let Ok(m) = model.extract::<NBodyModel>() {
            ModelVariant::NBody(m)
        } else {
            return Err(PyValueError::new_err(
                "model must be one of: TwoBodyModel, Cr3bpModel, NBodyModel",
            ));
        };

        let integrator = integrator.unwrap_or_else(|| {
            // Match the defaults from the Integrator pyclass constructor.
            Integrator {
                config: IntegratorConfig::from_method_str(
                    "dop853", 4, 1e-9, 1e-9, 1e300, 1e-12, 1_000_000,
                )
                .expect("default integrator config should always be valid"),
            }
        });

        Ok(Self {
            model: variant,
            y0,
            t_eval,
            integrator,
            perturbations: perturbations.unwrap_or_default(),
            burns: burns.unwrap_or_default(),
            diagnostics: diagnostics.unwrap_or_else(|| DiagnosticsConfig::new(false, 4000)),
            epoch_et,
            central_body,
            central_body_spice_id,
        })
    }

    #[getter]
    fn y0<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        Ok(numpy::PyArray1::from_slice(py, &self.y0))
    }

    #[getter]
    fn t_eval<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        Ok(numpy::PyArray1::from_slice(py, &self.t_eval))
    }

    #[getter]
    fn epoch_et(&self) -> Option<f64> {
        self.epoch_et
    }

    #[getter]
    fn central_body(&self) -> Option<&str> {
        self.central_body.as_deref()
    }

    fn __repr__(&self) -> String {
        let model_name = match &self.model {
            ModelVariant::TwoBody(_) => "TwoBodyModel",
            ModelVariant::Cr3bp(_) => "Cr3bpModel",
            ModelVariant::NBody(_) => "NBodyModel",
        };
        format!(
            "PyPropagationRequest(model={}, y0_len={}, t_eval_len={})",
            model_name,
            self.y0.len(),
            self.t_eval.len()
        )
    }
}

// ---------------------------------------------------------------------------
// Conversion to native-core PropagationRequest
// ---------------------------------------------------------------------------

impl PyPropagationRequest {
    /// Convert this typed Python request into a `native_core::propagation::PropagationRequest`.
    pub(crate) fn to_core_request(&self, py: Python<'_>) -> PyResult<PropagationRequest> {
        // Extract perturbation configs from stored Py<PyAny> handles.
        let bound_perturbations: Vec<Bound<'_, PyAny>> = self
            .perturbations
            .iter()
            .map(|obj| obj.bind(py).clone())
            .collect();
        let perturbation_configs = extract_perturbation_configs(py, bound_perturbations)?;

        // Convert burns.
        let mut burn_specs: Vec<ImpulsiveBurnSpec> =
            self.burns.iter().map(|b| b.spec.clone()).collect();

        if matches!(self.model, ModelVariant::NBody(_)) {
            self.resolve_nbody_burn_frames(&mut burn_specs);
        }

        let diagnostics = self.diagnostics.to_options();
        let integrator = self.integrator.config.clone();
        let event = NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default());
        let event_context = EventContext::default();

        let mut request = match &self.model {
            ModelVariant::TwoBody(m) => {
                let model_spec = m.to_model_spec();
                let providers = self.resolve_twobody_providers(&perturbation_configs)?;

                PropagationRequest::from_model_spec_unvalidated(
                    model_spec,
                    PropagationParams {
                        y0: self.y0.clone(),
                        t_eval: self.t_eval.clone(),
                        integrator,
                        perturbations: perturbation_configs,
                        providers,
                        event,
                        diagnostics,
                        burns: burn_specs,
                        event_context,
                    },
                )
                .map_err(to_py_err)?
            }
            ModelVariant::Cr3bp(m) => {
                let model_spec = m.to_model_spec();

                PropagationRequest::from_model_spec_unvalidated(
                    model_spec,
                    PropagationParams {
                        y0: self.y0.clone(),
                        t_eval: self.t_eval.clone(),
                        integrator,
                        perturbations: perturbation_configs,
                        providers: ProviderBundleSpec::default(),
                        event,
                        diagnostics,
                        burns: burn_specs,
                        event_context,
                    },
                )
                .map_err(to_py_err)?
            }
            ModelVariant::NBody(m) => {
                let n_samples = m.sample_times.len();
                let positions_arc = Arc::<[f64]>::from(m.third_body_positions_flat.as_slice());
                let sample_times_arc = Arc::<[f64]>::from(m.sample_times.as_slice());

                // Provider bundle uses all-body positions when available,
                // otherwise falls back to the third-body-only positions.
                let provider_positions_arc = match &m.all_positions_flat {
                    Some(all) => Arc::<[f64]>::from(all.as_slice()),
                    None => positions_arc.clone(),
                };
                let provider_n_bodies = m.all_n_bodies.unwrap_or(m.n_third_bodies);

                let providers = build_nbody_provider_bundle(
                    provider_positions_arc,
                    sample_times_arc.clone(),
                    n_samples,
                    provider_n_bodies,
                    m.sun_body_index,
                    m.central_body_index,
                    None,
                    None,
                )?;

                PropagationRequest::from_nbody_inputs_unvalidated(
                    NBodyInputs {
                        central_mu: m.central_mu,
                        mus: m.third_body_mus.clone(),
                        positions: positions_arc,
                        sample_times: sample_times_arc,
                    },
                    PropagationParams {
                        y0: self.y0.clone(),
                        t_eval: self.t_eval.clone(),
                        integrator,
                        perturbations: perturbation_configs,
                        providers,
                        event,
                        diagnostics,
                        burns: burn_specs,
                        event_context,
                    },
                )
                .map_err(to_py_err)?
            }
        };

        // Thread epoch and central body into the request.
        request.epoch_et = self.epoch_et;
        request.central_body = self.central_body.clone();

        Ok(request)
    }

    /// Resolve providers for two-body models, using SPICE when possible.
    fn resolve_twobody_providers(
        &self,
        perturbation_configs: &[native_core::dynamics::perturbations::PerturbationConfig],
    ) -> PyResult<ProviderBundleSpec> {
        if let (Some(cb_id), Some(et)) = (self.central_body_spice_id.as_deref(), self.epoch_et) {
            if !perturbation_configs.is_empty() && !self.t_eval.is_empty() {
                return build_provider_bundle_from_spice(
                    cb_id,
                    et,
                    self.t_eval[0],
                    *self.t_eval.last().unwrap(),
                );
            }
        }
        Ok(ProviderBundleSpec::default())
    }

    // Resolve burn frame data for N-body propagation:
    // 1. Rotate inertial-frame delta-v from J2000 to ECLIPJ2000.
    // 2. Resolve VNB/LVLH frame_origin from SPICE body state for epoch-triggered burns.
    fn resolve_nbody_burn_frames(&self, burn_specs: &mut [ImpulsiveBurnSpec]) {
        let spice = match global_native_spice() {
            Ok(s) => s,
            Err(_) => return, // SPICE not initialized; leave burns unchanged
        };

        for burn in burn_specs.iter_mut() {
            match burn.frame {
                CoreBurnFrame::Inertial => {
                    // N-body integrates in ECLIPJ2000; burn dv is in J2000.
                    let state = [
                        0.0,
                        0.0,
                        0.0,
                        burn.delta_v[0],
                        burn.delta_v[1],
                        burn.delta_v[2],
                    ];
                    // J2000 → ECLIPJ2000 is epoch-independent (both inertial); et=0.0 is valid.
                    if let Ok(rotated) = spice.rotate_state(&state, "J2000", "ECLIPJ2000", 0.0) {
                        burn.delta_v = [rotated[3], rotated[4], rotated[5]];
                    }
                }
                CoreBurnFrame::Vnb | CoreBurnFrame::Lvlh => {
                    // Epoch-triggered burns with frame_body: resolve body state
                    // via SPICE so the integrator can compute the VNB/LVLH basis.
                    // Event-triggered burns keep frame_body for deferred resolution.
                    let Some(body) = burn.frame_body.as_deref() else {
                        continue;
                    };
                    let BurnTrigger::Epoch(burn_epoch) = burn.trigger else {
                        continue;
                    };
                    let Some(epoch_et) = self.epoch_et else {
                        continue;
                    };
                    if let Ok((state, _lt)) = spice.spkezr(
                        body,
                        epoch_et + burn_epoch,
                        "ECLIPJ2000",
                        "NONE",
                        "10", // Sun
                    ) {
                        burn.frame_origin = state;
                    }
                }
            }
        }
    }
}
