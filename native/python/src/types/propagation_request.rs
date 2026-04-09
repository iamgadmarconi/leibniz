use std::sync::Arc;

use native_core::{
    context::Context,
    dynamics::{ModelSpec, build_nbody_ephemeris_from_registry, providers::ProviderBundleSpec},
    integrators::IntegratorConfig,
    maneuvers::{event_conditions::EventContext, types::ImpulsiveBurnSpec},
    propagation::{
        DiagnosticsOptions, EventOptions, NBodyInputs, NativeEventConfig, PropagationParams,
        PropagationRequest,
    },
    spacecraft::{FrameSpec as CoreFrameSpec, TimeTag},
    units::GravParam,
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    bindings::{
        provider_inputs::{build_nbody_provider_bundle, build_provider_bundle_from_spice},
        py_errors::to_py_err,
    },
    types::{
        context::PyContext,
        integrator::Integrator,
        perturbation::extract_perturbation_configs,
        scenario_spec::{PySpacecraftSpec, PySpacecraftState},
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

    /// Build an N-body model from body names, resolving ephemeris from SPICE.
    ///
    /// Looks up SPICE IDs and gravitational parameters from the body registry,
    /// then pre-samples body positions over the propagation window.
    #[staticmethod]
    #[pyo3(signature = (body_names, central_body, epoch_et, t0, t1, ctx, min_samples = 256, max_samples = 8192, samples_per_day = 1.0))]
    #[expect(clippy::too_many_arguments)]
    fn from_bodies(
        body_names: Vec<String>,
        central_body: &str,
        epoch_et: f64,
        t0: f64,
        t1: f64,
        ctx: &PyContext,
        min_samples: usize,
        max_samples: usize,
        samples_per_day: f64,
    ) -> PyResult<Self> {
        let name_refs: Vec<&str> = body_names.iter().map(|s| s.as_str()).collect();
        let data = build_nbody_ephemeris_from_registry(
            &name_refs,
            central_body,
            epoch_et,
            t0,
            t1,
            min_samples,
            max_samples,
            samples_per_day,
            &ctx.inner,
        )
        .map_err(to_py_err)?;

        Ok(Self {
            central_mu: data.central_mu,
            third_body_mus: data.third_body_mus,
            third_body_positions_flat: data.third_body_positions_flat,
            sample_times: data.sample_times_rel,
            n_third_bodies: data.n_third_bodies,
            all_positions_flat: Some(data.all_positions_flat),
            all_n_bodies: Some(data.all_n_bodies),
            sun_body_index: data.sun_body_index,
            central_body_index: data.central_body_index,
        })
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
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: PySpacecraftState,
    pub(crate) t_eval: Vec<f64>,
    pub(crate) integrator: Integrator,
    pub(crate) perturbations: Vec<Py<PyAny>>,
    pub(crate) diagnostics: DiagnosticsConfig,
    pub(crate) epoch_et: Option<f64>,
    pub(crate) central_body: Option<String>,
    pub(crate) body_names: Option<Vec<String>>,
}

#[pymethods]
impl PyPropagationRequest {
    #[new]
    #[pyo3(signature = (
        model,
        spacecraft,
        state,
        t_eval,
        integrator = None,
        perturbations = None,
        diagnostics = None,
        epoch_et = None,
        central_body = None,
        body_names = None,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        model: &Bound<'_, PyAny>,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        t_eval: Vec<f64>,
        integrator: Option<Integrator>,
        perturbations: Option<Vec<Py<PyAny>>>,
        diagnostics: Option<DiagnosticsConfig>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        body_names: Option<Vec<String>>,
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

        if let (Some(request_epoch), Some(state_epoch)) = (epoch_et, state.epoch) {
            if (request_epoch - state_epoch).abs() > f64::EPSILON {
                return Err(PyValueError::new_err(
                    "epoch_et must match spacecraft state epoch when both are provided",
                ));
            }
        }

        Ok(Self {
            model: variant,
            spacecraft,
            state,
            t_eval,
            integrator,
            perturbations: perturbations.unwrap_or_default(),
            diagnostics: diagnostics.unwrap_or_else(|| DiagnosticsConfig::new(false, 4000)),
            epoch_et,
            central_body,
            body_names,
        })
    }

    #[getter]
    fn y0<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        Ok(numpy::PyArray1::from_slice(py, &self.state.state_vector()))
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
            self.state.state_vector().len(),
            self.t_eval.len()
        )
    }
}

// ---------------------------------------------------------------------------
// Conversion to native-core PropagationRequest
// ---------------------------------------------------------------------------

impl PyPropagationRequest {
    /// Convert this typed Python request into a `native_core::propagation::PropagationRequest`.
    pub(crate) fn to_core_request(
        &self,
        py: Python<'_>,
        ctx: &PyContext,
    ) -> PyResult<PropagationRequest> {
        // Extract perturbation configs from stored Py<PyAny> handles.
        let bound_perturbations: Vec<Bound<'_, PyAny>> = self
            .perturbations
            .iter()
            .map(|obj| obj.bind(py).clone())
            .collect();
        let perturbation_configs = extract_perturbation_configs(py, bound_perturbations)?;

        // Convert burns.
        let burn_specs: Vec<ImpulsiveBurnSpec> = self
            .spacecraft
            .burns
            .iter()
            .map(|b| b.to_core_spec(self.body_names.as_deref()))
            .collect::<PyResult<Vec<_>>>()?;

        let diagnostics = self.diagnostics.to_options();
        let integrator = self.integrator.config.clone();
        let event = NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default());
        let event_context = EventContext::default();
        let request_epoch = self.epoch_et.or(self.state.epoch);
        let spacecraft = self.spacecraft.to_core_spacecraft()?;
        let frame = match &self.model {
            ModelVariant::Cr3bp(_) => CoreFrameSpec::rotating_nondimensional(self.state.frame.clone()),
            ModelVariant::TwoBody(_) | ModelVariant::NBody(_) => {
                CoreFrameSpec::physical(self.state.frame.clone())
            }
        };
        let time = if let Some(epoch) = request_epoch {
            TimeTag::EphemerisTime(epoch)
        } else {
            let t0 = self.t_eval.first().copied().unwrap_or(0.0);
            match &self.model {
                ModelVariant::Cr3bp(_) => TimeTag::Nondimensional(t0),
                ModelVariant::TwoBody(_) | ModelVariant::NBody(_) => TimeTag::RelativeSeconds(t0),
            }
        };
        let initial_state = self.state.to_core_state(time, frame)?;

        let mut request = match &self.model {
            ModelVariant::TwoBody(m) => {
                let model_spec = m.to_model_spec();
                let providers =
                    self.resolve_twobody_providers(&perturbation_configs, &ctx.inner, request_epoch)?;

                PropagationRequest::from_model_spec_with_spacecraft_state_unvalidated(
                    model_spec,
                    spacecraft.clone(),
                    initial_state.clone(),
                    PropagationParams {
                        y0: Vec::new(),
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

                PropagationRequest::from_model_spec_with_spacecraft_state_unvalidated(
                    model_spec,
                    spacecraft.clone(),
                    initial_state.clone(),
                    PropagationParams {
                        y0: Vec::new(),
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

                PropagationRequest::from_nbody_inputs_with_spacecraft_state_unvalidated(
                    NBodyInputs {
                        central_mu: m.central_mu,
                        mus: m.third_body_mus.clone(),
                        positions: positions_arc,
                        sample_times: sample_times_arc,
                    },
                    spacecraft.clone(),
                    initial_state.clone(),
                    PropagationParams {
                        y0: Vec::new(),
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
        request.epoch_et = request_epoch;
        request.central_body = self.central_body.clone();

        Ok(request)
    }

    /// Resolve providers for two-body models, using SPICE when possible.
    ///
    /// The SPICE ID is resolved from the body name via the global body
    /// registry — Python no longer needs to look it up.
    fn resolve_twobody_providers(
        &self,
        perturbation_configs: &[native_core::dynamics::perturbations::PerturbationConfig],
        ctx: &Context<'_>,
        epoch_et: Option<f64>,
    ) -> PyResult<ProviderBundleSpec> {
        if let (Some(cb_name), Some(et)) = (self.central_body.as_deref(), epoch_et) {
            if !perturbation_configs.is_empty() && !self.t_eval.is_empty() {
                let body = ctx.bodies().get(cb_name).ok_or_else(|| {
                    PyValueError::new_err(format!(
                        "Unknown central body '{cb_name}' — not found in body registry"
                    ))
                })?;
                let spice_id = body.naif_id.to_string();
                return build_provider_bundle_from_spice(
                    &spice_id,
                    et,
                    self.t_eval[0],
                    *self.t_eval.last().unwrap(),
                    ctx.spice(),
                );
            }
        }
        Ok(ProviderBundleSpec::default())
    }
}

#[cfg(test)]
mod tests {
    use pyo3::prelude::*;

    use super::*;
    use crate::types::{
        context::PyContext,
        scenario_spec::{PySpacecraftSpec, PySpacecraftState},
    };

    fn test_spacecraft() -> PySpacecraftSpec {
        PySpacecraftSpec::from_parts("sat".into(), 500.0, 10.0, 2.2, 1.2, None, None)
            .expect("spacecraft should build")
    }

    fn test_state(epoch: Option<f64>) -> PySpacecraftState {
        PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            "J2000".into(),
            epoch,
        )
        .expect("state should build")
    }

    // ── TwoBodyModel ────────────────────────────────────────────────────

    #[test]
    fn two_body_model_valid() {
        let m = TwoBodyModel::new(398600.4418).unwrap();
        assert!((m.mu() - 398600.4418).abs() < 1e-6);
    }

    #[test]
    fn two_body_model_zero_mu_fails() {
        assert!(TwoBodyModel::new(0.0).is_err());
    }

    #[test]
    fn two_body_model_negative_mu_fails() {
        assert!(TwoBodyModel::new(-1.0).is_err());
    }

    #[test]
    fn two_body_model_nan_mu_fails() {
        assert!(TwoBodyModel::new(f64::NAN).is_err());
    }

    #[test]
    fn two_body_model_inf_mu_fails() {
        assert!(TwoBodyModel::new(f64::INFINITY).is_err());
    }

    #[test]
    fn two_body_model_to_model_spec() {
        let m = TwoBodyModel::new(398600.4418).unwrap();
        let spec = m.to_model_spec();
        match spec {
            ModelSpec::TwoBody { mu } => assert!((mu.raw() - 398600.4418).abs() < 1e-6),
            _ => panic!("expected TwoBody variant"),
        }
    }

    #[test]
    fn two_body_model_repr() {
        let m = TwoBodyModel::new(42.0).unwrap();
        assert!(m.__repr__().contains("42"));
    }

    // ── Cr3bpModel ──────────────────────────────────────────────────────

    #[test]
    fn cr3bp_model_valid() {
        let m = Cr3bpModel::new(0.01215).unwrap();
        assert!((m.mu() - 0.01215).abs() < 1e-10);
    }

    #[test]
    fn cr3bp_model_zero_fails() {
        assert!(Cr3bpModel::new(0.0).is_err());
    }

    #[test]
    fn cr3bp_model_one_fails() {
        assert!(Cr3bpModel::new(1.0).is_err());
    }

    #[test]
    fn cr3bp_model_negative_fails() {
        assert!(Cr3bpModel::new(-0.5).is_err());
    }

    #[test]
    fn cr3bp_model_to_model_spec() {
        let m = Cr3bpModel::new(0.01215).unwrap();
        let spec = m.to_model_spec();
        match spec {
            ModelSpec::Cr3bp { mu, scaling } => {
                assert!((mu.raw() - 0.01215).abs() < 1e-10);
                assert!(scaling.is_none());
            }
            _ => panic!("expected Cr3bp variant"),
        }
    }

    // ── NBodyModel ──────────────────────────────────────────────────────

    #[test]
    fn nbody_model_valid() {
        let m = NBodyModel::new(
            398600.4418,
            vec![4902.8],
            vec![384400.0, 0.0, 0.0],
            vec![0.0],
            1,
            None,
            None,
            None,
            None,
        )
        .unwrap();
        assert!((m.central_mu() - 398600.4418).abs() < 1e-6);
        assert_eq!(m.n_third_bodies(), 1);
    }

    #[test]
    fn nbody_model_mus_length_mismatch_fails() {
        let result = NBodyModel::new(
            398600.0,
            vec![4902.8, 1.0], // 2 mus
            vec![384400.0, 0.0, 0.0],
            vec![0.0],
            1, // but n_third_bodies = 1
            None,
            None,
            None,
            None,
        );
        assert!(result.is_err());
    }

    // ── DiagnosticsConfig ───────────────────────────────────────────────

    #[test]
    fn diagnostics_config_defaults() {
        let d = DiagnosticsConfig::new(false, 4000);
        assert!(!d.enabled());
        assert_eq!(d.max_points(), 4000);
    }

    #[test]
    fn diagnostics_config_to_options() {
        let d = DiagnosticsConfig::new(true, 2000);
        let opts = d.to_options();
        assert!(opts.return_accel_diagnostics);
        assert_eq!(opts.max_points, 2000);
    }

    // ── PyPropagationRequest construction via Python ─────────────────────

    #[test]
    fn py_propagation_request_two_body_roundtrip() {
        Python::initialize();
        Python::attach(|py| {
            let model = Py::new(py, TwoBodyModel::new(398600.4418).unwrap()).unwrap();
            let spacecraft = test_spacecraft();
            let state = test_state(Some(0.0));
            let t_eval = vec![0.0, 3600.0];

            let req = PyPropagationRequest::new(
                model.bind(py),
                spacecraft.clone(),
                state.clone(),
                t_eval.clone(),
                None,
                None,
                None,
                Some(0.0),
                Some("earth".into()),
                None,
            )
            .unwrap();

            assert_eq!(req.spacecraft.name, spacecraft.name);
            assert_eq!(req.state.state_vector(), state.state_vector());
            assert_eq!(req.t_eval, t_eval);
            assert_eq!(req.epoch_et, Some(0.0));
            assert_eq!(req.central_body.as_deref(), Some("earth"));
            assert!(matches!(req.model, ModelVariant::TwoBody(_)));
        });
    }

    #[test]
    fn py_propagation_request_cr3bp_roundtrip() {
        Python::initialize();
        Python::attach(|py| {
            let model = Py::new(py, Cr3bpModel::new(0.01215).unwrap()).unwrap();
            let req = PyPropagationRequest::new(
                model.bind(py),
                test_spacecraft(),
                PySpacecraftState::from_parts(
                    vec![0.5, 0.0, 0.0, 0.0, 0.5, 0.0],
                    "EM_ROT".into(),
                    None,
                )
                .unwrap(),
                vec![0.0, 1.0],
                None,
                None,
                None,
                None,
                None,
                None,
            )
            .unwrap();
            assert!(matches!(req.model, ModelVariant::Cr3bp(_)));
        });
    }

    #[test]
    fn py_propagation_request_invalid_model_fails() {
        Python::initialize();
        Python::attach(|py| {
            let not_a_model = 42_i64.into_pyobject(py).unwrap();
            let result = PyPropagationRequest::new(
                &not_a_model.into_any(),
                test_spacecraft(),
                test_state(None),
                vec![0.0],
                None,
                None,
                None,
                None,
                None,
                None,
            );
            assert!(result.is_err());
        });
    }

    #[test]
    fn py_propagation_request_stores_epoch_and_body() {
        Python::initialize();
        Python::attach(|py| {
            let model = Py::new(py, TwoBodyModel::new(398600.4418).unwrap()).unwrap();
            let req = PyPropagationRequest::new(
                model.bind(py),
                test_spacecraft(),
                test_state(Some(0.0)),
                vec![0.0, 1800.0, 3600.0],
                None,
                None,
                None,
                Some(0.0),
                Some("earth".into()),
                None,
            )
            .unwrap();

            assert_eq!(req.epoch_et, Some(0.0));
            assert_eq!(req.central_body.as_deref(), Some("earth"));
            assert_eq!(req.state.state_vector().len(), 6);
            assert_eq!(req.t_eval.len(), 3);
        });
    }

    #[test]
    fn py_spacecraft_state_invalid_shape_fails() {
        let result = PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585],
            "J2000".into(),
            Some(0.0),
        );
        assert!(result.is_err());
    }

    #[test]
    fn py_propagation_request_uses_typed_spacecraft_and_state() {
        Python::initialize();
        Python::attach(|py| {
            let model = Py::new(py, TwoBodyModel::new(398600.4418).unwrap()).unwrap();
            let spacecraft = test_spacecraft();
            let state = test_state(Some(0.0));

            let req = PyPropagationRequest::new(
                model.bind(py),
                spacecraft,
                state,
                vec![0.0, 3600.0],
                None,
                None,
                None,
                Some(0.0),
                Some("earth".into()),
                None,
            )
            .unwrap();

            let ctx = PyContext::for_test();
            let core_request = req.to_core_request(py, &ctx).unwrap();

            assert!(core_request.spacecraft.is_some());
            assert!(core_request.initial_state.is_some());
            assert_eq!(core_request.y0, vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]);
        });
    }
}
