use native_core::{
    dynamics::{ModelSpec, build_nbody_ephemeris_from_registry},
    maneuvers::event_conditions::EventContext,
    propagation::PropagationRequest,
    scenario::DynamicsSpec as CoreDynamicsSpec,
    spacecraft::{FrameSpec as CoreFrameSpec, TimeTag},
    units::GravParam,
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    bindings::py_errors::to_py_err,
    types::{
        context::PyContext,
        maneuver_plan::PyManeuverPlan,
        propagation_options::PyPropagationOptions,
        scenario_spec::{PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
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

// ---------------------------------------------------------------------------
// PyPropagationRequest
// ---------------------------------------------------------------------------

#[pyclass]
pub struct PyPropagationRequest {
    pub(crate) scenario: PyScenarioSpec,
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: Option<PySpacecraftState>,
    pub(crate) options: PyPropagationOptions,
    pub(crate) maneuver_plan: Option<PyManeuverPlan>,
}

#[pymethods]
impl PyPropagationRequest {
    #[new]
    fn new(
        py: Python<'_>,
        scenario: PyRef<'_, PyScenarioSpec>,
        spacecraft: PySpacecraftSpec,
        state: Option<PySpacecraftState>,
        options: PyPropagationOptions,
        maneuver_plan: Option<PyManeuverPlan>,
    ) -> PyResult<Self> {
        Self::from_parts(
            scenario.clone_ref(py),
            spacecraft,
            state,
            options,
            maneuver_plan,
        )
    }

    #[getter]
    fn y0<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        Ok(numpy::PyArray1::from_slice(
            py,
            &self.request_state_vector()?,
        ))
    }

    #[getter]
    fn t_eval<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        Ok(numpy::PyArray1::from_slice(py, &self.options.t_eval))
    }

    #[getter]
    fn epoch_et(&self) -> Option<f64> {
        self.scenario.nbody_epoch.or(self.scenario.epoch_et)
    }

    #[getter]
    fn central_body(&self) -> Option<&str> {
        self.scenario.central_body.as_deref()
    }

    #[getter]
    fn maneuver_plan(&self) -> Option<PyManeuverPlan> {
        self.maneuver_plan.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyPropagationRequest(dynamics={}, y0_len={}, t_eval_len={}, has_maneuver_plan={})",
            self.scenario.dynamics_type,
            self.request_state_vector()
                .map(|state| state.len())
                .unwrap_or(0),
            self.options.t_eval.len(),
            self.maneuver_plan.is_some()
        )
    }
}

// ---------------------------------------------------------------------------
// Conversion to native-core PropagationRequest
// ---------------------------------------------------------------------------

impl PyPropagationRequest {
    pub(crate) fn from_parts(
        scenario: PyScenarioSpec,
        spacecraft: PySpacecraftSpec,
        state: Option<PySpacecraftState>,
        options: PyPropagationOptions,
        maneuver_plan: Option<PyManeuverPlan>,
    ) -> PyResult<Self> {
        if let (Some(request_epoch), Some(state_epoch)) = (
            scenario.epoch_et,
            state.as_ref().and_then(|state| state.epoch),
        ) && (request_epoch - state_epoch).abs() > f64::EPSILON
        {
            return Err(PyValueError::new_err(
                "scenario epoch_et must match spacecraft state epoch when both are provided",
            ));
        }

        if let Some(state) = state.as_ref()
            && !scenario.frame.eq_ignore_ascii_case(&state.frame)
        {
            return Err(PyValueError::new_err(
                "scenario frame must match spacecraft state frame on the typed request path",
            ));
        }

        if scenario.dynamics_type == "custom" {
            if spacecraft.y0.as_ref().is_none_or(|state| state.is_empty()) {
                return Err(PyValueError::new_err(
                    "custom typed requests require spacecraft.y0",
                ));
            }
        } else if state.is_none() {
            return Err(PyValueError::new_err(
                "typed requests require spacecraft state",
            ));
        }

        Ok(Self {
            scenario,
            spacecraft,
            state,
            options,
            maneuver_plan,
        })
    }

    fn request_state_vector(&self) -> PyResult<Vec<f64>> {
        if let Some(state) = self.state.as_ref() {
            Ok(state.state_vector())
        } else {
            Ok(self.spacecraft.legacy_y0()?.to_vec())
        }
    }

    fn request_epoch(&self) -> Option<f64> {
        self.scenario
            .nbody_epoch
            .or(self.scenario.epoch_et)
            .or(self.state.as_ref().and_then(|state| state.epoch))
    }

    pub(crate) fn to_core_request(&self, py: Python<'_>) -> PyResult<PropagationRequest> {
        let request_epoch = self.request_epoch();
        let options = self.options.to_core_options()?;
        let scenario = self.scenario.to_core_scenario(py)?;

        let maneuver_plan = self
            .maneuver_plan
            .as_ref()
            .map(|plan| plan.to_core_plan(Some(self.scenario.body_names.as_slice())))
            .transpose()?
            .unwrap_or_default();

        let spacecraft = self.spacecraft.to_core_spacecraft()?;
        match &scenario.dynamics {
            CoreDynamicsSpec::Custom { .. } => {
                PropagationRequest::from_custom_scenario_with_raw_state(
                    scenario,
                    spacecraft,
                    self.request_state_vector()?,
                    options,
                    maneuver_plan,
                    EventContext::default(),
                )
                .map_err(to_py_err)
            }
            CoreDynamicsSpec::Cr3bp { .. }
            | CoreDynamicsSpec::TwoBody { .. }
            | CoreDynamicsSpec::NBody => {
                let state = self.state.as_ref().ok_or_else(|| {
                    PyValueError::new_err("typed requests require spacecraft state")
                })?;
                let frame = match &scenario.dynamics {
                    CoreDynamicsSpec::Cr3bp { .. } => {
                        CoreFrameSpec::rotating_nondimensional(self.scenario.frame.clone())
                    }
                    CoreDynamicsSpec::TwoBody { .. } | CoreDynamicsSpec::NBody => {
                        CoreFrameSpec::physical(self.scenario.frame.clone())
                    }
                    CoreDynamicsSpec::Custom { .. } => unreachable!(),
                };
                let time = if let Some(epoch) = request_epoch {
                    TimeTag::EphemerisTime(epoch)
                } else {
                    let t0 = options.t_eval.first().copied().unwrap_or(0.0);
                    match &scenario.dynamics {
                        CoreDynamicsSpec::Cr3bp { .. } => TimeTag::Nondimensional(t0),
                        CoreDynamicsSpec::TwoBody { .. } | CoreDynamicsSpec::NBody => {
                            TimeTag::RelativeSeconds(t0)
                        }
                        CoreDynamicsSpec::Custom { .. } => unreachable!(),
                    }
                };
                let initial_state = state.to_core_state(time, frame)?;

                PropagationRequest::from_scenario_spec_with_spacecraft_state(
                    scenario,
                    spacecraft,
                    initial_state,
                    options,
                    maneuver_plan,
                    EventContext::default(),
                )
                .map_err(to_py_err)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use pyo3::prelude::*;

    use super::*;
    use crate::types::{
        propagation_options::{DiagnosticsConfig, PyPropagationOptions},
        scenario_spec::{PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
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

    fn test_scenario() -> PyScenarioSpec {
        PyScenarioSpec::from_parts(
            "two_body",
            Some(398600.4418),
            None,
            None,
            None,
            None,
            Some(vec!["earth".into()]),
            None,
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            None,
            None,
        )
        .expect("scenario should build")
    }

    fn test_options() -> PyPropagationOptions {
        PyPropagationOptions::new(
            vec![0.0, 3600.0],
            None,
            None,
            None,
            0,
            0.0,
            0,
            true,
            1e-12,
            1e-12,
        )
        .expect("options should build")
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
        Python::attach(|_py| {
            let spacecraft = test_spacecraft();
            let state = test_state(Some(0.0));
            let options = test_options();

            let req = PyPropagationRequest::from_parts(
                test_scenario(),
                spacecraft.clone(),
                Some(state.clone()),
                options.clone(),
                None,
            )
            .unwrap();

            assert_eq!(req.spacecraft.name, spacecraft.name);
            assert_eq!(
                req.state
                    .as_ref()
                    .expect("state should be stored")
                    .state_vector(),
                state.state_vector()
            );
            assert_eq!(req.options.t_eval, options.t_eval);
            assert_eq!(req.scenario.epoch_et, Some(0.0));
            assert_eq!(req.scenario.central_body.as_deref(), Some("earth"));
            assert_eq!(req.scenario.dynamics_type, "two_body");
        });
    }

    #[test]
    fn py_propagation_request_cr3bp_roundtrip() {
        Python::initialize();
        Python::attach(|_py| {
            let scenario = PyScenarioSpec::from_parts(
                "cr3bp",
                None,
                Some("earth_moon".into()),
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                "EM_ROT".into(),
                None,
                None,
            )
            .unwrap();
            let req = PyPropagationRequest::from_parts(
                scenario,
                test_spacecraft(),
                Some(
                    PySpacecraftState::from_parts(
                        vec![0.5, 0.0, 0.0, 0.0, 0.5, 0.0],
                        "EM_ROT".into(),
                        None,
                    )
                    .unwrap(),
                ),
                PyPropagationOptions::new(
                    vec![0.0, 1.0],
                    None,
                    None,
                    None,
                    0,
                    0.0,
                    0,
                    true,
                    1e-12,
                    1e-12,
                )
                .unwrap(),
                None,
            )
            .unwrap();
            assert_eq!(req.scenario.dynamics_type, "cr3bp");
        });
    }

    #[test]
    fn py_propagation_request_frame_mismatch_fails() {
        let scenario = PyScenarioSpec::from_parts(
            "two_body",
            Some(398600.4418),
            None,
            None,
            None,
            None,
            Some(vec!["earth".into()]),
            None,
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            None,
            None,
        )
        .unwrap();
        let state = PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            "ITRF93".into(),
            Some(0.0),
        )
        .unwrap();

        let result = PyPropagationRequest::from_parts(
            scenario,
            test_spacecraft(),
            Some(state),
            test_options(),
            None,
        );
        assert!(result.is_err());
    }

    #[test]
    fn py_propagation_request_stores_epoch_and_body() {
        Python::initialize();
        Python::attach(|_py| {
            let req = PyPropagationRequest::from_parts(
                test_scenario(),
                test_spacecraft(),
                Some(test_state(Some(0.0))),
                PyPropagationOptions::new(
                    vec![0.0, 1800.0, 3600.0],
                    None,
                    None,
                    None,
                    0,
                    0.0,
                    0,
                    true,
                    1e-12,
                    1e-12,
                )
                .unwrap(),
                None,
            )
            .unwrap();

            assert_eq!(req.scenario.epoch_et, Some(0.0));
            assert_eq!(req.scenario.central_body.as_deref(), Some("earth"));
            assert_eq!(
                req.state
                    .as_ref()
                    .expect("state should be stored")
                    .state_vector()
                    .len(),
                6
            );
            assert_eq!(req.options.t_eval.len(), 3);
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
            let spacecraft = test_spacecraft();
            let state = test_state(Some(0.0));

            let req = PyPropagationRequest::from_parts(
                test_scenario(),
                spacecraft,
                Some(state),
                test_options(),
                None,
            )
            .unwrap();

            let core_request = req.to_core_request(py).unwrap();

            assert!(core_request.spacecraft.is_some());
            assert!(core_request.initial_state.is_some());
            assert_eq!(core_request.y0, vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]);
        });
    }

    #[test]
    fn py_propagation_request_uses_scenario_and_options() {
        let spacecraft = test_spacecraft();
        let state = test_state(Some(0.0));
        let scenario = test_scenario();
        let options = test_options();

        Python::initialize();
        Python::attach(|py| {
            let req =
                PyPropagationRequest::from_parts(scenario, spacecraft, Some(state), options, None)
                    .unwrap();
            let core_request = req.to_core_request(py).unwrap();

            assert!(core_request.spacecraft.is_some());
            assert!(core_request.initial_state.is_some());
            assert_eq!(core_request.central_body.as_deref(), Some("earth"));
            assert_eq!(core_request.epoch_et, Some(0.0));
        });
    }

    #[test]
    fn py_nbody_propagation_request_converts_without_binding_side_ephemeris_sampling() {
        Python::initialize();
        Python::attach(|py| {
            let scenario = PyScenarioSpec::from_parts(
                "nbody",
                None,
                None,
                None,
                None,
                None,
                Some(vec!["earth".into(), "moon".into(), "sun".into()]),
                Some(0.0),
                Some(0.0),
                Some("earth".into()),
                "J2000".into(),
                None,
                None,
            )
            .expect("nbody scenario should build");
            let req = PyPropagationRequest::from_parts(
                scenario,
                test_spacecraft(),
                Some(test_state(Some(0.0))),
                test_options(),
                None,
            )
            .expect("typed nbody request should build");
            let core_request = req.to_core_request(py).expect(
                "nbody typed request should convert without SPICE sampling in the binding layer",
            );

            assert!(core_request.spacecraft.is_some());
            assert!(core_request.initial_state.is_some());
            assert!(core_request.scenario.is_some());
            assert!(core_request.options.is_some());
        });
    }

    #[test]
    fn py_custom_propagation_request_uses_raw_state_vector() {
        Python::initialize();
        Python::attach(|py| {
            let scenario = PyScenarioSpec::from_parts(
                "custom",
                None,
                None,
                None,
                Some(vec![
                    "y[2]".into(),
                    "y[3]".into(),
                    "-y[0]".into(),
                    "-y[1]".into(),
                ]),
                Some(HashMap::new()),
                None,
                None,
                Some(0.0),
                None,
                "J2000".into(),
                None,
                None,
            )
            .expect("custom scenario should build");
            let spacecraft = PySpacecraftSpec::from_parts(
                "osc".into(),
                500.0,
                10.0,
                2.2,
                1.2,
                None,
                Some(vec![1.0, 0.0, 0.0, 1.0]),
            )
            .expect("spacecraft should build");
            let req = PyPropagationRequest::from_parts(
                scenario,
                spacecraft,
                None,
                PyPropagationOptions::new(
                    vec![0.0, 0.1],
                    None,
                    None,
                    None,
                    0,
                    0.0,
                    0,
                    true,
                    1e-12,
                    1e-12,
                )
                .expect("options should build"),
                None,
            )
            .expect("custom typed request should build");

            let core_request = req
                .to_core_request(py)
                .expect("custom typed request should convert");

            assert!(req.state.is_none());
            assert_eq!(core_request.y0, vec![1.0, 0.0, 0.0, 1.0]);
            assert!(core_request.spacecraft.is_some());
            assert!(core_request.initial_state.is_none());
            assert!(core_request.scenario.is_some());
            assert!(core_request.options.is_some());
        });
    }

    #[test]
    fn py_custom_propagation_request_requires_spacecraft_y0() {
        let scenario = PyScenarioSpec::from_parts(
            "custom",
            None,
            None,
            None,
            Some(vec!["y[0]".into()]),
            Some(HashMap::new()),
            None,
            None,
            Some(0.0),
            None,
            "J2000".into(),
            None,
            None,
        )
        .expect("custom scenario should build");

        let result = PyPropagationRequest::from_parts(
            scenario,
            test_spacecraft(),
            None,
            test_options(),
            None,
        );

        assert!(result.is_err());
    }
}
