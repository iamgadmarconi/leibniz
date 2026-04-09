use native_core::{
    maneuvers::event_conditions::EventContext,
    propagation::PropagationRequest,
    scenario::DynamicsSpec as CoreDynamicsSpec,
    spacecraft::{FrameSpec as CoreFrameSpec, TimeTag},
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    bindings::py_errors::to_py_err,
    types::{
        maneuver_plan::PyManeuverPlan,
        propagation_options::PyPropagationOptions,
        scenario_spec::{PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
    },
};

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
        self.scenario.epoch_et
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
            self.scenario.dynamics.kind_name(),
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

        if scenario.dynamics.is_custom() {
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
            .epoch_et
            .or(self.state.as_ref().and_then(|state| state.epoch))
    }

    pub(crate) fn to_core_request(&self, py: Python<'_>) -> PyResult<PropagationRequest> {
        let request_epoch = self.request_epoch();
        let options = self.options.to_core_options()?;
        let scenario = self.scenario.to_core_scenario(py)?;

        let maneuver_plan = self
            .maneuver_plan
            .as_ref()
            .map(|plan| plan.core_plan().clone())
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
            | CoreDynamicsSpec::Hamiltonian { .. }
            | CoreDynamicsSpec::NBody => {
                let state = self.state.as_ref().ok_or_else(|| {
                    PyValueError::new_err("typed requests require spacecraft state")
                })?;
                let frame = match &scenario.dynamics {
                    CoreDynamicsSpec::Cr3bp { .. } => {
                        CoreFrameSpec::rotating_nondimensional(self.scenario.frame.clone())
                    }
                    CoreDynamicsSpec::TwoBody { .. }
                    | CoreDynamicsSpec::Hamiltonian { .. }
                    | CoreDynamicsSpec::NBody => {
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
                        CoreDynamicsSpec::TwoBody { .. }
                        | CoreDynamicsSpec::Hamiltonian { .. }
                        | CoreDynamicsSpec::NBody => TimeTag::RelativeSeconds(t0),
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
        scenario_spec::{PyDynamicsSpec, PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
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
            PyDynamicsSpec::two_body(398600.4418),
            Some(vec!["earth".into()]),
            None,
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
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
            assert_eq!(req.scenario.dynamics.kind_name(), "two_body");
        });
    }

    #[test]
    fn py_propagation_request_cr3bp_roundtrip() {
        Python::initialize();
        Python::attach(|_py| {
            let scenario = PyScenarioSpec::from_parts(
                PyDynamicsSpec::cr3bp(Some("earth_moon".into()), None),
                None,
                None,
                None,
                None,
                "EM_ROT".into(),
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
            assert_eq!(req.scenario.dynamics.kind_name(), "cr3bp");
        });
    }

    #[test]
    fn py_propagation_request_frame_mismatch_fails() {
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(398600.4418),
            Some(vec!["earth".into()]),
            None,
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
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
    fn py_propagation_request_rejects_nbody_epoch_alias_mismatch_with_state() {
        Python::initialize();
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::nbody(),
            Some(vec!["earth".into(), "moon".into()]),
            Some(10.0),
            None,
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect("scenario should build");

        let result = PyPropagationRequest::from_parts(
            scenario,
            test_spacecraft(),
            Some(test_state(Some(0.0))),
            test_options(),
            None,
        );

        match result {
            Ok(_) => panic!("state epoch must match canonical scenario epoch"),
            Err(err) => assert!(
                err.to_string()
                    .contains("scenario epoch_et must match spacecraft state epoch"),
                "unexpected error: {err}"
            ),
        }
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
            let scenario = core_request
                .scenario
                .as_ref()
                .expect("scenario-backed request should store the scenario");
            assert_eq!(scenario.epoch_et, Some(0.0));
            assert_eq!(
                scenario.central_body.as_ref().map(|body| body.as_str()),
                Some("earth")
            );
        });
    }

    #[test]
    fn py_nbody_propagation_request_converts_without_binding_side_ephemeris_sampling() {
        Python::initialize();
        Python::attach(|py| {
            let scenario = PyScenarioSpec::from_parts(
                PyDynamicsSpec::nbody(),
                Some(vec!["earth".into(), "moon".into(), "sun".into()]),
                Some(0.0),
                Some(0.0),
                Some("earth".into()),
                "J2000".into(),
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
                PyDynamicsSpec::custom(
                    vec!["y[2]".into(), "y[3]".into(), "-y[0]".into(), "-y[1]".into()],
                    HashMap::new(),
                ),
                None,
                None,
                Some(0.0),
                None,
                "J2000".into(),
                None,
            )
            .expect("custom scenario should build");
            let spacecraft = PySpacecraftSpec::from_parts(
                "osc".into(),
                500.0,
                10.0,
                2.2,
                1.2,
                Some(vec![1.0, 0.0, 0.0, 1.0]),
                None,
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
            PyDynamicsSpec::custom(vec!["y[0]".into()], HashMap::new()),
            None,
            None,
            Some(0.0),
            None,
            "J2000".into(),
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
