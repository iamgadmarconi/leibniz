use native_core::dynamics::propagation::PropagationRequest;
use pyo3::prelude::*;

use crate::{
    support::py_errors::to_py_err,
    types::{
        dynamics::propagation_options::PyPropagationOptions,
        mission::{
            maneuver_plan::PyManeuverPlan,
            scenario_spec::PyScenarioSpec,
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
    },
};

#[pyclass(name = "PyPropagationRequest", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyPropagationRequest {
    pub(crate) scenario: PyScenarioSpec,
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: PySpacecraftState,
    pub(crate) options: PyPropagationOptions,
    pub(crate) maneuver_plan: Option<PyManeuverPlan>,
}

#[pymethods]
impl PyPropagationRequest {
    #[new]
    #[pyo3(signature = (scenario, spacecraft, state, options, maneuver_plan = None))]
    pub(crate) fn new(
        scenario: PyScenarioSpec,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        options: PyPropagationOptions,
        maneuver_plan: Option<PyManeuverPlan>,
    ) -> PyResult<Self> {
        Ok(Self {
            scenario,
            spacecraft,
            state,
            options,
            maneuver_plan,
        })
    }

    #[getter]
    fn scenario(&self) -> PyScenarioSpec {
        self.scenario.clone()
    }

    #[getter]
    fn spacecraft(&self) -> PySpacecraftSpec {
        self.spacecraft.clone()
    }

    #[getter]
    fn state(&self) -> PySpacecraftState {
        self.state.clone()
    }

    #[getter]
    fn options(&self) -> PyPropagationOptions {
        self.options.clone()
    }

    #[getter]
    fn maneuver_plan(&self) -> Option<PyManeuverPlan> {
        self.maneuver_plan.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyPropagationRequest(spacecraft={}, maneuver_plan={})",
            self.spacecraft.name,
            self.maneuver_plan.is_some()
        )
    }
}

impl PyPropagationRequest {
    pub(crate) fn to_core_request(&self) -> PyResult<PropagationRequest> {
        let scenario = self.scenario.to_core_scenario()?;
        let spacecraft = self.spacecraft.to_core_spacecraft()?;
        let initial_state = self.state.to_core_state()?;
        let options = self.options.to_core_options()?;
        let maneuver_plan = self
            .maneuver_plan
            .as_ref()
            .map(|plan| plan.core_plan().clone())
            .unwrap_or_default();

        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            initial_state,
            options,
            maneuver_plan,
        )
        .map_err(to_py_err)
    }
}
