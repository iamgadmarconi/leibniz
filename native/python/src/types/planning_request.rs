use native_core::objectives::{
    PlanningRequest,
    types::{ManeuverObjective, ObjectiveConstraints, SolverStrategy},
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    bindings::py_errors::to_py_err,
    types::{
        context::PyContext,
        maneuver_plan::PyManeuverPlan,
        scenario_spec::{PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
    },
};

#[pyclass]
#[derive(Debug)]
pub struct PyPlanningRequest {
    pub(crate) scenario: PyScenarioSpec,
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: PySpacecraftState,
    pub(crate) prior_plan: Option<PyManeuverPlan>,
}

#[pymethods]
impl PyPlanningRequest {
    #[new]
    fn new(
        py: Python<'_>,
        scenario: PyRef<'_, PyScenarioSpec>,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        prior_plan: Option<PyManeuverPlan>,
    ) -> PyResult<Self> {
        Self::from_parts(scenario.clone_ref(py), spacecraft, state, prior_plan)
    }

    #[getter]
    fn prior_plan(&self) -> Option<PyManeuverPlan> {
        self.prior_plan.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyPlanningRequest(dynamics={}, frame={}, has_prior_plan={})",
            self.scenario.dynamics.kind_name(),
            self.scenario.frame,
            self.prior_plan.is_some()
        )
    }
}

impl PyPlanningRequest {
    pub(crate) fn from_parts(
        scenario: PyScenarioSpec,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        prior_plan: Option<PyManeuverPlan>,
    ) -> PyResult<Self> {
        if let (Some(scenario_epoch), Some(state_epoch)) = (scenario.epoch_et, state.epoch)
            && (scenario_epoch - state_epoch).abs() > f64::EPSILON
        {
            return Err(PyValueError::new_err(
                "scenario epoch_et must match spacecraft state epoch when both are provided",
            ));
        }

        if !scenario.frame.eq_ignore_ascii_case(&state.frame) {
            return Err(PyValueError::new_err(
                "scenario frame must match spacecraft state frame on the typed planning path",
            ));
        }

        Ok(Self {
            scenario,
            spacecraft,
            state,
            prior_plan,
        })
    }

    pub(crate) fn to_core_request(
        &self,
        py: Python<'_>,
        ctx: &PyContext,
        objective: ManeuverObjective,
        constraints: ObjectiveConstraints,
        strategy: SolverStrategy,
    ) -> PyResult<PlanningRequest> {
        let scenario = self.scenario.to_core_scenario(py)?;
        let spacecraft = self.spacecraft.to_core_spacecraft()?;
        let initial_state = self.state.to_core_state()?;
        let prior_plan = self
            .prior_plan
            .as_ref()
            .map(|plan| plan.core_plan().clone())
            .unwrap_or_default();

        PlanningRequest::from_scenario_spec_with_spacecraft_state(
            objective,
            constraints,
            strategy,
            scenario,
            spacecraft,
            initial_state,
            prior_plan,
            ctx.inner,
        )
        .map_err(to_py_err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::scenario_spec::{PyDynamicsSpec, PySpacecraftSpec, PySpacecraftState};

    fn test_spacecraft() -> PySpacecraftSpec {
        PySpacecraftSpec::from_parts("sat".into(), 500.0, 10.0, 2.2, 1.2, None)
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

    #[test]
    fn py_planning_request_rejects_nbody_epoch_alias_mismatch_with_state() {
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

        let err =
            PyPlanningRequest::from_parts(scenario, test_spacecraft(), test_state(Some(0.0)), None)
                .expect_err("state epoch must match canonical scenario epoch");

        assert!(
            err.to_string()
                .contains("scenario epoch_et must match spacecraft state epoch"),
            "unexpected error: {err}"
        );
    }
}
