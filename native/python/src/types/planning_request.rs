use native_core::{
    context::Context,
    errors::LeibnizResult,
    maneuvers::types::ManeuverPlan,
    objectives::{
        PlanningRequest,
        types::{ManeuverObjective, ObjectiveConstraints, SolverStrategy},
    },
    scenario::ScenarioSpec,
    spacecraft::{Spacecraft, SpacecraftState},
    validation::Validated,
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::types::{
    maneuver_plan::PyManeuverPlan,
    scenario_spec::{PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
};

#[pyclass]
#[derive(Debug)]
pub struct PyPlanningRequest {
    pub(crate) scenario: PyScenarioSpec,
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: PySpacecraftState,
    pub(crate) prior_plan: Option<PyManeuverPlan>,
}

#[derive(Debug)]
pub(crate) struct PlanningTransport {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub(crate) spacecraft: Spacecraft,
    pub(crate) initial_state: SpacecraftState,
    pub(crate) prior_plan: ManeuverPlan,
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

    pub(crate) fn to_transport(&self, py: Python<'_>) -> PyResult<PlanningTransport> {
        Ok(PlanningTransport {
            scenario: self.scenario.to_core_scenario(py)?,
            spacecraft: self.spacecraft.to_core_spacecraft()?,
            initial_state: self.state.to_core_state()?,
            prior_plan: self
                .prior_plan
                .as_ref()
                .map(|plan| plan.core_plan().clone())
                .unwrap_or_default(),
        })
    }
}

impl PlanningTransport {
    pub(crate) fn into_core_request(
        self,
        objective: ManeuverObjective,
        constraints: ObjectiveConstraints,
        strategy: SolverStrategy,
        ctx: Context<'_>,
    ) -> LeibnizResult<PlanningRequest> {
        PlanningRequest::from_scenario_spec_with_spacecraft_state(
            objective,
            constraints,
            strategy,
            self.scenario,
            self.spacecraft,
            self.initial_state,
            self.prior_plan,
            ctx,
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan};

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

    fn test_scenario(epoch_et: Option<f64>) -> PyScenarioSpec {
        PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(398600.4418),
            Some(vec!["earth".into()]),
            None,
            epoch_et,
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect("scenario should build")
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

    #[test]
    fn py_planning_request_builds_transport_without_context_preparation() {
        Python::initialize();
        Python::attach(|py| {
            let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
                ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]),
            )])
            .expect("prior plan should validate")
            .into_inner();
            let request = PyPlanningRequest::from_parts(
                test_scenario(Some(0.0)),
                test_spacecraft(),
                test_state(Some(0.0)),
                Some(PyManeuverPlan::from_core(&prior_plan)),
            )
            .expect("planning request should build");

            let transport = request
                .to_transport(py)
                .expect("typed planning transport should build");

            assert_eq!(transport.scenario.frame, "J2000");
            assert_eq!(
                transport.initial_state.to_state_vector(),
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
            );
            assert_eq!(transport.prior_plan.commands().len(), 1);
        });
    }
}
