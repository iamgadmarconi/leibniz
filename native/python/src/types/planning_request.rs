use native_core::{
    objectives::{
        PlanningRequest,
        types::{ManeuverObjective, ObjectiveConstraints, SolverStrategy},
    },
    scenario::DynamicsSpec as CoreDynamicsSpec,
    spacecraft::{FrameSpec as CoreFrameSpec, TimeTag},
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
    pub(crate) prior_burns: Option<PyManeuverPlan>,
}

#[pymethods]
impl PyPlanningRequest {
    #[new]
    fn new(
        py: Python<'_>,
        scenario: PyRef<'_, PyScenarioSpec>,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        prior_burns: Option<PyManeuverPlan>,
    ) -> PyResult<Self> {
        Self::from_parts(scenario.clone_ref(py), spacecraft, state, prior_burns)
    }

    #[getter]
    fn prior_burns(&self) -> Option<PyManeuverPlan> {
        self.prior_burns.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyPlanningRequest(dynamics={}, frame={}, has_prior_burns={})",
            self.scenario.dynamics.kind_name(),
            self.scenario.frame,
            self.prior_burns.is_some()
        )
    }
}

impl PyPlanningRequest {
    pub(crate) fn from_parts(
        scenario: PyScenarioSpec,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        prior_burns: Option<PyManeuverPlan>,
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
            prior_burns,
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
        let frame = match &scenario.dynamics {
            CoreDynamicsSpec::Cr3bp { .. } => {
                CoreFrameSpec::rotating_nondimensional(self.scenario.frame.clone())
            }
            CoreDynamicsSpec::TwoBody { .. }
            | CoreDynamicsSpec::Hamiltonian { .. }
            | CoreDynamicsSpec::NBody
            | CoreDynamicsSpec::Custom { .. } => {
                CoreFrameSpec::physical(self.scenario.frame.clone())
            }
        };
        let epoch = self
            .state
            .epoch
            .or(self.scenario.epoch_et)
            .or(self.scenario.nbody_epoch);
        let time = if let Some(epoch) = epoch {
            TimeTag::EphemerisTime(epoch)
        } else {
            match &scenario.dynamics {
                CoreDynamicsSpec::Cr3bp { .. } => TimeTag::Nondimensional(0.0),
                CoreDynamicsSpec::TwoBody { .. }
                | CoreDynamicsSpec::Hamiltonian { .. }
                | CoreDynamicsSpec::NBody
                | CoreDynamicsSpec::Custom { .. } => TimeTag::RelativeSeconds(0.0),
            }
        };
        let initial_state = self.state.to_core_state(time, frame)?;
        let prior_burns = self
            .prior_burns
            .as_ref()
            .map(|plan| plan.core_plan().impulsive_burns().cloned().collect())
            .unwrap_or_default();

        PlanningRequest::from_scenario_spec_with_spacecraft_state(
            objective,
            constraints,
            strategy,
            scenario,
            spacecraft,
            initial_state,
            prior_burns,
            ctx.inner,
        )
        .map_err(to_py_err)
    }
}
