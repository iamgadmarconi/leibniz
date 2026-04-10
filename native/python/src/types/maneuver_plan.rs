use native_core::maneuvers::types::ManeuverPlan as CoreManeuverPlan;
use pyo3::prelude::*;

use crate::{bindings::py_errors::to_py_err, types::maneuver_command::PyManeuverCommand};

#[pyclass(name = "PyManeuverPlan", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverPlan {
    pub(crate) plan: CoreManeuverPlan,
}

#[pymethods]
impl PyManeuverPlan {
    #[new]
    #[pyo3(signature = (commands = None))]
    fn new(commands: Option<Vec<PyManeuverCommand>>) -> PyResult<Self> {
        let commands = commands
            .unwrap_or_default()
            .into_iter()
            .map(|command| command.inner)
            .collect();
        Ok(Self {
            plan: CoreManeuverPlan::new(commands)
                .map(|validated| validated.into_inner())
                .map_err(to_py_err)?,
        })
    }

    #[getter]
    fn burn_count(&self) -> usize {
        self.plan.len()
    }

    #[getter]
    fn command_count(&self) -> usize {
        self.plan.len()
    }

    #[getter]
    fn total_delta_v(&self) -> f64 {
        self.plan.total_delta_v()
    }

    #[getter]
    fn commands(&self) -> Vec<PyManeuverCommand> {
        self.plan
            .commands()
            .iter()
            .map(PyManeuverCommand::from_core)
            .collect()
    }

    fn __bool__(&self) -> bool {
        !self.is_empty()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyManeuverPlan(n_commands={}, total_delta_v={:.6})",
            self.command_count(),
            self.total_delta_v()
        )
    }
}

impl PyManeuverPlan {
    pub(crate) fn from_core(plan: &CoreManeuverPlan) -> Self {
        Self { plan: plan.clone() }
    }

    pub(crate) fn core_plan(&self) -> &CoreManeuverPlan {
        &self.plan
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.plan.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use native_core::maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand};

    use super::*;
    use crate::types::burn::{PyBurnTrigger, PyImpulsiveBurn};

    #[test]
    fn new_builds_core_plan_immediately() {
        let burn = PyImpulsiveBurn::new(
            [3.0, 4.0, 0.0],
            "inertial",
            PyBurnTrigger::epoch(10.0).expect("epoch trigger should build"),
            None,
            None,
        )
        .expect("burn should build");
        let command = PyManeuverCommand::impulsive(burn).expect("command should build");

        let plan = PyManeuverPlan::new(Some(vec![command])).expect("plan should build");

        assert_eq!(plan.burn_count(), 1);
        assert_eq!(plan.command_count(), 1);
        assert_eq!(plan.total_delta_v(), 5.0);
        assert!(!plan.is_empty());
        assert_eq!(plan.core_plan().len(), 1);
        assert_eq!(plan.core_plan().total_delta_v(), 5.0);
    }

    #[test]
    fn from_core_exposes_single_canonical_plan() {
        let core_plan = CoreManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(20.0, [0.0, 0.2, 0.0]),
        )])
        .expect("plan should validate")
        .into_inner();

        let plan = PyManeuverPlan::from_core(&core_plan);

        assert_eq!(plan.burn_count(), 1);
        assert_eq!(plan.command_count(), 1);
        assert_eq!(plan.total_delta_v(), 0.2);
        assert_eq!(plan.core_plan(), &core_plan);
        assert_eq!(
            plan.__repr__(),
            "PyManeuverPlan(n_commands=1, total_delta_v=0.200000)"
        );
    }
}
