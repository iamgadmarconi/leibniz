use native_core::dynamics::maneuvers::types::{
    ManeuverPlan as CoreManeuverPlan, ManeuverPlanWorkBudget,
};
use pyo3::{
    prelude::*,
    types::{PyList, PyListMethods},
};

use crate::{support::py_errors::to_py_err, types::mission::maneuver_command::PyManeuverCommand};

#[pyclass(name = "PyManeuverPlan", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverPlan {
    pub(crate) plan: CoreManeuverPlan,
}

#[pymethods]
impl PyManeuverPlan {
    #[new]
    #[pyo3(signature = (commands = None))]
    fn new(commands: Option<&Bound<'_, PyList>>) -> PyResult<Self> {
        let command_count = commands.map_or(0, PyListMethods::len);
        ManeuverPlanWorkBudget
            .validate_command_count(command_count)
            .map_err(to_py_err)?;
        let commands = commands
            .map(|items| {
                items
                    .iter()
                    .map(|item| {
                        item.extract::<PyRef<'_, PyManeuverCommand>>()
                            .map(|command| command.inner.clone())
                            .map_err(PyErr::from)
                    })
                    .collect::<PyResult<Vec<_>>>()
            })
            .transpose()?
            .unwrap_or_default();
        Ok(Self {
            plan: CoreManeuverPlan::new(commands)
                .map(|validated| validated.into_inner())
                .map_err(to_py_err)?,
        })
    }

    #[getter]
    fn command_count(&self) -> usize {
        self.plan.len()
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
        format!("PyManeuverPlan(n_commands={})", self.command_count())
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
    use native_core::dynamics::maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand};

    use super::*;
    use crate::types::dynamics::burn::{PyBurnTrigger, PyImpulsiveBurn};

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

        Python::initialize();
        Python::attach(|py| {
            let command = Py::new(py, command).expect("command should enter Python");
            let commands = PyList::new(py, [command]).expect("command list should build");
            let plan = PyManeuverPlan::new(Some(&commands)).expect("plan should build");

            assert_eq!(plan.command_count(), 1);
            assert!(!plan.is_empty());
            assert_eq!(plan.core_plan().len(), 1);
        });
    }

    #[test]
    fn from_core_exposes_single_canonical_plan() {
        let core_plan = CoreManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::new(20.0, [0.0, 0.2, 0.0]),
        )])
        .expect("plan should validate")
        .into_inner();

        let plan = PyManeuverPlan::from_core(&core_plan);

        assert_eq!(plan.command_count(), 1);
        assert_eq!(plan.core_plan(), &core_plan);
        assert_eq!(plan.__repr__(), "PyManeuverPlan(n_commands=1)");
    }
}
