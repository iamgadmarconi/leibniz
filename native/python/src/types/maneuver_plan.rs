use native_core::maneuvers::types::ManeuverPlan as CoreManeuverPlan;
use pyo3::prelude::*;

use crate::types::burn::ImpulsiveBurn;

#[pyclass(name = "PyManeuverPlan", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverPlan {
    pub(crate) plan: CoreManeuverPlan,
}

#[pymethods]
impl PyManeuverPlan {
    #[new]
    #[pyo3(signature = (burns = None))]
    fn new(burns: Option<Vec<ImpulsiveBurn>>) -> PyResult<Self> {
        let burns = burns.unwrap_or_default();
        let burns = burns
            .iter()
            .map(ImpulsiveBurn::to_core_spec)
            .collect::<PyResult<Vec<_>>>()?;
        Ok(Self {
            plan: CoreManeuverPlan::from_burns(burns),
        })
    }

    #[getter]
    fn burn_count(&self) -> usize {
        self.plan.len()
    }

    #[getter]
    fn total_delta_v(&self) -> f64 {
        self.plan.total_delta_v()
    }

    fn __bool__(&self) -> bool {
        !self.is_empty()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyManeuverPlan(n_burns={}, total_delta_v={:.6})",
            self.burn_count(),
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
    use native_core::maneuvers::types::ImpulsiveBurnSpec;

    use super::*;

    #[test]
    fn new_builds_core_plan_immediately() {
        let burn = ImpulsiveBurn::new([3.0, 4.0, 0.0], "inertial", Some(10.0), None, None)
            .expect("burn should build");

        let plan = PyManeuverPlan::new(Some(vec![burn])).expect("plan should build");

        assert_eq!(plan.burn_count(), 1);
        assert_eq!(plan.total_delta_v(), 5.0);
        assert!(!plan.is_empty());
        assert_eq!(plan.core_plan().len(), 1);
        assert_eq!(plan.core_plan().total_delta_v(), 5.0);
    }

    #[test]
    fn from_core_exposes_single_canonical_plan() {
        let core_plan =
            CoreManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(20.0, [0.0, 0.2, 0.0])]);

        let plan = PyManeuverPlan::from_core(&core_plan);

        assert_eq!(plan.burn_count(), 1);
        assert_eq!(plan.total_delta_v(), 0.2);
        assert_eq!(plan.core_plan(), &core_plan);
        assert_eq!(
            plan.__repr__(),
            "PyManeuverPlan(n_burns=1, total_delta_v=0.200000)"
        );
    }
}
