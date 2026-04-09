use native_core::maneuvers::types::ManeuverPlan as CoreManeuverPlan;
use pyo3::prelude::*;

use crate::types::burn::ImpulsiveBurn;

#[pyclass(name = "PyManeuverPlan", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverPlan {
    pub(crate) burns: Vec<ImpulsiveBurn>,
    pub(crate) core_plan: Option<CoreManeuverPlan>,
}

#[pymethods]
impl PyManeuverPlan {
    #[new]
    #[pyo3(signature = (burns = None))]
    fn new(burns: Option<Vec<ImpulsiveBurn>>) -> Self {
        Self {
            burns: burns.unwrap_or_default(),
            core_plan: None,
        }
    }

    #[getter]
    fn burn_count(&self) -> usize {
        self.core_plan
            .as_ref()
            .map_or(self.burns.len(), CoreManeuverPlan::len)
    }

    #[getter]
    fn total_delta_v(&self) -> f64 {
        self.core_plan.as_ref().map_or_else(
            || {
                self.burns
                    .iter()
                    .map(|burn| {
                        let [x, y, z] = burn.dv;
                        (x * x + y * y + z * z).sqrt()
                    })
                    .sum()
            },
            |plan| plan.total_delta_v(),
        )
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
        Self {
            burns: Vec::new(),
            core_plan: Some(plan.clone()),
        }
    }

    pub(crate) fn to_core_plan(&self, body_names: Option<&[String]>) -> PyResult<CoreManeuverPlan> {
        if let Some(plan) = &self.core_plan {
            return Ok(plan.clone());
        }

        let burns = self
            .burns
            .iter()
            .map(|burn| burn.to_core_spec(body_names))
            .collect::<PyResult<Vec<_>>>()?;
        Ok(CoreManeuverPlan::from_burns(burns))
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.core_plan
            .as_ref()
            .is_none_or(CoreManeuverPlan::is_empty)
            && self.burns.is_empty()
    }
}
