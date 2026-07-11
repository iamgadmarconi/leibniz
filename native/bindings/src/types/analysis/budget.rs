use native_core::analysis::budget::{
    AnalysisBudget, MAX_ACCESS_REFINEMENT_ITERATIONS, MAX_ANALYSIS_SAMPLES, MAX_ANALYSIS_WORK,
    MAX_COVERAGE_CELLS,
};
use pyo3::{exceptions::PyValueError, prelude::*};

/// Checked resource limits shared by access and coverage entry points.
#[pyclass(name = "AnalysisBudget", from_py_object, frozen)]
#[derive(Debug, Clone, Copy)]
pub struct PyAnalysisBudget {
    pub(crate) inner: AnalysisBudget,
}

#[pymethods]
impl PyAnalysisBudget {
    #[new]
    #[pyo3(signature = (*, max_samples=None, max_cells=None, max_total_work=None, max_refinement_iterations=None))]
    fn new(
        max_samples: Option<usize>,
        max_cells: Option<usize>,
        max_total_work: Option<usize>,
        max_refinement_iterations: Option<usize>,
    ) -> PyResult<Self> {
        let inner = AnalysisBudget::new(
            max_samples.unwrap_or(MAX_ANALYSIS_SAMPLES),
            max_cells.unwrap_or(MAX_COVERAGE_CELLS),
            max_total_work.unwrap_or(MAX_ANALYSIS_WORK),
            max_refinement_iterations.unwrap_or(MAX_ACCESS_REFINEMENT_ITERATIONS),
        )
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { inner })
    }

    #[getter]
    fn max_samples(&self) -> usize {
        self.inner.max_samples()
    }

    #[getter]
    fn max_cells(&self) -> usize {
        self.inner.max_cells()
    }

    #[getter]
    fn max_total_work(&self) -> usize {
        self.inner.max_total_work()
    }

    #[getter]
    fn max_refinement_iterations(&self) -> usize {
        self.inner.max_refinement_iterations()
    }

    fn __repr__(&self) -> String {
        format!(
            "AnalysisBudget(max_samples={}, max_cells={}, max_total_work={}, max_refinement_iterations={})",
            self.inner.max_samples(),
            self.inner.max_cells(),
            self.inner.max_total_work(),
            self.inner.max_refinement_iterations(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn python_budget_defaults_and_rejects_zero_limits() {
        let defaults = PyAnalysisBudget::new(None, None, None, None).unwrap();
        assert_eq!(defaults.inner, AnalysisBudget::default());
        assert!(PyAnalysisBudget::new(Some(0), None, None, None).is_err());
    }
}
