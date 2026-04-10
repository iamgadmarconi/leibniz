use native_core::maneuvers::types::ManeuverCommand;
use pyo3::prelude::*;

use crate::types::burn::PyImpulsiveBurn;

#[pyclass(name = "PyManeuverCommand", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverCommand {
    pub(crate) inner: ManeuverCommand,
}

#[pymethods]
impl PyManeuverCommand {
    #[staticmethod]
    #[pyo3(signature = (burn))]
    pub(crate) fn impulsive(burn: PyImpulsiveBurn) -> PyResult<Self> {
        Ok(Self {
            inner: ManeuverCommand::Impulsive(burn.to_core_spec()?),
        })
    }

    #[getter]
    fn kind(&self) -> &'static str {
        match &self.inner {
            ManeuverCommand::Impulsive(_) => "impulsive",
            ManeuverCommand::Finite(_) => "finite",
        }
    }

    fn __repr__(&self) -> String {
        format!("PyManeuverCommand(kind={})", self.kind())
    }
}
