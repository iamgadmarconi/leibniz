use native_core::maneuvers::types::ManeuverCommand;
use pyo3::prelude::*;

use crate::types::burn::{EventCondition, ImpulsiveBurn};

#[pyclass(name = "PyManeuverCommand", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverCommand {
    pub(crate) inner: ManeuverCommand,
}

#[pymethods]
impl PyManeuverCommand {
    #[staticmethod]
    #[pyo3(signature = (dv, frame, *, epoch = None, trigger = None, body = None))]
    pub(crate) fn impulsive(
        dv: [f64; 3],
        frame: &str,
        epoch: Option<f64>,
        trigger: Option<EventCondition>,
        body: Option<&str>,
    ) -> PyResult<Self> {
        let burn = ImpulsiveBurn::new(dv, frame, epoch, trigger, body)?;
        Ok(Self {
            inner: ManeuverCommand::Impulsive(burn.to_core_spec()?),
        })
    }

    #[getter]
    fn kind(&self) -> &'static str {
        match self.inner {
            ManeuverCommand::Impulsive(_) => "impulsive",
            ManeuverCommand::Finite(_) => "finite",
        }
    }

    fn __repr__(&self) -> String {
        format!("PyManeuverCommand(kind={})", self.kind())
    }
}
