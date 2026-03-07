use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;

use crate::errors::LeibnizError;

impl From<LeibnizError> for PyErr {
    fn from(e: LeibnizError) -> Self {
        match e {
            LeibnizError::Validation(msg)
            | LeibnizError::ModelConfig(msg)
            | LeibnizError::ProviderConfig(msg)
            | LeibnizError::EventConfig(msg)
            | LeibnizError::ValueError(msg) => PyValueError::new_err(msg),
            LeibnizError::Runtime(msg) => PyRuntimeError::new_err(msg),
            LeibnizError::Integration(msg) => PyRuntimeError::new_err(msg),
            LeibnizError::External(err) => match err.downcast::<PyErr>() {
                Ok(pyerr) => *pyerr,
                Err(err) => PyRuntimeError::new_err(err.to_string()),
            },
        }
    }
}

impl From<PyErr> for LeibnizError {
    fn from(e: PyErr) -> Self {
        LeibnizError::External(Box::new(e))
    }
}
