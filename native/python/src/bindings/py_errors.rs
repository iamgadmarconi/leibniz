use native_core::errors::LeibnizError;
use pyo3::{
    exceptions::{PyRuntimeError, PyValueError},
    prelude::*,
};

pub(crate) fn to_py_err(e: LeibnizError) -> PyErr {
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

pub(crate) fn to_leibniz_error(e: PyErr) -> LeibnizError {
    LeibnizError::External(Box::new(e))
}
