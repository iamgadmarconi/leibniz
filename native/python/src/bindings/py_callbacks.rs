use pyo3::exceptions::PyTypeError;
use pyo3::prelude::*;
use pyo3::types::PyAny;

use crate::bindings::py_errors::{to_leibniz_error, to_py_err};
use native_core::errors::{LeibnizError, LeibnizResult};
use native_core::integrators;
use native_core::propagation;

pub(crate) fn validate_callable(name: &str, obj: &Bound<'_, PyAny>) -> PyResult<()> {
    if !obj.is_callable() {
        return Err(PyTypeError::new_err(format!("{name} must be callable")));
    }
    Ok(())
}

pub(crate) fn make_native_event(
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    model_dim: usize,
) -> PyResult<Option<integrators::EventFn<'static>>> {
    propagation::EventLocator::from_native(event_type, event_component, event_value)
        .and_then(|event| {
            event
                .map(|locator| locator.build_event_fn(model_dim))
                .transpose()
        })
        .map_err(to_py_err)
}

pub(crate) fn call_rhs(
    py: Python<'_>,
    rhs: &Bound<'_, PyAny>,
    t: f64,
    y: &[f64],
    out: &mut [f64],
) -> LeibnizResult<()> {
    let y_arr = numpy::PyArray1::from_vec(py, y.to_vec());
    let result = rhs.call1((t, y_arr)).map_err(to_leibniz_error)?;
    let values: Vec<f64> = result.extract().map_err(to_leibniz_error)?;
    let dim = out.len();
    if values.len() != dim {
        return Err(LeibnizError::ValueError(format!(
            "rhs output length mismatch: expected {dim}, got {}",
            values.len()
        )));
    }
    if values.iter().any(|v| !v.is_finite()) {
        return Err(LeibnizError::ValueError(
            "rhs output must contain only finite values".into(),
        ));
    }
    out.copy_from_slice(&values);
    Ok(())
}

pub(crate) fn call_event(
    py: Python<'_>,
    event_fn: &Bound<'_, PyAny>,
    t: f64,
    y: &[f64],
) -> LeibnizResult<f64> {
    let y_arr = numpy::PyArray1::from_vec(py, y.to_vec());
    let value: f64 = event_fn
        .call1((t, y_arr))
        .map_err(to_leibniz_error)?
        .extract()
        .map_err(to_leibniz_error)?;
    if !value.is_finite() {
        return Err(LeibnizError::ValueError(
            "event_fn must return a finite scalar".into(),
        ));
    }
    Ok(value)
}
