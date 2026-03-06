use std::collections::{HashMap, HashSet};

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyReadonlyArray1};
use pyo3::exceptions::{PyRuntimeError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyAny, PyDict};

use crate::dynamics::DynamicsModel;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators;

impl From<LeibnizError> for PyErr {
    fn from(e: LeibnizError) -> Self {
        match e {
            LeibnizError::Runtime(msg) => PyRuntimeError::new_err(msg),
            LeibnizError::ValueError(msg) => PyValueError::new_err(msg),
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

pub(crate) type PyIntegrateReturn<'py> = (
    Bound<'py, PyArray1<f64>>,
    Bound<'py, PyArray2<f64>>,
    Bound<'py, PyArray2<f64>>,
    usize,
    usize,
    bool,
    Option<f64>,
    Option<Bound<'py, PyArray1<f64>>>,
);

pub(crate) type PyIntegrateReturnWithDiag<'py> = (
    Bound<'py, PyArray1<f64>>,
    Bound<'py, PyArray2<f64>>,
    Bound<'py, PyArray2<f64>>,
    usize,
    usize,
    bool,
    Option<f64>,
    Option<Bound<'py, PyArray1<f64>>>,
    Option<Bound<'py, PyDict>>,
);

pub(crate) fn validate_direction(direction: i32) -> PyResult<()> {
    if !(-1..=1).contains(&direction) {
        return Err(PyValueError::new_err("direction must be -1, 0, or 1"));
    }
    Ok(())
}

pub(crate) fn validate_event_tolerances(xtol: f64, gtol: f64) -> PyResult<()> {
    if !xtol.is_finite() || xtol <= 0.0 {
        return Err(PyValueError::new_err("xtol must be finite and > 0"));
    }
    if !gtol.is_finite() || gtol <= 0.0 {
        return Err(PyValueError::new_err("gtol must be finite and > 0"));
    }
    Ok(())
}

pub(crate) fn validate_tol(rtol: f64, atol: f64) -> PyResult<()> {
    if !rtol.is_finite() || rtol <= 0.0 {
        return Err(PyValueError::new_err("rtol must be finite and > 0"));
    }
    if !atol.is_finite() || atol <= 0.0 {
        return Err(PyValueError::new_err("atol must be finite and > 0"));
    }
    Ok(())
}

pub(crate) fn validate_steps(max_step: f64, min_step: f64, max_steps: usize) -> PyResult<()> {
    if !max_step.is_finite() && !max_step.is_infinite() {
        return Err(PyValueError::new_err("max_step must be finite or +inf"));
    }
    if max_step <= 0.0 {
        return Err(PyValueError::new_err("max_step must be > 0"));
    }
    if !min_step.is_finite() || min_step <= 0.0 {
        return Err(PyValueError::new_err("min_step must be finite and > 0"));
    }
    if max_step < min_step {
        return Err(PyValueError::new_err("max_step must be >= min_step"));
    }
    if max_steps == 0 {
        return Err(PyValueError::new_err("max_steps must be > 0"));
    }
    Ok(())
}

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
) -> PyResult<Option<integrators::EventFn<'static>>> {
    match event_type {
        Some("plane_crossing") => Ok(Some(integrators::EventFn::Surface(
            crate::events::SurfaceEvent::Plane {
                component: event_component,
                value: event_value,
                direction: None,
            },
        ))),
        Some("sphere_crossing") => Ok(Some(integrators::EventFn::Surface(
            crate::events::SurfaceEvent::Sphere {
                radius: event_value,
                direction: None,
            },
        ))),
        Some(other) => Err(PyValueError::new_err(format!(
            "unknown event_type: '{other}'"
        ))),
        None => Ok(None),
    }
}

pub(crate) fn read_vec1(
    name: &str,
    arr: PyReadonlyArray1<'_, f64>,
    require_non_empty: bool,
) -> PyResult<Vec<f64>> {
    let vec: Vec<f64> = arr.as_array().iter().copied().collect();
    if require_non_empty && vec.is_empty() {
        return Err(PyValueError::new_err(format!("{name} must be non-empty")));
    }
    if vec.iter().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(format!(
            "{name} must contain only finite values"
        )));
    }
    Ok(vec)
}

pub(crate) fn read_opt_vec1(
    name: &str,
    values: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<Option<Vec<f64>>> {
    values.map(|arr| read_vec1(name, arr, false)).transpose()
}

pub(crate) fn validate_time_array(t: &[f64], name: &str) -> PyResult<()> {
    if t.len() < 2 {
        return Err(PyValueError::new_err(format!(
            "{name} must have at least two entries"
        )));
    }
    for w in t.windows(2) {
        if w[1] <= w[0] {
            return Err(PyValueError::new_err(format!(
                "{name} must be strictly increasing (forward integration only)"
            )));
        }
    }
    Ok(())
}

pub(crate) fn call_rhs(
    py: Python<'_>,
    rhs: &Bound<'_, PyAny>,
    t: f64,
    y: &[f64],
    out: &mut [f64],
) -> LeibnizResult<()> {
    let y_arr = PyArray1::from_vec(py, y.to_vec());
    let result = rhs.call1((t, y_arr))?;
    let values: Vec<f64> = result.extract()?;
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
    let y_arr = PyArray1::from_vec(py, y.to_vec());
    let value: f64 = event_fn.call1((t, y_arr))?.extract()?;
    if !value.is_finite() {
        return Err(LeibnizError::ValueError(
            "event_fn must return a finite scalar".into(),
        ));
    }
    Ok(value)
}

pub(crate) fn flat_to_pyarray2<'py>(
    py: Python<'py>,
    flat: Vec<f64>,
    rows: usize,
    cols: usize,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let arr = Array2::from_shape_vec((rows, cols), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(arr.into_pyarray(py))
}

pub(crate) fn pack_result<'py>(
    py: Python<'py>,
    result: integrators::IntegrationResult,
) -> PyResult<PyIntegrateReturn<'py>> {
    let n_pts = result.times.len();
    let dim = result.dim;
    let times_obj = PyArray1::from_vec(py, result.times);
    let states_obj = flat_to_pyarray2(py, result.states_flat, n_pts, dim)?;
    let derivs_obj = flat_to_pyarray2(py, result.derivatives_flat, n_pts, dim)?;
    let event_state_obj = result.event_state.map(|v| PyArray1::from_vec(py, v));
    Ok((
        times_obj,
        states_obj,
        derivs_obj,
        result.accepted_steps,
        result.rejected_steps,
        result.event_hit,
        result.event_time,
        event_state_obj,
    ))
}

fn accel_diagnostics_to_pydict<'py>(
    py: Python<'py>,
    diag: &crate::dynamics::perturbations::AccelDiagnostics,
) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("frame", "propagation")?;
    d.set_item("units", "model_acceleration_units")?;
    d.set_item("sample_source", "internal_accepted_steps")?;
    d.set_item("sample_times", diag.sample_times.clone())?;
    d.set_item("term_ids", diag.term_ids.clone())?;
    d.set_item("values_flat", diag.values_flat.clone())?;
    Ok(d)
}

pub(crate) fn pack_result_with_diag<'py>(
    py: Python<'py>,
    result: integrators::IntegrationResult,
    accel_diag: Option<crate::dynamics::perturbations::AccelDiagnostics>,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let n_pts = result.times.len();
    let dim = result.dim;
    let times_obj = PyArray1::from_vec(py, result.times);
    let states_obj = flat_to_pyarray2(py, result.states_flat, n_pts, dim)?;
    let derivs_obj = flat_to_pyarray2(py, result.derivatives_flat, n_pts, dim)?;
    let event_state_obj = result.event_state.map(|v| PyArray1::from_vec(py, v));
    let accel_diag_obj = accel_diag
        .as_ref()
        .map(|d| accel_diagnostics_to_pydict(py, d))
        .transpose()?;
    Ok((
        times_obj,
        states_obj,
        derivs_obj,
        result.accepted_steps,
        result.rejected_steps,
        result.event_hit,
        result.event_time,
        event_state_obj,
        accel_diag_obj,
    ))
}

fn decimated_indices(n: usize, max_points: usize) -> Vec<usize> {
    if n == 0 {
        return Vec::new();
    }
    if max_points == 0 || n <= max_points {
        return (0..n).collect();
    }
    if max_points == 1 {
        return vec![0];
    }
    let mut out = Vec::with_capacity(max_points);
    let den = max_points - 1;
    for i in 0..max_points {
        let idx = i * (n - 1) / den;
        if out.last().copied() != Some(idx) {
            out.push(idx);
        }
    }
    out
}

pub(crate) fn collect_accel_diagnostics(
    model: &dyn DynamicsModel,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> crate::dynamics::perturbations::AccelDiagnostics {
    let n = sample_times
        .len()
        .min(sample_states_flat.len() / dim.max(1));
    if n == 0 {
        return crate::dynamics::perturbations::AccelDiagnostics::default();
    }

    let mut declared = Vec::new();
    model.declare_accel_terms(&mut declared);
    let mut term_ids = Vec::new();
    let mut seen = HashSet::new();
    for id in declared {
        if seen.insert(id.clone()) {
            term_ids.push(id);
        }
    }
    if term_ids.is_empty() {
        return crate::dynamics::perturbations::AccelDiagnostics::default();
    }
    let term_index: HashMap<String, usize> = term_ids
        .iter()
        .enumerate()
        .map(|(i, s)| (s.clone(), i))
        .collect();

    let indices = decimated_indices(n, max_points);
    let mut out_times = Vec::with_capacity(indices.len());
    let mut values_flat = Vec::with_capacity(indices.len() * term_ids.len() * 3);

    for &i in &indices {
        let t = sample_times[i];
        let y = &sample_states_flat[i * dim..(i + 1) * dim];
        out_times.push(t);

        let mut per_term = vec![[0.0_f64; 3]; term_ids.len()];
        let mut terms = Vec::new();
        model.accel_terms(t, y, &mut terms);
        for term in terms {
            if let Some(&j) = term_index.get(&term.term_id) {
                per_term[j][0] += term.accel[0];
                per_term[j][1] += term.accel[1];
                per_term[j][2] += term.accel[2];
            }
        }

        for a in &per_term {
            values_flat.push(a[0]);
            values_flat.push(a[1]);
            values_flat.push(a[2]);
        }
    }

    crate::dynamics::perturbations::AccelDiagnostics {
        sample_times: out_times,
        term_ids,
        values_flat,
    }
}

pub(crate) fn extract_params(dict: &Bound<'_, PyDict>) -> PyResult<HashMap<String, f64>> {
    let mut map = HashMap::new();
    for (key, value) in dict.iter() {
        let k: String = key.extract()?;
        let v: f64 = value.extract()?;
        map.insert(k, v);
    }
    Ok(map)
}

pub(crate) fn make_native_rhs<'a>(
    model: &'a dyn DynamicsModel,
) -> impl FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()> + 'a {
    move |t: f64, y: &[f64], out: &mut [f64]| -> LeibnizResult<()> {
        model.rhs(t, y, out);
        Ok(())
    }
}
