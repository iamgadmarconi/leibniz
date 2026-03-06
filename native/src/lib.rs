mod atmosphere;
mod coefficients;
mod dynamics;
mod frames;
mod groundtrack;
mod integrators;
mod jit;
mod polynomial;
mod spice;
mod utils;

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyReadonlyArray1};
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyAny, PyDict, PyList, PyModule};

use dynamics::DynamicsModel;
use dynamics::perturbations::ephemeris::EphemerisProvider;
use dynamics::perturbations::rotation::RotationProvider;
use dynamics::perturbations::{CompositeDynamics, Perturbation};

type PyIntegrateReturn<'py> = (
    Bound<'py, PyArray1<f64>>,
    Bound<'py, PyArray2<f64>>,
    Bound<'py, PyArray2<f64>>,
    usize,
    usize,
    bool,
    Option<f64>,
    Option<Bound<'py, PyArray1<f64>>>,
);

type PyIntegrateReturnWithDiag<'py> = (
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

fn validate_direction(direction: i32) -> PyResult<()> {
    if !(-1..=1).contains(&direction) {
        return Err(PyValueError::new_err("direction must be -1, 0, or 1"));
    }
    Ok(())
}

fn validate_event_tolerances(xtol: f64, gtol: f64) -> PyResult<()> {
    if !xtol.is_finite() || xtol <= 0.0 {
        return Err(PyValueError::new_err("xtol must be finite and > 0"));
    }
    if !gtol.is_finite() || gtol <= 0.0 {
        return Err(PyValueError::new_err("gtol must be finite and > 0"));
    }
    Ok(())
}

fn validate_tol(rtol: f64, atol: f64) -> PyResult<()> {
    if !rtol.is_finite() || rtol <= 0.0 {
        return Err(PyValueError::new_err("rtol must be finite and > 0"));
    }
    if !atol.is_finite() || atol <= 0.0 {
        return Err(PyValueError::new_err("atol must be finite and > 0"));
    }
    Ok(())
}

fn validate_steps(max_step: f64, min_step: f64, max_steps: usize) -> PyResult<()> {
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

fn validate_callable(name: &str, obj: &Bound<'_, PyAny>) -> PyResult<()> {
    if !obj.is_callable() {
        return Err(PyTypeError::new_err(format!("{name} must be callable")));
    }
    Ok(())
}

fn make_native_event(
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
) -> PyResult<Option<integrators::EventFn<'static>>> {
    match event_type {
        Some("plane_crossing") => Ok(Some(integrators::EventFn::PlaneCrossing {
            component: event_component,
            value: event_value,
        })),
        Some("sphere_crossing") => Ok(Some(integrators::EventFn::SphereCrossing {
            radius: event_value,
        })),
        Some(other) => Err(PyValueError::new_err(format!(
            "unknown event_type: '{other}'"
        ))),
        None => Ok(None),
    }
}

fn read_vec1(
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

fn validate_time_array(t: &[f64], name: &str) -> PyResult<()> {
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

fn call_rhs(
    py: Python<'_>,
    rhs: &Bound<'_, PyAny>,
    t: f64,
    y: &[f64],
    out: &mut [f64],
) -> PyResult<()> {
    let y_arr = PyArray1::from_vec(py, y.to_vec());
    let result = rhs.call1((t, y_arr))?;
    let values: Vec<f64> = result.extract()?;
    let dim = out.len();
    if values.len() != dim {
        return Err(PyValueError::new_err(format!(
            "rhs output length mismatch: expected {dim}, got {}",
            values.len()
        )));
    }
    if values.iter().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(
            "rhs output must contain only finite values",
        ));
    }
    out.copy_from_slice(&values);
    Ok(())
}

fn call_event(py: Python<'_>, event_fn: &Bound<'_, PyAny>, t: f64, y: &[f64]) -> PyResult<f64> {
    let y_arr = PyArray1::from_vec(py, y.to_vec());
    let value: f64 = event_fn.call1((t, y_arr))?.extract()?;
    if !value.is_finite() {
        return Err(PyValueError::new_err(
            "event_fn must return a finite scalar",
        ));
    }
    Ok(value)
}

fn flat_to_pyarray2<'py>(
    py: Python<'py>,
    flat: Vec<f64>,
    rows: usize,
    cols: usize,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let arr = Array2::from_shape_vec((rows, cols), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(arr.into_pyarray(py))
}

fn pack_result<'py>(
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
    diag: &dynamics::perturbations::AccelDiagnostics,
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

fn pack_result_with_diag<'py>(
    py: Python<'py>,
    result: integrators::IntegrationResult,
    accel_diag: Option<dynamics::perturbations::AccelDiagnostics>,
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

fn collect_accel_diagnostics(
    model: &dyn DynamicsModel,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> dynamics::perturbations::AccelDiagnostics {
    let n = sample_times.len().min(sample_states_flat.len() / dim.max(1));
    if n == 0 {
        return dynamics::perturbations::AccelDiagnostics::default();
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
        return dynamics::perturbations::AccelDiagnostics::default();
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

    dynamics::perturbations::AccelDiagnostics {
        sample_times: out_times,
        term_ids,
        values_flat,
    }
}

#[pyfunction]
#[pyo3(signature = (rhs, y0, t_vals, order=4, event_fn=None, event_type=None, event_component=0, event_value=0.0, direction=0, terminal=true, xtol=1e-12, gtol=1e-12))]
fn integrate_fixed<'py>(
    py: Python<'py>,
    rhs: &Bound<'py, PyAny>,
    y0: PyReadonlyArray1<'py, f64>,
    t_vals: PyReadonlyArray1<'py, f64>,
    order: u8,
    event_fn: Option<&Bound<'py, PyAny>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<PyIntegrateReturn<'py>> {
    validate_callable("rhs", rhs)?;
    validate_direction(direction)?;
    validate_event_tolerances(xtol, gtol)?;
    if !matches!(order, 4 | 6 | 8) {
        return Err(PyValueError::new_err("order must be 4, 6, or 8"));
    }

    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_vals", t_vals, true)?;
    validate_time_array(&t_vec, "t_vals")?;

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| call_rhs(py, rhs, t, y, out);

    let result = if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
        integrators::fixed::integrate_fixed(
            &mut rhs_cb, &y0_vec, &t_vec, order,
            Some(&mut native_ev), direction, terminal, xtol, gtol,
        )?
    } else if let Some(ev) = event_fn {
        validate_callable("event_fn", ev)?;
        let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
        let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
        integrators::fixed::integrate_fixed(
            &mut rhs_cb, &y0_vec, &t_vec, order,
            Some(&mut event_obj), direction, terminal, xtol, gtol,
        )?
    } else {
        integrators::fixed::integrate_fixed(
            &mut rhs_cb, &y0_vec, &t_vec, order,
            None, direction, terminal, xtol, gtol,
        )?
    };

    pack_result(py, result)
}

#[pyfunction]
#[pyo3(signature = (
    rhs,
    y0,
    t_eval,
    rtol=1e-9,
    atol=1e-9,
    max_step=1e300,
    min_step=1e-12,
    max_steps=1_000_000,
    event_fn=None,
    event_type=None,
    event_component=0,
    event_value=0.0,
    direction=0,
    terminal=true,
    xtol=1e-12,
    gtol=1e-12
))]
fn integrate_rk45<'py>(
    py: Python<'py>,
    rhs: &Bound<'py, PyAny>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    event_fn: Option<&Bound<'py, PyAny>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<PyIntegrateReturn<'py>> {
    validate_callable("rhs", rhs)?;
    validate_direction(direction)?;
    validate_event_tolerances(xtol, gtol)?;
    validate_tol(rtol, atol)?;
    validate_steps(max_step, min_step, max_steps)?;

    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| call_rhs(py, rhs, t, y, out);

    let result = if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
        integrators::rk45::integrate_rk45(
            &mut rhs_cb, &y0_vec, &t_vec, rtol, atol, max_step, min_step, max_steps,
            Some(&mut native_ev), direction, terminal, xtol, gtol,
        )?
    } else if let Some(ev) = event_fn {
        validate_callable("event_fn", ev)?;
        let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
        let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
        integrators::rk45::integrate_rk45(
            &mut rhs_cb, &y0_vec, &t_vec, rtol, atol, max_step, min_step, max_steps,
            Some(&mut event_obj), direction, terminal, xtol, gtol,
        )?
    } else {
        integrators::rk45::integrate_rk45(
            &mut rhs_cb, &y0_vec, &t_vec, rtol, atol, max_step, min_step, max_steps,
            None, direction, terminal, xtol, gtol,
        )?
    };

    pack_result(py, result)
}

#[pyfunction]
#[pyo3(signature = (
    rhs,
    y0,
    t_eval,
    rtol=1e-9,
    atol=1e-9,
    max_step=1e300,
    min_step=1e-12,
    max_steps=1_000_000,
    event_fn=None,
    event_type=None,
    event_component=0,
    event_value=0.0,
    direction=0,
    terminal=true,
    xtol=1e-12,
    gtol=1e-12
))]
fn integrate_dop853<'py>(
    py: Python<'py>,
    rhs: &Bound<'py, PyAny>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    event_fn: Option<&Bound<'py, PyAny>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<PyIntegrateReturn<'py>> {
    validate_callable("rhs", rhs)?;
    validate_direction(direction)?;
    validate_event_tolerances(xtol, gtol)?;
    validate_tol(rtol, atol)?;
    validate_steps(max_step, min_step, max_steps)?;

    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| call_rhs(py, rhs, t, y, out);

    let result = if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
        integrators::dop853::integrate_dop853(
            &mut rhs_cb, &y0_vec, &t_vec, rtol, atol, max_step, min_step, max_steps,
            Some(&mut native_ev), direction, terminal, xtol, gtol,
        )?
    } else if let Some(ev) = event_fn {
        validate_callable("event_fn", ev)?;
        let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
        let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
        integrators::dop853::integrate_dop853(
            &mut rhs_cb, &y0_vec, &t_vec, rtol, atol, max_step, min_step, max_steps,
            Some(&mut event_obj), direction, terminal, xtol, gtol,
        )?
    } else {
        integrators::dop853::integrate_dop853(
            &mut rhs_cb, &y0_vec, &t_vec, rtol, atol, max_step, min_step, max_steps,
            None, direction, terminal, xtol, gtol,
        )?
    };

    pack_result(py, result)
}

/// Extract `jac_h` from a Python `list[list[numpy.ndarray]]`.
///
/// The Python arrays may be complex128 (from Numba typed lists); we take the
/// real part of every element since the symplectic integrator operates in R.
fn extract_jac_h(obj: &Bound<'_, PyList>) -> PyResult<Vec<Vec<Vec<f64>>>> {
    let n_vars = obj.len();
    let mut jac_h = Vec::with_capacity(n_vars);
    for var_idx in 0..n_vars {
        let inner_obj = obj.get_item(var_idx)?;
        let inner_list: Bound<'_, PyList> = inner_obj.extract()?;
        let n_degrees = inner_list.len();
        let mut degrees = Vec::with_capacity(n_degrees);
        for d in 0..n_degrees {
            let arr_any = inner_list.get_item(d)?;
            // Try f64 first, then fall back to complex128 (take real part).
            // Use Python .real attribute as the most robust approach.
            let real_arr = if arr_any
                .getattr("dtype")?
                .str()?
                .to_string()
                .contains("complex")
            {
                arr_any.getattr("real")?
            } else {
                arr_any.clone()
            };
            let values: Vec<f64> = real_arr.extract()?;
            degrees.push(values);
        }
        jac_h.push(degrees);
    }
    Ok(jac_h)
}

/// Extract `clmo_h` from a Python `list[numpy.ndarray]` of uint32 arrays.
fn extract_clmo_h(obj: &Bound<'_, PyList>) -> PyResult<Vec<Vec<u32>>> {
    let n_degrees = obj.len();
    let mut clmo = Vec::with_capacity(n_degrees);
    for d in 0..n_degrees {
        let arr_any = obj.get_item(d)?;
        let values: Vec<u32> = arr_any.extract()?;
        clmo.push(values);
    }
    Ok(clmo)
}

#[pyfunction]
#[pyo3(signature = (
    jac_h,
    clmo_h,
    y0,
    t_vals,
    order,
    c_omega_heuristic,
    event_fn = None,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
))]
fn integrate_symplectic<'py>(
    py: Python<'py>,
    jac_h: &Bound<'py, PyList>,
    clmo_h: &Bound<'py, PyList>,
    y0: PyReadonlyArray1<'py, f64>,
    t_vals: PyReadonlyArray1<'py, f64>,
    order: usize,
    c_omega_heuristic: f64,
    event_fn: Option<&Bound<'py, PyAny>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<PyIntegrateReturn<'py>> {
    validate_direction(direction)?;
    validate_event_tolerances(xtol, gtol)?;

    if order < 2 || order % 2 != 0 {
        return Err(PyValueError::new_err(
            "Symplectic integrator order must be even and >= 2",
        ));
    }
    if !c_omega_heuristic.is_finite() || c_omega_heuristic <= 0.0 {
        return Err(PyValueError::new_err(
            "c_omega_heuristic must be finite and > 0",
        ));
    }

    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_vals", t_vals, true)?;

    if t_vec.len() < 2 {
        return Err(PyValueError::new_err(
            "t_vals must have at least two entries",
        ));
    }
    if y0_vec.len() != 6 {
        return Err(PyValueError::new_err(
            "y0 must have exactly 6 elements (2 * 3 DOF)",
        ));
    }

    let jac_data = extract_jac_h(jac_h)?;
    let clmo_data = extract_clmo_h(clmo_h)?;

    if jac_data.len() != 6 {
        return Err(PyValueError::new_err(
            "jac_h must contain exactly 6 variable entries",
        ));
    }

    let poly_sys = polynomial::PolynomialSystem::new(jac_data, clmo_data);

    let result = if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
        integrators::symplectic::integrate_symplectic_until_event(
            &y0_vec, &t_vec, &poly_sys, order, c_omega_heuristic,
            &mut native_ev, direction, xtol, gtol, terminal,
        )?
    } else if let Some(ev) = event_fn {
        validate_callable("event_fn", ev)?;
        let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
        let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
        integrators::symplectic::integrate_symplectic_until_event(
            &y0_vec, &t_vec, &poly_sys, order, c_omega_heuristic,
            &mut event_obj, direction, xtol, gtol, terminal,
        )?
    } else {
        integrators::symplectic::integrate_symplectic(
            &y0_vec, &t_vec, &poly_sys, order, c_omega_heuristic,
        )
    };

    pack_result(py, result)
}

fn extract_params(dict: &Bound<'_, PyDict>) -> PyResult<HashMap<String, f64>> {
    let mut map = HashMap::new();
    for (key, value) in dict.iter() {
        let k: String = key.extract()?;
        let v: f64 = value.extract()?;
        map.insert(k, v);
    }
    Ok(map)
}

fn make_native_rhs<'a>(
    model: &'a dyn dynamics::DynamicsModel,
) -> impl FnMut(f64, &[f64], &mut [f64]) -> PyResult<()> + 'a {
    move |t: f64, y: &[f64], out: &mut [f64]| -> PyResult<()> {
        model.rhs(t, y, out);
        Ok(())
    }
}

fn extract_f64(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<f64> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<f64>()
}

fn extract_f64_default(dict: &Bound<'_, PyDict>, key: &str, default: f64) -> PyResult<f64> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<f64>(),
        None => Ok(default),
    }
}

fn extract_f64_list(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Vec<f64>> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<Vec<f64>>()
}

fn extract_string_default(dict: &Bound<'_, PyDict>, key: &str, default: &str) -> PyResult<String> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<String>(),
        None => Ok(default.to_string()),
    }
}

fn extract_usize(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<usize> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<usize>()
}

fn extract_usize_default(dict: &Bound<'_, PyDict>, key: &str, default: usize) -> PyResult<usize> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<usize>(),
        None => Ok(default),
    }
}

fn extract_bool_default(dict: &Bound<'_, PyDict>, key: &str, default: bool) -> PyResult<bool> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<bool>(),
        None => Ok(default),
    }
}

fn extract_opt_f64_list(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<Vec<f64>>> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<Vec<f64>>().map(Some),
        None => Ok(None),
    }
}

fn build_perturbations(
    pert_list: &Bound<'_, PyList>,
    sun_provider: Option<Arc<EphemerisProvider>>,
    cb_provider: Option<Arc<EphemerisProvider>>,
    rotation_provider: Option<Arc<RotationProvider>>,
) -> PyResult<Vec<Box<dyn Perturbation>>> {
    use dynamics::perturbations::{drag, gravity, gravity_egm2008, srp};

    let mut result: Vec<Box<dyn Perturbation>> = Vec::new();

    for i in 0..pert_list.len() {
        let item = pert_list.get_item(i)?;
        let dict: Bound<'_, PyDict> = item.extract()?;
        let pert_type: String = dict
            .get_item("type")?
            .ok_or_else(|| PyValueError::new_err("perturbation dict missing 'type'"))?
            .extract()?;

        match pert_type.as_str() {
            "zonal_harmonics" => {
                let body_mu = extract_f64(&dict, "body_mu")?;
                let body_radius = extract_f64(&dict, "body_radius")?;
                let j_coeffs = extract_f64_list(&dict, "j_coeffs")?;
                let pole_ra = extract_f64_default(&dict, "pole_ra", 0.0)?;
                let pole_dec = extract_f64_default(&dict, "pole_dec", 90.0)?;
                let field = Box::new(gravity::ZonalFieldModel::new(body_mu, body_radius, j_coeffs));
                let pole_rotation = Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
                result.push(Box::new(gravity::GravityModelPerturbation::new(
                    field,
                    cb_provider.clone(),
                    Some(pole_rotation),
                    "gravity.zonal",
                )));
            }
            "egm2008" => {
                let body_mu = extract_f64(&dict, "body_mu")?;
                let body_radius = extract_f64(&dict, "body_radius")?;
                let coeff_path = extract_string_default(&dict, "coeff_path", "")?;
                if coeff_path.trim().is_empty() {
                    return Err(PyValueError::new_err(
                        "egm2008 perturbation requires non-empty 'coeff_path'",
                    ));
                }
                let degree = extract_usize(&dict, "degree")?;
                let order = extract_usize_default(&dict, "order", degree)?;
                let field = gravity_egm2008::Egm2008FieldModel::from_file(
                    body_mu,
                    body_radius,
                    &coeff_path,
                    degree,
                    order,
                )
                .map_err(PyValueError::new_err)?;
                let rot = rotation_provider.clone().ok_or_else(|| {
                    PyValueError::new_err(
                        "egm2008 perturbation requires sampled body-fixed rotation matrices",
                    )
                })?;
                result.push(Box::new(gravity::GravityModelPerturbation::new(
                    Box::new(field),
                    cb_provider.clone(),
                    Some(rot),
                    "gravity.egm2008",
                )));
            }
            "drag" => {
                let cd = extract_f64(&dict, "cd")?;
                let area_m2 = extract_f64(&dict, "area_m2")?;
                let mass_kg = extract_f64(&dict, "mass_kg")?;
                let body_radius_km = extract_f64(&dict, "body_radius_km")?;
                let rho0 = extract_f64(&dict, "rho0")?;
                let h0 = extract_f64_default(&dict, "h0", 0.0)?;
                let scale_height = extract_f64(&dict, "scale_height")?;
                let omega = extract_f64_list(&dict, "omega")?;
                if omega.len() != 3 {
                    return Err(PyValueError::new_err("drag 'omega' must have 3 elements"));
                }
                let atmosphere = extract_string_default(&dict, "atmosphere", "exponential")?;
                let omega_vec = [omega[0], omega[1], omega[2]];
                if atmosphere.eq_ignore_ascii_case("nrlmsis2.1")
                    || atmosphere.eq_ignore_ascii_case("nrlmsis21")
                {
                    let f107 = extract_f64_default(&dict, "f107", 150.0)?;
                    let f107a = extract_f64_default(&dict, "f107a", f107)?;
                    let ap = extract_f64_default(&dict, "ap", 4.0)?;
                    let epoch_day = extract_f64_default(&dict, "epoch_day", 1.0)?;
                    let epoch_utsec = extract_f64_default(&dict, "epoch_utsec", 0.0)?;
                    let allow_fallback = extract_bool_default(&dict, "allow_fallback", false)?;
                    let ap_history_vec = extract_opt_f64_list(&dict, "ap_history")?;
                    let ap_history = if let Some(v) = ap_history_vec {
                        if v.len() != 7 {
                            return Err(PyValueError::new_err(
                                "drag 'ap_history' must have 7 elements when provided",
                            ));
                        }
                        Some([v[0], v[1], v[2], v[3], v[4], v[5], v[6]])
                    } else {
                        None
                    };
                    let weather_sample_times = extract_opt_f64_list(&dict, "weather_sample_times")?;
                    let f107_series = extract_opt_f64_list(&dict, "f107_series")?;
                    let f107a_series = extract_opt_f64_list(&dict, "f107a_series")?;
                    let ap_series_flat = extract_opt_f64_list(&dict, "ap_series_flat")?;
                    result.push(Box::new(drag::DragWithAtmosphereModel::new_nrlmsis21(
                        cd,
                        area_m2,
                        mass_kg,
                        body_radius_km,
                        omega_vec,
                        cb_provider.clone(),
                        f107,
                        f107a,
                        ap,
                        ap_history,
                        epoch_day,
                        epoch_utsec,
                        weather_sample_times,
                        f107_series,
                        f107a_series,
                        ap_series_flat,
                        allow_fallback,
                        rho0,
                        h0,
                        scale_height,
                        rotation_provider.clone(),
                    )));
                } else {
                    result.push(Box::new(drag::DragWithAtmosphereModel::new_exponential(
                        cd,
                        area_m2,
                        mass_kg,
                        body_radius_km,
                        rho0,
                        h0,
                        scale_height,
                        omega_vec,
                        cb_provider.clone(),
                        rotation_provider.clone(),
                    )));
                }
            }
            "srp" => {
                let cr = extract_f64(&dict, "cr")?;
                let area_m2 = extract_f64(&dict, "area_m2")?;
                let mass_kg = extract_f64(&dict, "mass_kg")?;
                let shadow_body_radius = extract_f64_default(&dict, "shadow_body_radius", 0.0)?;
                let occulting_body_radius_km = extract_f64_default(
                    &dict,
                    "occulting_body_radius_km",
                    shadow_body_radius,
                )?;
                let sun_radius_km = extract_f64_default(&dict, "sun_radius_km", 695700.0)?;
                let eclipse_model = match extract_string_default(&dict, "eclipse_model", "conical")?
                    .to_ascii_lowercase()
                    .as_str()
                {
                    "conical" => srp::EclipseModel::Conical,
                    "cylindrical" => srp::EclipseModel::Cylindrical,
                    other => {
                        return Err(PyValueError::new_err(format!(
                            "srp 'eclipse_model' must be 'conical' or 'cylindrical', got '{other}'"
                        )));
                    }
                };
                let sp = sun_provider.clone().ok_or_else(|| {
                    PyValueError::new_err("SRP requires sun ephemeris (sun_positions_flat)")
                })?;
                result.push(Box::new(srp::SolarRadiationPressure::new(
                    cr,
                    area_m2,
                    mass_kg,
                    sp,
                    eclipse_model,
                    sun_radius_km,
                    occulting_body_radius_km,
                    cb_provider.clone(),
                )));
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown perturbation type: '{other}'"
                )));
            }
        }
    }

    Ok(result)
}

fn make_optional_provider(
    positions: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<Arc<EphemerisProvider>>> {
    match (positions, times) {
        (Some(p), Some(t)) => {
            let pv: Vec<f64> = p.as_array().iter().copied().collect();
            let tv: Vec<f64> = t.as_array().iter().copied().collect();
            let prov = EphemerisProvider::new(pv, tv)
                .map_err(|e| PyValueError::new_err(format!("{name}: {e}")))?;
            Ok(Some(Arc::new(prov)))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: positions and times must both be provided or both omitted"
        ))),
    }
}

fn make_optional_rotation_provider(
    matrices: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<Arc<RotationProvider>>> {
    match (matrices, times) {
        (Some(m), Some(t)) => {
            let mv: Vec<f64> = m.as_array().iter().copied().collect();
            let tv: Vec<f64> = t.as_array().iter().copied().collect();
            let provider = RotationProvider::new_sampled(mv, tv)
                .map_err(|e| PyValueError::new_err(format!("{name}: {e}")))?;
            Ok(Some(Arc::new(provider)))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: matrices and times must both be provided or both omitted"
        ))),
    }
}

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = 1_000_000,
    order = 4,
    perturbations = None,
    sun_positions_flat = None,
    sun_sample_times = None,
    cb_positions_flat = None,
    cb_sample_times = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    return_accel_diagnostics = false,
    diag_max_points = 4000,
))]
fn integrate_native<'py>(
    py: Python<'py>,
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    perturbations: Option<&Bound<'py, PyList>>,
    sun_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    cb_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    cb_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let params_map = extract_params(params)?;
    let model = dynamics::create_model(model_id, &params_map).map_err(PyValueError::new_err)?;
    let dim = model.dim();

    let y0_vec = read_vec1("y0", y0, true)?;
    if y0_vec.len() != dim {
        return Err(PyValueError::new_err(format!(
            "y0 length ({}) does not match model dimension ({dim})",
            y0_vec.len()
        )));
    }
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let final_model: Box<dyn DynamicsModel> = if let Some(pert_list) = perturbations {
        if pert_list.len() > 0 {
            let sun_prov = make_optional_provider(sun_positions_flat, sun_sample_times, "sun")?;
            let cb_prov = make_optional_provider(cb_positions_flat, cb_sample_times, "cb")?;
            let rot_prov =
                make_optional_rotation_provider(rot_matrices_flat, rot_sample_times, "rotation")?;
            let perts = build_perturbations(pert_list, sun_prov, cb_prov, rot_prov)?;
            Box::new(CompositeDynamics::new(model, perts, None))
        } else {
            model
        }
    } else {
        model
    };

    let mut rhs_cb = make_native_rhs(final_model.as_ref());

    let result = match method {
        "rk4" | "rk6" | "rk8" => {
            let ord: u8 = match method {
                "rk4" => 4,
                "rk6" => 6,
                "rk8" => 8,
                _ => unreachable!(),
            };
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                ord,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "rk45" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::rk45::integrate_rk45(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "dop853" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::dop853::integrate_dop853(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "fixed" => {
            if !matches!(order, 4 | 6 | 8) {
                return Err(PyValueError::new_err("order must be 4, 6, or 8"));
            }
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        _ => {
            return Err(PyValueError::new_err(format!("unknown method: '{method}'")));
        }
    };

    drop(rhs_cb);
    let accel_diag = if return_accel_diagnostics {
        let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
        let sample_states = result.internal_states_flat.as_ref().unwrap_or(&result.states_flat);
        Some(collect_accel_diagnostics(
            final_model.as_ref(),
            sample_times,
            sample_states,
            result.dim,
            diag_max_points.max(1),
        ))
    } else {
        None
    };

    pack_result_with_diag(py, result, accel_diag)
}

#[pyfunction]
#[pyo3(signature = (
    equations,
    constants,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = 1_000_000,
    order = 4,
))]
fn integrate_jit<'py>(
    py: Python<'py>,
    equations: Vec<String>,
    constants: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
) -> PyResult<PyIntegrateReturn<'py>> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map).map_err(PyValueError::new_err)?;
    system.validate_indices().map_err(PyValueError::new_err)?;

    let dim = system.dim();
    let y0_vec = read_vec1("y0", y0, true)?;
    if y0_vec.len() != dim {
        return Err(PyValueError::new_err(format!(
            "y0 length ({}) does not match number of equations ({dim})",
            y0_vec.len()
        )));
    }
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let model: Box<dyn dynamics::DynamicsModel> = Box::new(system);
    let mut rhs_cb = make_native_rhs(model.as_ref());

    let result = match method {
        "rk4" | "rk6" | "rk8" => {
            let ord: u8 = match method {
                "rk4" => 4,
                "rk6" => 6,
                "rk8" => 8,
                _ => unreachable!(),
            };
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                ord,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "rk45" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::rk45::integrate_rk45(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "dop853" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::dop853::integrate_dop853(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "fixed" => {
            if !matches!(order, 4 | 6 | 8) {
                return Err(PyValueError::new_err("order must be 4, 6, or 8"));
            }
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        _ => {
            return Err(PyValueError::new_err(format!("unknown method: '{method}'")));
        }
    };

    pack_result(py, result)
}

#[pyfunction]
#[pyo3(signature = (
    body_mus,
    body_positions_flat,
    sample_times,
    n_bodies,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = 1_000_000,
    perturbations = None,
    central_body_index = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    return_accel_diagnostics = false,
    diag_max_points = 4000,
))]
fn integrate_nbody<'py>(
    py: Python<'py>,
    body_mus: PyReadonlyArray1<'py, f64>,
    body_positions_flat: PyReadonlyArray1<'py, f64>,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_bodies: usize,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    perturbations: Option<&Bound<'py, PyList>>,
    central_body_index: Option<usize>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let mus: Vec<f64> = body_mus.as_array().iter().copied().collect();
    let positions: Vec<f64> = body_positions_flat.as_array().iter().copied().collect();
    let stimes: Vec<f64> = sample_times.as_array().iter().copied().collect();

    if mus.len() != n_bodies {
        return Err(PyValueError::new_err(format!(
            "body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }

    let n_samp = stimes.len();

    // Extract sun (index 0) and central body ephemeris for perturbations
    let (sun_prov, cb_prov) = if perturbations.as_ref().is_some_and(|l| l.len() > 0) {
        let sun_pos: Vec<f64> = positions[..n_samp * 3].to_vec();
        let sp = Arc::new(
            EphemerisProvider::new(sun_pos, stimes.clone())
                .map_err(|e| PyValueError::new_err(format!("sun ephemeris: {e}")))?,
        );

        let cp = if let Some(cb_idx) = central_body_index {
            if cb_idx >= n_bodies {
                return Err(PyValueError::new_err("central_body_index out of range"));
            }
            let start = cb_idx * n_samp * 3;
            let end = start + n_samp * 3;
            let cb_pos: Vec<f64> = positions[start..end].to_vec();
            Some(Arc::new(
                EphemerisProvider::new(cb_pos, stimes.clone())
                    .map_err(|e| PyValueError::new_err(format!("cb ephemeris: {e}")))?,
            ))
        } else {
            None
        };

        (Some(sp), cp)
    } else {
        (None, None)
    };

    let model =
        dynamics::n_body::NBody::new(mus, positions, stimes).map_err(PyValueError::new_err)?;

    let y0_vec = read_vec1("y0", y0, true)?;
    if y0_vec.len() != 6 {
        return Err(PyValueError::new_err("y0 must have 6 elements for n-body"));
    }
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let final_model: Box<dyn DynamicsModel> = if let Some(pert_list) = perturbations {
        if pert_list.len() > 0 {
            let rot_prov =
                make_optional_rotation_provider(rot_matrices_flat, rot_sample_times, "rotation")?;
            let perts = build_perturbations(pert_list, sun_prov, cb_prov, rot_prov)?;
            Box::new(CompositeDynamics::new(Box::new(model), perts, None))
        } else {
            Box::new(model)
        }
    } else {
        Box::new(model)
    };

    let mut rhs_cb = make_native_rhs(final_model.as_ref());

    let result = match method {
        "rk45" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::rk45::integrate_rk45(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "dop853" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::dop853::integrate_dop853(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        _ => {
            return Err(PyValueError::new_err(format!(
                "n-body only supports rk45/dop853, got '{method}'"
            )));
        }
    };

    drop(rhs_cb);
    let accel_diag = if return_accel_diagnostics {
        let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
        let sample_states = result.internal_states_flat.as_ref().unwrap_or(&result.states_flat);
        Some(collect_accel_diagnostics(
            final_model.as_ref(),
            sample_times,
            sample_states,
            result.dim,
            diag_max_points.max(1),
        ))
    } else {
        None
    };

    pack_result_with_diag(py, result, accel_diag)
}

#[pyfunction]
fn list_models<'py>(py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
    let models = dynamics::list_models();
    let list = PyList::empty(py);
    for m in &models {
        let dict = PyDict::new(py);
        dict.set_item("id", m.id)?;
        dict.set_item("name", m.display_name)?;
        dict.set_item("dim", m.dim)?;
        dict.set_item("params", PyList::new(py, m.param_names)?)?;
        dict.set_item("states", PyList::new(py, m.state_names)?)?;
        dict.set_item("description", m.description)?;
        list.append(dict)?;
    }
    Ok(list)
}

#[pyfunction]
fn validate_equations(equations: Vec<String>, constants: &Bound<'_, PyDict>) -> PyResult<bool> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map).map_err(PyValueError::new_err)?;
    system.validate_indices().map_err(PyValueError::new_err)?;
    Ok(true)
}

fn extract_frame_params(dict: Option<&Bound<'_, PyDict>>) -> PyResult<HashMap<String, String>> {
    let mut out = HashMap::new();
    let Some(d) = dict else {
        return Ok(out);
    };
    for (k, v) in d.iter() {
        let key: String = k.extract()?;
        let val: String = if let Ok(b) = v.extract::<bool>() {
            b.to_string()
        } else if let Ok(i) = v.extract::<i64>() {
            i.to_string()
        } else if let Ok(f) = v.extract::<f64>() {
            f.to_string()
        } else if let Ok(s) = v.extract::<String>() {
            s
        } else {
            return Err(PyValueError::new_err(format!(
                "frame_params['{key}'] must be bool|int|float|string"
            )));
        };
        out.insert(key, val);
    }
    Ok(out)
}

fn py_ephemeris_to_map(dict: &Bound<'_, PyDict>) -> PyResult<HashMap<String, Vec<[f64; 3]>>> {
    let mut out: HashMap<String, Vec<[f64; 3]>> = HashMap::new();
    for (k, v) in dict.iter() {
        let key: String = k.extract()?;
        let positions: Vec<Vec<f64>> = v.extract()?;
        let mut body = Vec::with_capacity(positions.len());
        for (i, p) in positions.iter().enumerate() {
            if p.len() < 3 {
                return Err(PyValueError::new_err(format!(
                    "body_ephemeris['{key}'][{i}] must have at least 3 elements"
                )));
            }
            let x = p[0];
            let y = p[1];
            let z = p[2];
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "body_ephemeris['{key}'][{i}] contains non-finite values"
                )));
            }
            body.push([x, y, z]);
        }
        out.insert(key, body);
    }
    Ok(out)
}

fn py_states_to_vec(states: Option<&Bound<'_, PyList>>) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(list) = states else {
        return Ok(None);
    };
    let rows: Vec<Vec<f64>> = list.extract()?;
    if rows.iter().flatten().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(
            "trajectory_states must contain only finite values",
        ));
    }
    Ok(Some(rows))
}

fn ephemeris_map_to_pydict<'py>(
    py: Python<'py>,
    body_ephemeris: &HashMap<String, Vec<[f64; 3]>>,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    for (name, positions) in body_ephemeris {
        let rows: Vec<Vec<f64>> = positions.iter().map(|p| vec![p[0], p[1], p[2]]).collect();
        out.set_item(name, rows)?;
    }
    Ok(out)
}

fn groundtrack_to_pydict<'py>(
    py: Python<'py>,
    gt: &groundtrack::GroundTrackTerminator,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item("lon", gt.lon.clone())?;
    out.set_item("lat", gt.lat.clone())?;
    out.set_item("subsolar_lon", gt.subsolar_lon.clone())?;
    out.set_item("subsolar_lat", gt.subsolar_lat.clone())?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (
    body_ephemeris,
    trajectory_states,
    frame_type,
    reference_body,
    sample_times_et = None,
    trajectory_times_et = None,
    frame_params = None,
    n_curve_points = 181
))]
fn transform_frame_bundle<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    trajectory_states: Option<&Bound<'py, PyList>>,
    frame_type: &str,
    reference_body: &str,
    sample_times_et: Option<PyReadonlyArray1<'py, f64>>,
    trajectory_times_et: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
    n_curve_points: usize,
) -> PyResult<Bound<'py, PyDict>> {
    let body_ephemeris_map = py_ephemeris_to_map(body_ephemeris)?;
    let trajectory_states_vec = py_states_to_vec(trajectory_states)?;
    let sample_times_vec = sample_times_et
        .map(|arr| read_vec1("sample_times_et", arr, false))
        .transpose()?;
    let trajectory_times_vec = trajectory_times_et
        .map(|arr| read_vec1("trajectory_times_et", arr, false))
        .transpose()?;
    let frame_params_map = extract_frame_params(frame_params)?;

    let spec = frames::FrameSpec::new(frame_type, reference_body, frame_params_map);
    let context = frames::FrameContext {
        body_ephemeris: body_ephemeris_map,
        trajectory_states: trajectory_states_vec,
        sample_times_et: sample_times_vec,
        trajectory_times_et: trajectory_times_vec,
    };

    let result = frames::execute_frame(py, &spec, &context, n_curve_points)?;
    let out = PyDict::new(py);
    out.set_item(
        "body_ephemeris",
        ephemeris_map_to_pydict(py, &result.body_ephemeris)?,
    )?;
    out.set_item("trajectory_states", result.trajectory_states)?;
    match result.ground_track_terminator {
        Some(gt) => out.set_item("ground_track_terminator", groundtrack_to_pydict(py, &gt)?)?,
        None => out.set_item("ground_track_terminator", py.None())?,
    }
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (body_ephemeris, reference_body, frame_type, n_times, n_curve_points = 181))]
fn compute_ground_track_terminator_native<'py>(
    py: Python<'py>,
    body_ephemeris: &Bound<'py, PyDict>,
    reference_body: &str,
    frame_type: &str,
    n_times: usize,
    n_curve_points: usize,
) -> PyResult<Option<Bound<'py, PyDict>>> {
    let body_ephemeris_map = py_ephemeris_to_map(body_ephemeris)?;
    let normalized = frames::normalize_frame_type(frame_type);
    let gt = groundtrack::compute_ground_track_terminator(
        &body_ephemeris_map,
        reference_body,
        &normalized,
        n_times,
        n_curve_points,
    );
    match gt {
        Some(v) => Ok(Some(groundtrack_to_pydict(py, &v)?)),
        None => Ok(None),
    }
}

#[pyfunction]
#[pyo3(signature = (positions_flat, ref_positions_flat, n_points, frame_type))]
fn transform_frame<'py>(
    py: Python<'py>,
    positions_flat: PyReadonlyArray1<'py, f64>,
    ref_positions_flat: PyReadonlyArray1<'py, f64>,
    n_points: usize,
    frame_type: &str,
) -> PyResult<Bound<'py, PyArray1<f64>>> {
    let pos = positions_flat.as_slice()?;
    let ref_pos = ref_positions_flat.as_slice()?;

    if pos.len() != n_points * 3 || ref_pos.len() != n_points * 3 {
        return Err(PyValueError::new_err(format!(
            "expected {} elements (n_points={} * 3), got positions={} ref={}",
            n_points * 3,
            n_points,
            pos.len(),
            ref_pos.len()
        )));
    }

    let normalized = frames::normalize_frame_type(frame_type);
    let result = match normalized.as_str() {
        frames::FRAME_SUN_INERTIAL => pos.to_vec(),
        frames::FRAME_BODY_INERTIAL => frames::body_inertial(pos, ref_pos, n_points),
        frames::FRAME_BODY_ORBITAL_ROTATING => frames::body_rotating(pos, ref_pos, n_points),
        _ => {
            return Err(PyValueError::new_err(format!(
                "unknown frame_type '{}', expected sun_inertial|body_inertial|body_orbital_rotating",
                normalized
            )));
        }
    };

    Ok(PyArray1::from_vec(py, result))
}

#[pymodule]
fn _native_integrators(_py: Python<'_>, m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(integrate_fixed, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_rk45, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_dop853, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_symplectic, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_native, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_jit, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    m.add_function(wrap_pyfunction!(validate_equations, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame_bundle, m)?)?;
    m.add_function(wrap_pyfunction!(compute_ground_track_terminator_native, m)?)?;
    Ok(())
}
