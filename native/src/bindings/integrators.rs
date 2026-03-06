use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyAny, PyList, PyModule};

use crate::bindings::common::{
    PyIntegrateReturn, call_event, call_rhs, make_native_event, pack_result, read_vec1,
    validate_callable, validate_direction, validate_event_tolerances, validate_steps,
    validate_time_array, validate_tol,
};
use crate::{integrators, polynomial};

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

    let result =
        if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                Some(&mut native_ev),
                direction,
                terminal,
                xtol,
                gtol,
            )?
        } else if let Some(ev) = event_fn {
            validate_callable("event_fn", ev)?;
            let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
            let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                Some(&mut event_obj),
                direction,
                terminal,
                xtol,
                gtol,
            )?
        } else {
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                None,
                direction,
                terminal,
                xtol,
                gtol,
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

    let result =
        if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
            integrators::rk45::integrate_rk45(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                Some(&mut native_ev),
                direction,
                terminal,
                xtol,
                gtol,
            )?
        } else if let Some(ev) = event_fn {
            validate_callable("event_fn", ev)?;
            let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
            let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
            integrators::rk45::integrate_rk45(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                Some(&mut event_obj),
                direction,
                terminal,
                xtol,
                gtol,
            )?
        } else {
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
                direction,
                terminal,
                xtol,
                gtol,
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

    let result =
        if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
            integrators::dop853::integrate_dop853(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                Some(&mut native_ev),
                direction,
                terminal,
                xtol,
                gtol,
            )?
        } else if let Some(ev) = event_fn {
            validate_callable("event_fn", ev)?;
            let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
            let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
            integrators::dop853::integrate_dop853(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                Some(&mut event_obj),
                direction,
                terminal,
                xtol,
                gtol,
            )?
        } else {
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
                direction,
                terminal,
                xtol,
                gtol,
            )?
        };

    pack_result(py, result)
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

    let result =
        if let Some(mut native_ev) = make_native_event(event_type, event_component, event_value)? {
            integrators::symplectic::integrate_symplectic_until_event(
                &y0_vec,
                &t_vec,
                &poly_sys,
                order,
                c_omega_heuristic,
                &mut native_ev,
                direction,
                xtol,
                gtol,
                terminal,
            )?
        } else if let Some(ev) = event_fn {
            validate_callable("event_fn", ev)?;
            let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
            let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
            integrators::symplectic::integrate_symplectic_until_event(
                &y0_vec,
                &t_vec,
                &poly_sys,
                order,
                c_omega_heuristic,
                &mut event_obj,
                direction,
                xtol,
                gtol,
                terminal,
            )?
        } else {
            integrators::symplectic::integrate_symplectic(
                &y0_vec,
                &t_vec,
                &poly_sys,
                order,
                c_omega_heuristic,
            )?
        };

    pack_result(py, result)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(integrate_fixed, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_rk45, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_dop853, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_symplectic, m)?)?;
    Ok(())
}
