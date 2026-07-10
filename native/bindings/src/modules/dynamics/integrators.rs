use native_core::{
    dynamics::{
        integrators::{self, IntegratorConfig},
        propagation,
    },
    math::polynomial,
};
use numpy::PyReadonlyArray1;
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyAny, PyList, PyModule},
};

use crate::support::{
    common::{
        PyIntegrateReturn, call_event, call_rhs, make_native_event, pack_result, validate_callable,
        validate_time_array,
    },
    py_arrays::read_vec1_bounded,
    py_errors::to_py_err,
};

fn validate_direction(direction: i32) -> PyResult<()> {
    propagation::validate_direction(direction).map_err(to_py_err)
}

fn validate_event_tolerances(xtol: f64, gtol: f64) -> PyResult<()> {
    propagation::validate_event_tolerances(xtol, gtol).map_err(to_py_err)
}

fn validate_max_steps(max_steps: usize) -> PyResult<()> {
    if max_steps == 0 || max_steps > propagation::MAX_INTEGRATOR_STEPS {
        return Err(PyValueError::new_err(format!(
            "max_steps must be in 1..={}",
            propagation::MAX_INTEGRATOR_STEPS
        )));
    }
    Ok(())
}

fn preflight_integration_shape(
    method: integrators::IntegratorMethod,
    order: u8,
    dimension: usize,
    output_points: usize,
    max_steps: usize,
    has_event: bool,
) -> PyResult<()> {
    let stages = method.stages_per_step(order).map_err(to_py_err)?;
    let is_fixed_step = matches!(
        method,
        integrators::IntegratorMethod::Fixed
            | integrators::IntegratorMethod::Rk4
            | integrators::IntegratorMethod::Rk6
            | integrators::IntegratorMethod::Rk8
    );
    let effective_steps = if is_fixed_step {
        output_points.saturating_sub(1).max(1)
    } else {
        max_steps
    };
    integrators::budget::IntegrationWorkBudget
        .validate_shape(
            dimension,
            output_points,
            effective_steps,
            stages,
            has_event && !is_fixed_step,
            false,
        )
        .map_err(to_py_err)
}

#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn dispatch_integrator(
    method: &str,
    order: u8,
    rhs: &mut integrators::RhsCallback<'_>,
    y0: &[f64],
    t_vec: &[f64],
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    event_fn: Option<&mut integrators::EventFn<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<integrators::IntegrationResult> {
    let config =
        IntegratorConfig::from_method_str(method, order, rtol, atol, max_step, min_step, max_steps)
            .map_err(to_py_err)?;
    let event_options = propagation::EventOptions {
        direction,
        terminal,
        xtol,
        gtol,
    };
    integrators::dispatch(config, rhs, y0, t_vec, false, event_fn, &event_options)
        .map_err(to_py_err)
}

fn preflight_polynomial_runtime(
    jac_h: &Bound<'_, PyList>,
    clmo_h: &Bound<'_, PyList>,
) -> PyResult<()> {
    if jac_h.len() != polynomial::POLYNOMIAL_VARIABLE_COUNT {
        return Err(PyValueError::new_err(format!(
            "jac_h must contain exactly {} variable entries, got {}",
            polynomial::POLYNOMIAL_VARIABLE_COUNT,
            jac_h.len()
        )));
    }
    let degree_count = clmo_h.len();
    if degree_count == 0 || degree_count > polynomial::MAX_POLYNOMIAL_DEGREE + 1 {
        return Err(PyValueError::new_err(format!(
            "clmo_h must contain 1..={} degree blocks, got {degree_count}",
            polynomial::MAX_POLYNOMIAL_DEGREE + 1
        )));
    }

    let clmo_lengths = clmo_h
        .iter()
        .map(|values| values.len())
        .collect::<PyResult<Vec<_>>>()?;
    let mut jac_h_lengths = Vec::with_capacity(polynomial::POLYNOMIAL_VARIABLE_COUNT);
    for (var_idx, variable) in jac_h.iter().enumerate() {
        let degree_blocks = variable.cast::<PyList>().map_err(|_| {
            PyValueError::new_err(format!("jac_h[{var_idx}] must be a list of degree arrays"))
        })?;
        if degree_blocks.len() != degree_count {
            return Err(PyValueError::new_err(format!(
                "jac_h[{var_idx}] has {} degree blocks, expected {degree_count}",
                degree_blocks.len()
            )));
        }
        let mut coefficient_lengths = Vec::with_capacity(degree_count);
        for (degree, coefficients) in degree_blocks.iter().enumerate() {
            let dtype_kind: String = coefficients
                .getattr("dtype")
                .and_then(|dtype| dtype.getattr("kind"))
                .and_then(|kind| kind.extract())
                .map_err(|_| {
                    PyValueError::new_err(format!(
                        "jac_h[{var_idx}][{degree}] must be a real numpy array"
                    ))
                })?;
            if dtype_kind == "c" {
                return Err(PyValueError::new_err(format!(
                    "jac_h[{var_idx}][{degree}] must be real-valued; complex coefficients are not accepted"
                )));
            }
            coefficient_lengths.push(coefficients.len()?);
        }
        jac_h_lengths.push(coefficient_lengths);
    }

    polynomial::PolynomialSystem::validate_runtime_shape(&jac_h_lengths, &clmo_lengths)
        .map_err(to_py_err)
}

fn preflight_symplectic_shape(
    order: integrators::symplectic::SymplecticOrder,
    dimension: usize,
    output_points: usize,
    has_event: bool,
) -> PyResult<()> {
    if dimension != polynomial::POLYNOMIAL_VARIABLE_COUNT {
        return Err(PyValueError::new_err(format!(
            "y0 must have exactly {} elements (2 * 3 DOF)",
            polynomial::POLYNOMIAL_VARIABLE_COUNT
        )));
    }
    if output_points > integrators::symplectic::MAX_SYMPLECTIC_TIME_POINTS {
        return Err(PyValueError::new_err(format!(
            "symplectic time grid has {output_points} points, exceeding the supported limit of {}",
            integrators::symplectic::MAX_SYMPLECTIC_TIME_POINTS
        )));
    }
    let step_count = output_points.checked_sub(1).ok_or_else(|| {
        PyValueError::new_err("symplectic time grid must contain at least one point")
    })?;
    order.checked_stage_work(step_count).map_err(to_py_err)?;
    // The shared validator models a positive maximum-step allowance. A
    // one-point symplectic grid performs zero steps but still retains its
    // initial row, so reserve the validator's minimum allowance for that case.
    let budgeted_step_count = step_count.max(1);
    integrators::budget::IntegrationWorkBudget
        .validate_shape(
            dimension,
            output_points,
            budgeted_step_count,
            order.stages_per_step(),
            has_event,
            false,
        )
        .map_err(to_py_err)
}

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
            let values: Vec<f64> = arr_any.extract()?;
            degrees.push(values);
        }
        jac_h.push(degrees);
    }
    Ok(jac_h)
}

/// Run an integrator with event-handling boilerplate factored out.
///
/// `run` receives a mutable RHS callback and an `Option<&mut EventFn>` and
/// must call the appropriate integrator and return `LeibnizResult<IntegrationResult>`.
fn run_with_event<'py, F>(
    py: Python<'py>,
    model_dim: usize,
    event_fn: Option<&Bound<'py, PyAny>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    mut run: F,
) -> PyResult<integrators::IntegrationResult>
where
    F: FnMut(Option<&mut integrators::EventFn<'_>>) -> PyResult<integrators::IntegrationResult>,
{
    if let Some(mut native_ev) =
        make_native_event(event_type, event_component, event_value, model_dim)?
    {
        run(Some(&mut native_ev))
    } else if let Some(ev) = event_fn {
        validate_callable("event_fn", ev)?;
        let mut event_cb = |t: f64, y: &[f64]| call_event(py, ev, t, y);
        let mut event_obj = integrators::EventFn::Custom(&mut event_cb);
        run(Some(&mut event_obj))
    } else {
        run(None)
    }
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
#[pyo3(signature = (rhs, y0, t_eval, order=4, event_fn=None, event_type=None, event_component=0, event_value=0.0, direction=0, terminal=true, xtol=1e-12, gtol=1e-12))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn integrate_fixed<'py>(
    py: Python<'py>,
    rhs: &Bound<'py, PyAny>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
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

    preflight_integration_shape(
        integrators::IntegratorMethod::Fixed,
        order,
        y0.len()?,
        t_eval.len()?,
        1,
        event_fn.is_some() || event_type.is_some(),
    )?;

    let y0_vec = read_vec1_bounded(
        "y0",
        y0,
        true,
        integrators::budget::MAX_INTEGRATION_DIMENSION,
    )?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, propagation::MAX_T_EVAL_POINTS)?;
    // A one-point symplectic request returns the validated initial state and
    // performs no integration step. Multi-point requests retain the shared
    // strictly-increasing propagation-grid contract.
    if t_vec.len() > 1 {
        validate_time_array(&t_vec, "t_eval")?;
    }

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| call_rhs(py, rhs, t, y, out);

    let result = run_with_event(
        py,
        y0_vec.len(),
        event_fn,
        event_type,
        event_component,
        event_value,
        |ev| {
            dispatch_integrator(
                "fixed",
                order,
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                1.0,
                1.0,
                1.0,
                1.0,
                1,
                ev,
                direction,
                terminal,
                xtol,
                gtol,
            )
        },
    )?;

    pack_result(py, result)
}

#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn integrate_adaptive_impl<'py>(
    py: Python<'py>,
    method: &str,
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
    validate_max_steps(max_steps)?;

    let method_kind = integrators::IntegratorMethod::parse(method)
        .ok_or_else(|| PyValueError::new_err(format!("unknown method: '{method}'")))?;
    preflight_integration_shape(
        method_kind,
        0,
        y0.len()?,
        t_eval.len()?,
        max_steps,
        event_fn.is_some() || event_type.is_some(),
    )?;

    let y0_vec = read_vec1_bounded(
        "y0",
        y0,
        true,
        integrators::budget::MAX_INTEGRATION_DIMENSION,
    )?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, propagation::MAX_T_EVAL_POINTS)?;
    validate_time_array(&t_vec, "t_eval")?;

    let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| call_rhs(py, rhs, t, y, out);

    let result = run_with_event(
        py,
        y0_vec.len(),
        event_fn,
        event_type,
        event_component,
        event_value,
        |ev| {
            dispatch_integrator(
                method,
                4,
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                rtol,
                atol,
                max_step,
                min_step,
                max_steps,
                ev,
                direction,
                terminal,
                xtol,
                gtol,
            )
        },
    )?;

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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    integrate_adaptive_impl(
        py,
        "rk45",
        rhs,
        y0,
        t_eval,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        event_fn,
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
    )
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    integrate_adaptive_impl(
        py,
        "dop853",
        rhs,
        y0,
        t_eval,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        event_fn,
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
    )
}

#[pyfunction]
#[pyo3(signature = (
    jac_h,
    clmo_h,
    y0,
    t_eval,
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn integrate_symplectic<'py>(
    py: Python<'py>,
    jac_h: &Bound<'py, PyList>,
    clmo_h: &Bound<'py, PyList>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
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

    let validated_order =
        integrators::symplectic::SymplecticOrder::new(order).map_err(to_py_err)?;
    if !c_omega_heuristic.is_finite() || c_omega_heuristic <= 0.0 {
        return Err(PyValueError::new_err(
            "c_omega_heuristic must be finite and > 0",
        ));
    }

    preflight_polynomial_runtime(jac_h, clmo_h)?;
    preflight_symplectic_shape(
        validated_order,
        y0.len()?,
        t_eval.len()?,
        event_fn.is_some() || event_type.is_some(),
    )?;

    let y0_vec = read_vec1_bounded(
        "y0",
        y0,
        true,
        integrators::budget::MAX_INTEGRATION_DIMENSION,
    )?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, propagation::MAX_T_EVAL_POINTS)?;
    // A one-point symplectic request returns the validated initial state and
    // performs no integration step. Multi-point requests retain the shared
    // strictly-increasing propagation-grid contract.
    if t_vec.len() > 1 {
        validate_time_array(&t_vec, "t_eval")?;
    }

    let jac_data = extract_jac_h(jac_h)?;
    let clmo_data = extract_clmo_h(clmo_h)?;

    let poly_sys = polynomial::PolynomialSystem::new(jac_data, clmo_data).map_err(to_py_err)?;

    let result = run_with_event(
        py,
        y0_vec.len(),
        event_fn,
        event_type,
        event_component,
        event_value,
        |ev| {
            if let Some(ev) = ev {
                integrators::symplectic::integrate_symplectic_until_event(
                    &y0_vec,
                    &t_vec,
                    &poly_sys,
                    order,
                    c_omega_heuristic,
                    ev,
                    direction,
                    xtol,
                    gtol,
                    terminal,
                )
                .map_err(to_py_err)
            } else {
                integrators::symplectic::integrate_symplectic(
                    &y0_vec,
                    &t_vec,
                    &poly_sys,
                    order,
                    c_omega_heuristic,
                )
                .map_err(to_py_err)
            }
        },
    )?;

    pack_result(py, result)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(integrate_fixed, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_rk45, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_dop853, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_symplectic, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::integrators::symplectic::{
            MAX_SYMPLECTIC_ORDER, MAX_SYMPLECTIC_STAGE_WORK, SymplecticOrder,
        },
        math::polynomial,
    };
    use pyo3::Python;

    use super::{dispatch_integrator, preflight_symplectic_shape};

    fn zero_rhs(
        _t: f64,
        y: &[f64],
        out: &mut [f64],
    ) -> native_core::runtime::errors::LeibnizResult<()> {
        for (dst, src) in out.iter_mut().zip(y.iter().copied()) {
            *dst = if src.is_finite() { 0.0 } else { src };
        }
        Ok(())
    }

    #[test]
    fn dispatches_fixed_aliases_to_expected_orders() {
        let y0 = [1.0];
        let t = [0.0, 0.5, 1.0];
        for method in ["rk4", "rk6", "rk8"] {
            let mut rhs = zero_rhs;
            let result = dispatch_integrator(
                method, 4, &mut rhs, &y0, &t, 1e-9, 1e-9, 10.0, 1e-12, 100, None, 0, true, 1e-12,
                1e-12,
            )
            .expect("dispatch should succeed");
            assert_eq!(result.accepted_steps, 2);
            assert_eq!(result.times, t);
        }
    }

    #[test]
    fn fixed_requires_supported_order() {
        Python::initialize();
        let y0 = [1.0];
        let t = [0.0, 1.0];
        let mut rhs = zero_rhs;
        let err = dispatch_integrator(
            "fixed", 5, &mut rhs, &y0, &t, 1e-9, 1e-9, 10.0, 1e-12, 100, None, 0, true, 1e-12,
            1e-12,
        )
        .expect_err("invalid order should fail");
        assert!(err.to_string().contains("order must be 4, 6, or 8"));
    }

    #[test]
    fn adaptive_methods_validate_tolerances() {
        Python::initialize();
        let y0 = [1.0];
        let t = [0.0, 1.0];
        let mut rhs = zero_rhs;
        let err = dispatch_integrator(
            "rk45", 4, &mut rhs, &y0, &t, -1.0, 1e-9, 10.0, 1e-12, 100, None, 0, true, 1e-12, 1e-12,
        )
        .expect_err("invalid tolerance should fail");
        assert!(err.to_string().contains("rtol must be finite and > 0"));
    }

    #[test]
    fn unknown_method_fails_cleanly() {
        Python::initialize();
        let y0 = [1.0];
        let t = [0.0, 1.0];
        let mut rhs = zero_rhs;
        let err = dispatch_integrator(
            "bogus", 4, &mut rhs, &y0, &t, 1e-9, 1e-9, 10.0, 1e-12, 100, None, 0, true, 1e-12,
            1e-12,
        )
        .expect_err("unknown method should fail");
        assert!(err.to_string().contains("unknown method"));
    }

    #[test]
    fn symplectic_shape_and_polynomial_preflights_precede_payload_copy() {
        let source = include_str!("integrators.rs");
        let symplectic = source
            .split("fn integrate_symplectic")
            .nth(1)
            .and_then(|body| body.split("pub(crate) fn register").next())
            .expect("symplectic binding source should be present");
        let polynomial_preflight = symplectic
            .find("preflight_polynomial_runtime")
            .expect("polynomial shape preflight should be present");
        let integration_preflight = symplectic
            .find("preflight_symplectic_shape")
            .expect("integration work preflight should be present");
        let payload_copy = symplectic
            .find("read_vec1_bounded")
            .expect("state payload extraction should be present");

        assert!(polynomial_preflight < payload_copy);
        assert!(integration_preflight < payload_copy);
    }

    #[test]
    fn symplectic_preflight_accepts_order_twelve_and_rejects_limit_plus_one_work() {
        Python::initialize();
        let order = SymplecticOrder::new(MAX_SYMPLECTIC_ORDER)
            .expect("maximum supported symplectic order should validate");
        preflight_symplectic_shape(order, polynomial::POLYNOMIAL_VARIABLE_COUNT, 2, false)
            .expect("shared integration budget must accept the maximum symplectic order");

        let excessive_steps = MAX_SYMPLECTIC_STAGE_WORK / order.stages_per_step() + 1;
        let error = preflight_symplectic_shape(
            order,
            polynomial::POLYNOMIAL_VARIABLE_COUNT,
            excessive_steps + 1,
            false,
        )
        .expect_err("aggregate symplectic stage work at limit + 1 must fail");
        assert!(error.to_string().contains("recursive stages"));
    }

    #[test]
    fn symplectic_preflight_accepts_one_point_initial_state_grid() {
        Python::initialize();
        let order = SymplecticOrder::new(2).expect("minimum symplectic order should validate");

        preflight_symplectic_shape(order, polynomial::POLYNOMIAL_VARIABLE_COUNT, 1, false)
            .expect("one-point symplectic grids return the initial state without stepping");
    }
}
