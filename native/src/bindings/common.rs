use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::dynamics::DynamicsModel;
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegratorConfig, IntegratorMethod};
use crate::propagation;

pub(crate) use crate::bindings::py_arrays::{flat_to_pyarray2, read_opt_vec1, read_vec1, validate_time_array};
pub(crate) use crate::bindings::py_callbacks::{call_event, call_rhs, make_native_event, validate_callable};
pub(crate) use crate::bindings::py_params::extract_params;
pub(crate) use crate::bindings::py_results::{pack_result, pack_result_with_diag, PyIntegrateReturn, PyIntegrateReturnWithDiag};

pub(crate) fn validate_direction(direction: i32) -> PyResult<()> {
    propagation::validate_direction(direction).map_err(PyErr::from)
}

pub(crate) fn validate_event_tolerances(xtol: f64, gtol: f64) -> PyResult<()> {
    propagation::validate_event_tolerances(xtol, gtol).map_err(PyErr::from)
}

pub(crate) fn make_native_rhs<'a>(
    model: &'a dyn DynamicsModel,
) -> impl FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()> + 'a {
    move |t: f64, y: &[f64], out: &mut [f64]| -> LeibnizResult<()> { model.rhs(t, y, out) }
}

/// Dispatch to the correct integrator based on the method string.
///
/// Handles `"rk4"`, `"rk6"`, `"rk8"`, `"fixed"` (with explicit order),
/// `"rk45"`, and `"dop853"`.
pub(crate) fn dispatch_integrator(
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
    let method = IntegratorMethod::parse(method)
        .ok_or_else(|| PyValueError::new_err(format!("unknown method: '{method}'")))?;
    let config = IntegratorConfig {
        method,
        order,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
    };
    integrators::dispatch(
        config, rhs, y0, t_vec, false, event_fn, direction, terminal, xtol, gtol,
    )
    .map_err(PyErr::from)
}

#[cfg(test)]
mod tests {
    use super::dispatch_integrator;
    use pyo3::Python;

    fn zero_rhs(_t: f64, y: &[f64], out: &mut [f64]) -> crate::errors::LeibnizResult<()> {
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
}
