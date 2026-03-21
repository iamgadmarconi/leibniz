use native_core::{dynamics::DynamicsModel, errors::LeibnizResult};

pub(crate) use crate::bindings::{
    py_arrays::{flat_to_pyarray2, read_opt_vec1, read_vec1, validate_time_array},
    py_callbacks::{call_event, call_rhs, make_native_event, validate_callable},
    py_errors::to_py_err,
    py_params::extract_params,
    py_results::{
        PyIntegrateReturn, PyIntegrateReturnWithDiag, pack_result, pack_result_with_diag,
    },
};

pub(crate) fn make_native_rhs<'a>(
    model: &'a dyn DynamicsModel,
) -> impl FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()> + 'a {
    move |t: f64, y: &[f64], out: &mut [f64]| -> LeibnizResult<()> { model.rhs(t, y, out) }
}
