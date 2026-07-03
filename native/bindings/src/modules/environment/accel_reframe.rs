use native_core::{
    dynamics::dynamics::perturbations::AccelDiagnostics, environment::frames::FrameService,
};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{
    modules::environment::frame_input::extract_frame_params, support::py_errors::to_py_err,
    types::runtime::context::PyContext,
};

/// Parse a Python dict into an AccelDiagnostics struct.
fn parse_accel_dict(dict: &Bound<'_, PyDict>) -> PyResult<AccelDiagnostics> {
    let sample_times: Vec<f64> = dict
        .get_item("sample_times")?
        .ok_or_else(|| pyo3::exceptions::PyKeyError::new_err("sample_times"))?
        .extract()?;
    let term_ids: Vec<String> = dict
        .get_item("term_ids")?
        .ok_or_else(|| pyo3::exceptions::PyKeyError::new_err("term_ids"))?
        .extract()?;
    let values_flat: Vec<f64> = dict
        .get_item("values_flat")?
        .ok_or_else(|| pyo3::exceptions::PyKeyError::new_err("values_flat"))?
        .extract()?;
    Ok(AccelDiagnostics {
        sample_times,
        term_ids,
        values_flat,
    })
}

/// Convert core AccelDiagnostics to typed PyO3 AccelerationDiagnostics.
fn pack_accel_result(
    diag: &AccelDiagnostics,
) -> crate::types::runtime::result::AccelerationDiagnostics {
    crate::types::runtime::result::AccelerationDiagnostics::from_core(diag.clone())
}

/// Reframe acceleration diagnostics for all trajectories to the target frame.
///
/// Rotation matrices are computed **once** from the shared frame context and
/// applied to every trajectory's diagnostics.  For LVLH the reference
/// trajectory (``reference_index``) defines the frame orientation.
///
/// Each entry in ``diagnostics_list`` is either a dict with keys
/// ``sample_times``, ``term_ids``, ``values_flat`` or ``None``.
/// Returns a list of the same length with reframed dicts (or ``None``).
#[pyfunction]
#[pyo3(signature = (
    diagnostics_list,
    frame_type,
    reference_body,
    sample_times,
    trajectory_states_list,
    trajectory_times,
    ctx,
    frame_params = None,
    reference_index = 0,
))]
#[expect(clippy::too_many_arguments)]
fn reframe_accel_diagnostics<'py>(
    py: Python<'py>,
    diagnostics_list: &Bound<'py, PyList>,
    frame_type: &str,
    reference_body: &str,
    sample_times: Vec<f64>,
    trajectory_states_list: &Bound<'py, PyList>,
    trajectory_times: Vec<f64>,
    ctx: &PyContext,
    frame_params: Option<&Bound<'py, PyDict>>,
    reference_index: usize,
) -> PyResult<Vec<Option<crate::types::runtime::result::AccelerationDiagnostics>>> {
    let ctx = ctx.inner;
    let frame_params_map = extract_frame_params(frame_params)?;

    // Parse all diagnostics up-front (GIL held).
    let parsed: Vec<Option<AccelDiagnostics>> = (0..diagnostics_list.len())
        .map(|i| {
            let item = diagnostics_list.get_item(i)?;
            if item.is_none() {
                return Ok(None);
            }
            let dict: Bound<'py, PyDict> = item.cast_into().map_err(|_| {
                pyo3::exceptions::PyTypeError::new_err(format!(
                    "diagnostics_list[{i}] must be a dict or None"
                ))
            })?;
            parse_accel_dict(&dict).map(Some)
        })
        .collect::<PyResult<_>>()?;

    // Extract the reference trajectory states (for LVLH).
    let ref_idx = reference_index.min(trajectory_states_list.len().saturating_sub(1));
    let ref_states: Option<Vec<Vec<f64>>> = if !trajectory_states_list.is_empty() {
        let item = trajectory_states_list.get_item(ref_idx)?;
        if item.is_none() {
            None
        } else {
            Some(item.extract()?)
        }
    } else {
        None
    };

    let frame_type = frame_type.to_owned();
    let reference_body = reference_body.to_owned();

    // GIL released: SPICE queries + batch reframe computation.
    let results = py
        .detach(move || {
            FrameService::reframe_accel_diagnostics(
                &ctx,
                &frame_type,
                &reference_body,
                &frame_params_map,
                &sample_times,
                &parsed,
                ref_states.as_deref(),
                Some(&trajectory_times),
            )
        })
        .map_err(to_py_err)?;

    // Pack results as typed objects.
    Ok(results
        .iter()
        .map(|r| r.as_ref().map(pack_accel_result))
        .collect())
}

/// Rotate acceleration diagnostics using a constant frame rotation.
///
/// Computes the rotation matrix from ``from_frame`` to ``to_frame`` at
/// ``epoch`` once, then applies it to every sample.  Use this for
/// fixed-orientation frame pairs such as J2000 → ECLIPJ2000.
#[pyfunction]
#[pyo3(signature = (diagnostics, from_frame, to_frame, epoch, ctx))]
fn reframe_accel_spice_constant<'py>(
    py: Python<'py>,
    diagnostics: &Bound<'py, PyDict>,
    from_frame: &str,
    to_frame: &str,
    epoch: f64,
    ctx: &PyContext,
) -> PyResult<crate::types::runtime::result::AccelerationDiagnostics> {
    let ctx = ctx.inner;
    let diag = parse_accel_dict(diagnostics)?;
    let from_frame = from_frame.to_owned();
    let to_frame = to_frame.to_owned();
    let result = py
        .detach(move || {
            FrameService::reframe_constant_accel_diagnostics(
                &ctx,
                &diag,
                &from_frame,
                &to_frame,
                epoch,
            )
        })
        .map_err(to_py_err)?;
    Ok(pack_accel_result(&result))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(reframe_accel_diagnostics, m)?)?;
    m.add_function(wrap_pyfunction!(reframe_accel_spice_constant, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn source_routes_accel_reframe_through_frame_service() {
        let source = include_str!("accel_reframe.rs");

        let frame_parse = ["Frame::", "parse"].concat();
        let build_bundle = ["build_frame_", "bundle"].concat();
        let batch_helper = ["batch_", "reframe_", "accel_", "diagnostics"].concat();
        let constant_helper = ["reframe_", "accel_", "constant"].concat();

        assert!(
            source.contains("FrameService::reframe_accel_diagnostics"),
            "binding should call the canonical frame service boundary",
        );
        assert!(
            source.contains("FrameService::reframe_constant_accel_diagnostics"),
            "constant accel reframe should call the canonical frame service boundary",
        );
        assert!(
            !source.contains(&frame_parse),
            "binding should not parse frames directly",
        );
        assert!(
            !source.contains(&build_bundle),
            "binding should not build frame bundles directly",
        );
        assert!(
            !source.contains(&batch_helper),
            "binding should not call deep accel reframe helpers directly",
        );
        assert!(
            !source.contains(&constant_helper),
            "binding should not call the constant accel helper directly",
        );
    }
}
