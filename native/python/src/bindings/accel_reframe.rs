use native_core::{
    accel_reframe::{BatchAccelReframeRequest, batch_reframe_accel_diagnostics},
    dynamics::perturbations::AccelDiagnostics,
    spice::global_native_spice,
};
use numpy::PyArray1;
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::bindings::{
    frame_input::{parse_frame_spec, py_ephemeris_to_bundle},
    py_errors::to_py_err,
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

/// Pack an AccelDiagnostics struct back into a Python dict.
fn pack_accel_dict<'py>(py: Python<'py>, diag: &AccelDiagnostics) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item(
        "sample_times",
        PyArray1::from_vec(py, diag.sample_times.clone()),
    )?;
    d.set_item("term_ids", diag.term_ids.clone())?;
    d.set_item(
        "values_flat",
        PyArray1::from_vec(py, diag.values_flat.clone()),
    )?;
    Ok(d)
}

/// Reframe acceleration diagnostics for all trajectories to the target frame.
///
/// Follows the batch pattern from ``batch_transform_frame_bundle``: rotation
/// matrices are computed **once** from the shared frame context and applied
/// to every trajectory's diagnostics.  For LVLH the reference trajectory
/// (``reference_index``) defines the frame orientation.
///
/// Each entry in ``diagnostics_list`` is either a dict with keys
/// ``sample_times``, ``term_ids``, ``values_flat`` or ``None``.
/// Returns a list of the same length with reframed dicts (or ``None``).
#[pyfunction]
#[pyo3(signature = (
    diagnostics_list,
    frame_type,
    reference_body,
    body_ephemeris,
    sample_times,
    trajectory_states_list,
    trajectory_times,
    frame_params = None,
    reference_index = 0,
))]
fn reframe_accel_diagnostics_py<'py>(
    py: Python<'py>,
    diagnostics_list: &Bound<'py, PyList>,
    frame_type: &str,
    reference_body: &str,
    body_ephemeris: &Bound<'py, PyDict>,
    sample_times: Vec<f64>,
    trajectory_states_list: &Bound<'py, PyList>,
    trajectory_times: Vec<f64>,
    frame_params: Option<&Bound<'py, PyDict>>,
    reference_index: usize,
) -> PyResult<Bound<'py, PyList>> {
    let spec = parse_frame_spec(frame_type, reference_body, frame_params)?;
    let bundle = py_ephemeris_to_bundle(body_ephemeris)?;
    let spice = global_native_spice().map_err(to_py_err)?;

    // Parse all diagnostics up-front.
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

    let request = BatchAccelReframeRequest {
        spec: &spec,
        body_ephemeris: &bundle,
        ephemeris_times: &sample_times,
        diagnostics_list: &parsed,
        reference_states: ref_states.as_deref(),
        reference_times: Some(&trajectory_times),
    };

    let results = batch_reframe_accel_diagnostics(Some(spice), &request).map_err(to_py_err)?;

    // Pack results back to Python.
    let out = PyList::empty(py);
    for r in &results {
        match r {
            Some(diag) => out.append(pack_accel_dict(py, diag)?)?,
            None => out.append(py.None())?,
        }
    }
    Ok(out)
}

/// Rotate acceleration diagnostics using a constant SPICE frame rotation.
///
/// Computes the rotation matrix from ``from_frame`` to ``to_frame`` at
/// ``epoch`` once, then applies it to every sample.  Use this for
/// fixed-orientation frame pairs such as J2000 → ECLIPJ2000.
#[pyfunction]
fn reframe_accel_spice_constant_py<'py>(
    py: Python<'py>,
    diagnostics: &Bound<'py, PyDict>,
    from_frame: &str,
    to_frame: &str,
    epoch: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let diag = parse_accel_dict(diagnostics)?;
    let spice = global_native_spice().map_err(to_py_err)?;
    let result = native_core::accel_reframe::reframe_accel_spice_constant(
        spice, &diag, from_frame, to_frame, epoch,
    )
    .map_err(to_py_err)?;
    pack_accel_dict(py, &result)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(reframe_accel_diagnostics_py, m)?)?;
    m.add(
        "reframe_accel_diagnostics",
        m.getattr("reframe_accel_diagnostics_py")?,
    )?;
    m.add_function(wrap_pyfunction!(reframe_accel_spice_constant_py, m)?)?;
    m.add(
        "reframe_accel_spice_constant",
        m.getattr("reframe_accel_spice_constant_py")?,
    )?;
    Ok(())
}
