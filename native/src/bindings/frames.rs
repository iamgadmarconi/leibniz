use std::collections::{HashMap, HashSet};

use numpy::ndarray::{Array2, Array3};
use numpy::{
    IntoPyArray, PyArray1, PyArray2, PyArray3, PyReadonlyArray1, PyReadonlyArray2, PyReadonlyArray3,
};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::bindings::common::read_opt_vec1;
use crate::bindings::spice::PySpiceBackend;
use crate::frames;

const MAX_FRAME_TIME_SAMPLES: usize = 250_000;
const MAX_FRAME_TRAJECTORY_STATES: usize = 250_000;
const MAX_GROUND_TRACK_TIMES: usize = 250_000;
const MAX_GROUND_TRACK_CURVE_POINTS: usize = 721;

fn validate_len_limit(label: &str, len: usize, max: usize) -> PyResult<()> {
    if len > max {
        return Err(PyValueError::new_err(format!(
            "{label} length {} exceeds the supported limit of {}",
            len, max
        )));
    }
    Ok(())
}

fn validate_curve_points(n_curve_points: usize) -> PyResult<()> {
    if !(2..=MAX_GROUND_TRACK_CURVE_POINTS).contains(&n_curve_points) {
        return Err(PyValueError::new_err(format!(
            "n_curve_points must be in 2..={MAX_GROUND_TRACK_CURVE_POINTS}"
        )));
    }
    Ok(())
}

fn extract_frame_params(
    dict: Option<&Bound<'_, PyDict>>,
) -> PyResult<HashMap<String, frames::FrameParamValue>> {
    let mut out = HashMap::new();
    let Some(d) = dict else {
        return Ok(out);
    };
    for (k, v) in d.iter() {
        let key: String = k.extract()?;
        let val = if let Ok(b) = v.extract::<bool>() {
            frames::FrameParamValue::Bool(b)
        } else if let Ok(i) = v.extract::<i64>() {
            frames::FrameParamValue::Int(i)
        } else if let Ok(f) = v.extract::<f64>() {
            frames::FrameParamValue::Float(f)
        } else if let Ok(s) = v.extract::<String>() {
            frames::FrameParamValue::String(s)
        } else {
            return Err(PyValueError::new_err(format!(
                "frame_params['{key}'] must be bool|int|float|string"
            )));
        };
        out.insert(key, val);
    }
    Ok(out)
}

#[pyclass]
pub(crate) struct NativeFrameBundle {
    body_ephemeris: frames::FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times_et: Option<Vec<f64>>,
    trajectory_times_et: Option<Vec<f64>>,
}

fn validate_body_names(body_names: &[String]) -> PyResult<()> {
    let mut seen = HashSet::with_capacity(body_names.len());
    for (idx, name) in body_names.iter().enumerate() {
        let normalized = name.trim().to_ascii_lowercase();
        if normalized.is_empty() {
            return Err(PyValueError::new_err(format!(
                "body_names[{idx}] must be a non-empty string"
            )));
        }
        if !seen.insert(normalized) {
            return Err(PyValueError::new_err(format!(
                "body_names[{idx}] duplicates an earlier body name"
            )));
        }
    }
    Ok(())
}

fn array_ephemeris_to_bundle(
    body_names: &[String],
    body_ephemeris: PyReadonlyArray3<'_, f64>,
) -> PyResult<frames::FrameBundle> {
    validate_body_names(body_names)?;
    let arr = body_ephemeris.as_array();
    let shape = arr.shape();
    if shape[0] != body_names.len() {
        return Err(PyValueError::new_err(format!(
            "body_ephemeris first dimension {} does not match body_names length {}",
            shape[0],
            body_names.len()
        )));
    }
    if shape[2] != 3 {
        return Err(PyValueError::new_err(format!(
            "body_ephemeris last dimension must be 3, got {}",
            shape[2]
        )));
    }

    let n_times = shape[1];
    validate_len_limit("body_ephemeris time axis", n_times, MAX_FRAME_TIME_SAMPLES)?;
    let mut out = Vec::with_capacity(body_names.len());
    for (body_idx, name) in body_names.iter().enumerate() {
        let mut positions = Vec::with_capacity(n_times);
        for time_idx in 0..n_times {
            let x = arr[[body_idx, time_idx, 0]];
            let y = arr[[body_idx, time_idx, 1]];
            let z = arr[[body_idx, time_idx, 2]];
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "body_ephemeris[{body_idx}, {time_idx}, :] contains non-finite values"
                )));
            }
            positions.push([x, y, z]);
        }
        out.push(frames::FrameBody {
            name: name.clone(),
            positions,
        });
    }
    frames::FrameBundle::new(out).map_err(PyErr::from)
}

fn array_states_to_vec(
    states: Option<PyReadonlyArray2<'_, f64>>,
) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(states) = states else {
        return Ok(None);
    };
    let arr = states.as_array();
    let shape = arr.shape();
    validate_len_limit(
        "trajectory_states rows",
        shape[0],
        MAX_FRAME_TRAJECTORY_STATES,
    )?;
    let mut out = Vec::with_capacity(shape[0]);
    for row_idx in 0..shape[0] {
        let mut row = Vec::with_capacity(shape[1]);
        for col_idx in 0..shape[1] {
            let value = arr[[row_idx, col_idx]];
            if !value.is_finite() {
                return Err(PyValueError::new_err(format!(
                    "trajectory_states[{row_idx}, {col_idx}] must be finite"
                )));
            }
            row.push(value);
        }
        out.push(row);
    }
    Ok(Some(out))
}

fn py_ephemeris_to_bundle(
    dict: &Bound<'_, PyDict>,
) -> PyResult<frames::FrameBundle> {
    let mut out = Vec::with_capacity(dict.len());
    for (k, v) in dict.iter() {
        let key: String = k.extract()?;
        let positions: Vec<Vec<f64>> = v.extract()?;
        validate_len_limit("body_ephemeris time axis", positions.len(), MAX_FRAME_TIME_SAMPLES)?;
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
        out.push(frames::FrameBody {
            name: key,
            positions: body,
        });
    }
    frames::FrameBundle::new(out).map_err(PyErr::from)
}

fn py_states_to_vec(states: Option<&Bound<'_, PyList>>) -> PyResult<Option<Vec<Vec<f64>>>> {
    let Some(list) = states else {
        return Ok(None);
    };
    let rows: Vec<Vec<f64>> = list.extract()?;
    validate_len_limit(
        "trajectory_states rows",
        rows.len(),
        MAX_FRAME_TRAJECTORY_STATES,
    )?;
    if rows.iter().flatten().any(|v| !v.is_finite()) {
        return Err(PyValueError::new_err(
            "trajectory_states must contain only finite values",
        ));
    }
    Ok(Some(rows))
}

fn rows_to_pyarray2<'py>(
    py: Python<'py>,
    rows: &[Vec<f64>],
    label: &str,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let n_rows = rows.len();
    let n_cols = rows.first().map_or(0, Vec::len);
    if rows.iter().any(|row| row.len() != n_cols) {
        return Err(PyValueError::new_err(format!(
            "{label} must be a rectangular 2D array"
        )));
    }
    let mut flat = Vec::with_capacity(n_rows * n_cols);
    for row in rows {
        flat.extend_from_slice(row);
    }
    let arr = Array2::from_shape_vec((n_rows, n_cols), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok(arr.into_pyarray(py))
}

fn ephemeris_bundle_to_pyarray3<'py>(
    py: Python<'py>,
    body_ephemeris: &frames::FrameBundle,
) -> PyResult<(Vec<String>, Bound<'py, PyArray3<f64>>)> {
    let body_names = body_ephemeris.body_names();
    let n_bodies = body_names.len();
    let n_times = if let Some(first_name) = body_names.first() {
        body_ephemeris
            .body_positions(first_name)
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "transformed ephemeris is missing body '{}'",
                    first_name
                ))
            })?
            .len()
    } else {
        0
    };

    let mut flat = Vec::with_capacity(n_bodies * n_times * 3);
    for name in &body_names {
        let positions = body_ephemeris.body_positions(name).ok_or_else(|| {
            PyValueError::new_err(format!("transformed ephemeris is missing body '{}'", name))
        })?;
        if positions.len() != n_times {
            return Err(PyValueError::new_err(format!(
                "transformed ephemeris body '{}' length {} does not match expected {}",
                name,
                positions.len(),
                n_times
            )));
        }
        for position in positions {
            flat.extend_from_slice(position);
        }
    }

    let arr = Array3::from_shape_vec((n_bodies, n_times, 3), flat)
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok((body_names, arr.into_pyarray(py)))
}

fn groundtrack_to_pydict<'py>(
    py: Python<'py>,
    gt: &crate::frames::groundtrack::GroundTrackTerminator,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item("lon", gt.lon.clone())?;
    out.set_item("lat", gt.lat.clone())?;
    out.set_item("subsolar_lon", gt.subsolar_lon.clone())?;
    out.set_item("subsolar_lat", gt.subsolar_lat.clone())?;
    Ok(out)
}

fn groundtrack_to_pydict_arrays<'py>(
    py: Python<'py>,
    gt: &crate::frames::groundtrack::GroundTrackTerminator,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    out.set_item(
        "lon",
        rows_to_pyarray2(py, &gt.lon, "ground_track_terminator['lon']")?,
    )?;
    out.set_item(
        "lat",
        rows_to_pyarray2(py, &gt.lat, "ground_track_terminator['lat']")?,
    )?;
    out.set_item(
        "subsolar_lon",
        PyArray1::from_vec(py, gt.subsolar_lon.clone()),
    )?;
    out.set_item(
        "subsolar_lat",
        PyArray1::from_vec(py, gt.subsolar_lat.clone()),
    )?;
    Ok(out)
}

fn pack_frame_result_arrays<'py>(
    py: Python<'py>,
    result: frames::FrameResult,
) -> PyResult<Bound<'py, PyDict>> {
    let (body_names, body_ephemeris) = ephemeris_bundle_to_pyarray3(py, &result.body_ephemeris)?;
    let out = PyDict::new(py);
    out.set_item("body_names", body_names)?;
    out.set_item("body_ephemeris", body_ephemeris)?;

    match result.trajectory_states.as_ref() {
        Some(states) => out.set_item(
            "trajectory_states",
            rows_to_pyarray2(py, states, "trajectory_states")?,
        )?,
        None => out.set_item("trajectory_states", py.None())?,
    }
    match result.ground_track_terminator.as_ref() {
        Some(gt) => out.set_item(
            "ground_track_terminator",
            groundtrack_to_pydict_arrays(py, gt)?,
        )?,
        None => out.set_item("ground_track_terminator", py.None())?,
    }

    Ok(out)
}

fn execute_python_frame(
    py: Python<'_>,
    spec: &frames::FrameSpec,
    context: &frames::FrameContext<'_>,
    n_curve_points: usize,
) -> PyResult<frames::FrameResult> {
    validate_curve_points(n_curve_points)?;
    let spice_backend = PySpiceBackend::new(py).map_err(PyErr::from)?;
    frames::execute_frame(Some(&spice_backend), spec, context, n_curve_points).map_err(PyErr::from)
}

impl NativeFrameBundle {
    fn from_parts(
        body_ephemeris: frames::FrameBundle,
        trajectory_states: Option<Vec<Vec<f64>>>,
        sample_times_et: Option<Vec<f64>>,
        trajectory_times_et: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        let bundle_body_names = body_ephemeris.body_names();
        let n_times = bundle_body_names
            .first()
            .and_then(|name| body_ephemeris.body_positions(name))
            .map_or(0, |positions| positions.len());
        validate_len_limit("sample_times_et", n_times, MAX_FRAME_TIME_SAMPLES)?;
        if let Some(sample_times) = sample_times_et.as_ref() {
            if sample_times.len() != n_times {
                return Err(PyValueError::new_err(format!(
                    "sample_times_et length {} does not match ephemeris length {}",
                    sample_times.len(),
                    n_times
                )));
            }
        }
        if let (Some(states), Some(traj_times)) = (trajectory_states.as_ref(), trajectory_times_et.as_ref()) {
            validate_len_limit(
                "trajectory_times_et",
                traj_times.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
            if traj_times.len() != states.len() {
                return Err(PyValueError::new_err(format!(
                    "trajectory_times_et length {} does not match trajectory_states length {}",
                    traj_times.len(),
                    states.len()
                )));
            }
        }

        Ok(Self {
            body_ephemeris,
            trajectory_states,
            sample_times_et,
            trajectory_times_et,
        })
    }

    fn from_arrays(
        body_names: Vec<String>,
        body_ephemeris: PyReadonlyArray3<'_, f64>,
        trajectory_states: Option<PyReadonlyArray2<'_, f64>>,
        sample_times_et: Option<PyReadonlyArray1<'_, f64>>,
        trajectory_times_et: Option<PyReadonlyArray1<'_, f64>>,
    ) -> PyResult<Self> {
        let body_ephemeris_bundle = array_ephemeris_to_bundle(&body_names, body_ephemeris)?;
        let trajectory_states_vec = array_states_to_vec(trajectory_states)?;
        let sample_times_vec = read_opt_vec1("sample_times_et", sample_times_et)?;
        let trajectory_times_vec = read_opt_vec1("trajectory_times_et", trajectory_times_et)?;
        Self::from_parts(
            body_ephemeris_bundle,
            trajectory_states_vec,
            sample_times_vec,
            trajectory_times_vec,
        )
    }

    fn as_context(&self) -> frames::FrameContext<'_> {
        frames::FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory_states: self.trajectory_states.as_deref(),
            sample_times_et: self.sample_times_et.as_deref(),
            trajectory_times_et: self.trajectory_times_et.as_deref(),
        }
    }

    fn transform_array_dict<'py>(
        &self,
        py: Python<'py>,
        frame_type: &str,
        reference_body: &str,
        frame_params: Option<&Bound<'py, PyDict>>,
        n_curve_points: usize,
    ) -> PyResult<Bound<'py, PyDict>> {
        let frame_params_map = extract_frame_params(frame_params)?;
        let spec = frames::FrameSpec::parse(frame_type, reference_body, frame_params_map)?;
        let context = self.as_context();
        let result = execute_python_frame(py, &spec, &context, n_curve_points)?;
        pack_frame_result_arrays(py, result)
    }
}

#[pymethods]
impl NativeFrameBundle {
    #[new]
    #[pyo3(signature = (
        body_names,
        body_ephemeris,
        trajectory_states = None,
        sample_times_et = None,
        trajectory_times_et = None
    ))]
    fn new(
        body_names: Vec<String>,
        body_ephemeris: PyReadonlyArray3<'_, f64>,
        trajectory_states: Option<PyReadonlyArray2<'_, f64>>,
        sample_times_et: Option<PyReadonlyArray1<'_, f64>>,
        trajectory_times_et: Option<PyReadonlyArray1<'_, f64>>,
    ) -> PyResult<Self> {
        Self::from_arrays(
            body_names,
            body_ephemeris,
            trajectory_states,
            sample_times_et,
            trajectory_times_et,
        )
    }

    #[getter]
    fn body_names(&self) -> Vec<String> {
        self.body_ephemeris.body_names()
    }

    #[pyo3(signature = (frame_type, reference_body, frame_params = None, n_curve_points = 181))]
    fn transform<'py>(
        &self,
        py: Python<'py>,
        frame_type: &str,
        reference_body: &str,
        frame_params: Option<&Bound<'py, PyDict>>,
        n_curve_points: usize,
    ) -> PyResult<Bound<'py, PyDict>> {
        self.transform_array_dict(py, frame_type, reference_body, frame_params, n_curve_points)
    }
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
    let bundle = NativeFrameBundle::from_parts(
        py_ephemeris_to_bundle(body_ephemeris)?,
        py_states_to_vec(trajectory_states)?,
        read_opt_vec1("sample_times_et", sample_times_et)?,
        read_opt_vec1("trajectory_times_et", trajectory_times_et)?,
    )?;
    let frame_params_map = extract_frame_params(frame_params)?;

    let spec = frames::FrameSpec::parse(frame_type, reference_body, frame_params_map)?;
    let context = bundle.as_context();
    let result = execute_python_frame(py, &spec, &context, n_curve_points)?;
    pack_frame_result_arrays(py, result)
}

#[pyfunction]
#[pyo3(signature = (
    body_names,
    body_ephemeris,
    frame_type,
    reference_body,
    trajectory_states = None,
    sample_times_et = None,
    trajectory_times_et = None,
    frame_params = None,
    n_curve_points = 181
))]
fn transform_frame_bundle_arrays<'py>(
    py: Python<'py>,
    body_names: Vec<String>,
    body_ephemeris: PyReadonlyArray3<'py, f64>,
    frame_type: &str,
    reference_body: &str,
    trajectory_states: Option<PyReadonlyArray2<'py, f64>>,
    sample_times_et: Option<PyReadonlyArray1<'py, f64>>,
    trajectory_times_et: Option<PyReadonlyArray1<'py, f64>>,
    frame_params: Option<&Bound<'py, PyDict>>,
    n_curve_points: usize,
) -> PyResult<Bound<'py, PyDict>> {
    let bundle = NativeFrameBundle::from_arrays(
        body_names,
        body_ephemeris,
        trajectory_states,
        sample_times_et,
        trajectory_times_et,
    )?;
    bundle.transform_array_dict(py, frame_type, reference_body, frame_params, n_curve_points)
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
    validate_len_limit("ground-track n_times", n_times, MAX_GROUND_TRACK_TIMES)?;
    validate_curve_points(n_curve_points)?;
    let body_ephemeris_bundle = py_ephemeris_to_bundle(body_ephemeris)?;
    let spec = frames::FrameSpec::parse(frame_type, reference_body, HashMap::new())?;
    let gt = crate::frames::groundtrack::compute_ground_track_terminator(
        &body_ephemeris_bundle,
        &spec,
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

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(transform_frame, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame_bundle, m)?)?;
    m.add_function(wrap_pyfunction!(transform_frame_bundle_arrays, m)?)?;
    m.add_function(wrap_pyfunction!(compute_ground_track_terminator_native, m)?)?;
    m.add_class::<NativeFrameBundle>()?;
    Ok(())
}
