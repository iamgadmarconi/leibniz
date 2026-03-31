use std::path::Path;

use native_core::spice::global_native_spice;
use numpy::PyArray2;
use pyo3::{prelude::*, types::PyDict};

use crate::bindings::py_errors::to_py_err;

#[pyfunction]
fn init_spice_backend(dll_path: &str) -> PyResult<()> {
    let path = Path::new(dll_path);
    native_core::spice::init_native_spice(path).map_err(to_py_err)
}

#[pyfunction]
fn spice_furnsh(path: &str) -> PyResult<()> {
    global_native_spice()
        .map_err(to_py_err)?
        .furnsh(path)
        .map_err(to_py_err)
}

#[pyfunction]
fn spice_utc2et(utcstr: &str) -> PyResult<f64> {
    global_native_spice()
        .map_err(to_py_err)?
        .utc2et(utcstr)
        .map_err(to_py_err)
}

#[pyfunction]
#[pyo3(signature = (et, fmt = "ISOC", prec = 3))]
fn spice_et2utc(et: f64, fmt: &str, prec: i32) -> PyResult<String> {
    global_native_spice()
        .map_err(to_py_err)?
        .et2utc(et, fmt, prec)
        .map_err(to_py_err)
}

#[pyfunction]
#[pyo3(signature = (target, et, frame = "ECLIPJ2000", abcorr = "NONE", observer = "10"))]
fn spice_spkezr(
    target: &str,
    et: f64,
    frame: &str,
    abcorr: &str,
    observer: &str,
) -> PyResult<([f64; 6], f64)> {
    global_native_spice()
        .map_err(to_py_err)?
        .spkezr(target, et, frame, abcorr, observer)
        .map_err(to_py_err)
}

#[pyfunction]
#[pyo3(signature = (target, et, frame = "ECLIPJ2000", abcorr = "NONE", observer = "10"))]
fn spice_spkpos(
    target: &str,
    et: f64,
    frame: &str,
    abcorr: &str,
    observer: &str,
) -> PyResult<([f64; 3], f64)> {
    global_native_spice()
        .map_err(to_py_err)?
        .spkpos(target, et, frame, abcorr, observer)
        .map_err(to_py_err)
}

#[pyfunction]
fn spice_namfrm(name: &str) -> PyResult<i32> {
    global_native_spice()
        .map_err(to_py_err)?
        .namfrm_code(name)
        .map_err(to_py_err)
}

#[pyfunction]
fn spice_pxform(from_frame: &str, to_frame: &str, et: f64) -> PyResult<[[f64; 3]; 3]> {
    let spice = global_native_spice().map_err(to_py_err)?;
    use native_core::spice::SpiceBackend;
    spice.pxform(from_frame, to_frame, et).map_err(to_py_err)
}

#[pyfunction]
fn spice_spkcov(kernel_paths: Vec<String>, spice_id: i32) -> PyResult<Vec<(f64, f64)>> {
    global_native_spice()
        .map_err(to_py_err)?
        .spk_coverage(&kernel_paths, spice_id)
        .map_err(to_py_err)
}

/// Batch-compute full [x,y,z,vx,vy,vz] states for multiple SPICE targets
/// at an array of ET times.  Returns ``{name: ndarray(n_times, 6)}``.
#[pyfunction]
#[pyo3(signature = (targets, times, frame = "ECLIPJ2000", abcorr = "NONE", observer = "10"))]
fn spice_body_states<'py>(
    py: Python<'py>,
    targets: Vec<(String, String)>, // [(name, spice_id_str), ...]
    times: Vec<f64>,
    frame: &str,
    abcorr: &str,
    observer: &str,
) -> PyResult<Bound<'py, PyDict>> {
    let spice = global_native_spice().map_err(to_py_err)?;
    let n_times = times.len();
    let out = PyDict::new(py);

    for (name, target_id) in &targets {
        if target_id == observer {
            let zeros: Vec<Vec<f64>> = vec![vec![0.0; 6]; n_times];
            let arr = PyArray2::from_vec2(py, &zeros)
                .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
            out.set_item(name, arr)?;
            continue;
        }
        let states = spice
            .spkezr_batch(&target_id, &times, frame, abcorr, observer)
            .map_err(to_py_err)?;
        let rows: Vec<Vec<f64>> = states.into_iter().map(|s| s.to_vec()).collect();
        let arr = PyArray2::from_vec2(py, &rows)
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
        out.set_item(name, arr)?;
    }

    Ok(out)
}

/// Rotate body-centered states and offset to heliocentric using SPICE.
///
/// `input_frame`: frame the states are currently in (e.g. "J2000").
/// `output_frame`: frame for the SPICE lookup and final output (e.g. "ECLIPJ2000").
/// States are rotated if frames differ, then the central body's position is added.
#[pyfunction]
#[pyo3(signature = (states, times, central_body, input_frame = "ECLIPJ2000", output_frame = "ECLIPJ2000"))]
fn spice_offset_to_heliocentric<'py>(
    py: Python<'py>,
    states: Vec<Vec<f64>>,
    times: Vec<f64>,
    central_body: &str,
    input_frame: &str,
    output_frame: &str,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let spice = global_native_spice().map_err(to_py_err)?;
    let fixed: Vec<[f64; 6]> = states
        .iter()
        .map(|s| {
            let mut a = [0.0; 6];
            for (i, v) in s.iter().take(6).enumerate() {
                a[i] = *v;
            }
            a
        })
        .collect();
    let result = spice
        .offset_to_heliocentric(&fixed, &times, central_body, input_frame, output_frame)
        .map_err(to_py_err)?;
    let rows: Vec<Vec<f64>> = result.into_iter().map(|s| s.to_vec()).collect();
    PyArray2::from_vec2(py, &rows)
        .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
}

/// Rotate state vectors from one SPICE frame to another.
#[pyfunction]
fn spice_rotate_states<'py>(
    py: Python<'py>,
    states: Vec<Vec<f64>>,
    from_frame: &str,
    to_frame: &str,
    et: f64,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let spice = global_native_spice().map_err(to_py_err)?;
    let fixed: Vec<[f64; 6]> = states
        .iter()
        .map(|s| {
            let mut a = [0.0; 6];
            for (i, v) in s.iter().take(6).enumerate() {
                a[i] = *v;
            }
            a
        })
        .collect();
    let result = spice
        .rotate_states(&fixed, from_frame, to_frame, et)
        .map_err(to_py_err)?;
    let rows: Vec<Vec<f64>> = result.into_iter().map(|s| s.to_vec()).collect();
    PyArray2::from_vec2(py, &rows)
        .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
}

/// Rotate a single state vector from one SPICE frame to another.
#[pyfunction]
fn spice_rotate_state(
    state: Vec<f64>,
    from_frame: &str,
    to_frame: &str,
    et: f64,
) -> PyResult<Vec<f64>> {
    let spice = global_native_spice().map_err(to_py_err)?;
    let mut a = [0.0; 6];
    for (i, v) in state.iter().take(6).enumerate() {
        a[i] = *v;
    }
    let result = spice
        .rotate_state(&a, from_frame, to_frame, et)
        .map_err(to_py_err)?;
    Ok(result.to_vec())
}

/// Batch-compute frame transformation matrices at an array of ET times.
/// Returns a list of 3×3 rotation matrices, one per time.
#[pyfunction]
fn spice_pxform_batch(
    from_frame: &str,
    to_frame: &str,
    times: Vec<f64>,
) -> PyResult<Vec<[[f64; 3]; 3]>> {
    let spice = global_native_spice().map_err(to_py_err)?;
    use native_core::spice::SpiceBackend;
    spice
        .pxform_batch(from_frame, to_frame, &times)
        .map_err(to_py_err)
}

/// Offset CR3BP barycentric-inertial trajectory to heliocentric using SPICE.
#[pyfunction]
#[pyo3(signature = (states, times, primary, secondary, mu, frame = "ECLIPJ2000"))]
fn spice_offset_cr3bp_to_heliocentric<'py>(
    py: Python<'py>,
    states: Vec<Vec<f64>>,
    times: Vec<f64>,
    primary: &str,
    secondary: &str,
    mu: f64,
    frame: &str,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let spice = global_native_spice().map_err(to_py_err)?;
    let fixed: Vec<[f64; 6]> = states
        .iter()
        .map(|s| {
            let mut a = [0.0; 6];
            for (i, v) in s.iter().take(6).enumerate() {
                a[i] = *v;
            }
            a
        })
        .collect();
    let result = spice
        .offset_cr3bp_to_heliocentric(&fixed, &times, primary, secondary, mu, frame)
        .map_err(to_py_err)?;
    let rows: Vec<Vec<f64>> = result.into_iter().map(|s| s.to_vec()).collect();
    PyArray2::from_vec2(py, &rows)
        .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
}

/// Compute SPICE-exact visual spin angles for bodies at a given epoch.
///
/// For each body, fetches the ECLIPJ2000→IAU body-fixed rotation via SPICE
/// and extracts the angle matching the frontend `orientBodyQuaternion` theta.
/// Bodies without PCK coverage are silently skipped.
///
/// Returns a dict `{body_name: theta_radians}`.
#[pyfunction]
fn spice_body_spin_angles(
    py: Python<'_>,
    body_names: Vec<String>,
    epoch_et: f64,
) -> PyResult<Bound<'_, PyDict>> {
    use native_core::{frames::spin_angle_from_pxform, spice::SpiceBackend};

    let spice = global_native_spice().map_err(to_py_err)?;
    let result = PyDict::new(py);

    for name in &body_names {
        let frame = format!("IAU_{}", name.to_uppercase());
        // validate + pxform in one shot; skip bodies without coverage
        let rot = match spice.validate_body_fixed_frame(name) {
            Ok(validated) => match spice.pxform("ECLIPJ2000", &validated, epoch_et) {
                Ok(r) => r,
                Err(_) => continue,
            },
            Err(_) => match spice.pxform("ECLIPJ2000", &frame, epoch_et) {
                Ok(r) => r,
                Err(_) => continue,
            },
        };
        result.set_item(name, spin_angle_from_pxform(&rot))?;
    }
    Ok(result)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(pyo3::wrap_pyfunction!(init_spice_backend, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_furnsh, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_utc2et, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_et2utc, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_spkezr, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_spkpos, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_namfrm, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_pxform, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_spkcov, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_body_states, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_offset_to_heliocentric, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_rotate_states, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_rotate_state, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(
        spice_offset_cr3bp_to_heliocentric,
        m
    )?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_pxform_batch, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_body_spin_angles, m)?)?;
    Ok(())
}
