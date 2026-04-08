use std::path::Path;

use native_core::{
    bodies::global_body_registry,
    dynamics::{NBodyBodySpec, build_nbody_ephemeris as core_build_nbody_ephemeris},
    spice::global_native_spice,
};
use numpy::PyArray2;
use pyo3::prelude::*;

use crate::{
    bindings::py_errors::to_py_err,
    types::{
        propagation_request::NBodyModel,
        spice_result::{SpiceBodyStates, SpiceSpinAngles},
    },
};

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
/// at an array of ET times.  Returns a dict-like `SpiceBodyStates` mapping
/// body name to an ndarray(n_times, 6).
#[pyfunction]
#[pyo3(signature = (targets, times, frame = "ECLIPJ2000", abcorr = "NONE", observer = "10"))]
fn spice_body_states(
    targets: Vec<(String, String)>, // [(name, spice_id_str), ...]
    times: Vec<f64>,
    frame: &str,
    abcorr: &str,
    observer: &str,
) -> PyResult<SpiceBodyStates> {
    let spice = global_native_spice().map_err(to_py_err)?;
    let n_times = times.len();

    let mut names = Vec::with_capacity(targets.len());
    let mut all_rows = Vec::with_capacity(targets.len());

    for (name, target_id) in &targets {
        let rows: Vec<Vec<f64>> = if target_id == observer {
            vec![vec![0.0; 6]; n_times]
        } else {
            let states = spice
                .spkezr_batch(target_id, &times, frame, abcorr, observer)
                .map_err(to_py_err)?;
            states.into_iter().map(|s| s.to_vec()).collect()
        };
        names.push(name.clone());
        all_rows.push(rows);
    }

    Ok(SpiceBodyStates {
        names,
        rows: all_rows,
    })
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

/// Compute SPICE-exact visual spin angles for bodies at a given epoch.
///
/// For each body, fetches the ECLIPJ2000->IAU body-fixed rotation via SPICE
/// and extracts the angle matching the frontend `orientBodyQuaternion` theta.
/// Bodies without PCK coverage are silently skipped.
///
/// Returns a dict-like `SpiceSpinAngles` mapping body name to theta (radians).
#[pyfunction]
fn spice_body_spin_angles(body_names: Vec<String>, epoch_et: f64) -> PyResult<SpiceSpinAngles> {
    use native_core::{frames::spin_angle_from_pxform, spice::SpiceBackend};

    let spice = global_native_spice().map_err(to_py_err)?;

    let mut names = Vec::new();
    let mut angles = Vec::new();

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
        names.push(name.clone());
        angles.push(spin_angle_from_pxform(&rot));
    }

    Ok(SpiceSpinAngles { names, angles })
}

/// Build pre-sampled N-body ephemeris data from SPICE.
///
/// Queries SPICE for body positions over the propagation window and returns
/// an `NBodyModel` ready for use in N-body dynamics propagation.
///
/// Body names are resolved to SPICE IDs and gravitational parameters via the
/// global `BodyRegistry`. Python no longer needs to look these up.
#[pyfunction]
#[pyo3(signature = (body_names, central_body, epoch_et, t0, t1, min_samples=256, max_samples=8192, samples_per_day=1.0))]
#[expect(clippy::too_many_arguments)]
fn build_nbody_ephemeris(
    body_names: Vec<String>,
    central_body: &str,
    epoch_et: f64,
    t0: f64,
    t1: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
) -> PyResult<NBodyModel> {
    let registry = global_body_registry();
    let body_specs: Vec<NBodyBodySpec> = body_names
        .into_iter()
        .map(|name| {
            let body = registry.get(&name).ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err(format!(
                    "Unknown body '{name}' — not found in body registry"
                ))
            })?;
            Ok(NBodyBodySpec {
                spice_id: body.naif_id.to_string(),
                mu: body.mu_km3_s2,
                name,
            })
        })
        .collect::<PyResult<Vec<_>>>()?;

    let spice = global_native_spice().map_err(to_py_err)?;

    let data = core_build_nbody_ephemeris(
        spice,
        &body_specs,
        central_body,
        epoch_et,
        t0,
        t1,
        min_samples,
        max_samples,
        samples_per_day,
    )
    .map_err(to_py_err)?;

    Ok(NBodyModel {
        central_mu: data.central_mu,
        third_body_mus: data.third_body_mus,
        third_body_positions_flat: data.third_body_positions_flat,
        sample_times: data.sample_times_rel,
        n_third_bodies: data.n_third_bodies,
        all_positions_flat: Some(data.all_positions_flat),
        all_n_bodies: Some(data.all_n_bodies),
        sun_body_index: data.sun_body_index,
        central_body_index: data.central_body_index,
    })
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
    m.add_function(pyo3::wrap_pyfunction!(spice_pxform_batch, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(spice_body_spin_angles, m)?)?;
    m.add_function(pyo3::wrap_pyfunction!(build_nbody_ephemeris, m)?)?;
    Ok(())
}
