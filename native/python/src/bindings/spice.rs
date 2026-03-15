use std::path::Path;

use pyo3::prelude::*;

use crate::bindings::py_errors::to_py_err;
use native_core::spice::global_native_spice;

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
    Ok(())
}
