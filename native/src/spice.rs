use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyModule;

fn extract_mat3(obj: &Bound<'_, PyAny>) -> PyResult<[[f64; 3]; 3]> {
    let rows: Vec<Vec<f64>> = obj.extract()?;
    if rows.len() != 3 || rows.iter().any(|r| r.len() != 3) {
        return Err(PyValueError::new_err(
            "SPICE pxform expected a 3x3 matrix result",
        ));
    }
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let v = rows[i][j];
            if !v.is_finite() {
                return Err(PyValueError::new_err(
                    "SPICE pxform returned non-finite matrix entry",
                ));
            }
            out[i][j] = v;
        }
    }
    Ok(out)
}

fn extract_mat6(obj: &Bound<'_, PyAny>) -> PyResult<[[f64; 6]; 6]> {
    let rows: Vec<Vec<f64>> = obj.extract()?;
    if rows.len() != 6 || rows.iter().any(|r| r.len() != 6) {
        return Err(PyValueError::new_err(
            "SPICE sxform expected a 6x6 matrix result",
        ));
    }
    let mut out = [[0.0; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let v = rows[i][j];
            if !v.is_finite() {
                return Err(PyValueError::new_err(
                    "SPICE sxform returned non-finite matrix entry",
                ));
            }
            out[i][j] = v;
        }
    }
    Ok(out)
}

pub fn load_kernels(py: Python<'_>) -> PyResult<()> {
    // Keep behavior aligned with Python-side kernel lifecycle.
    let astro = PyModule::import(py, "leibniz.astro")?;
    astro.getattr("load_kernels")?.call0()?;
    Ok(())
}

pub fn validate_body_fixed_frame(py: Python<'_>, body_name: &str) -> PyResult<String> {
    let astro = PyModule::import(py, "leibniz.astro")?;
    astro
        .getattr("validate_body_fixed_frame")?
        .call1((body_name,))?
        .extract::<String>()
}

pub fn pxform(
    py: Python<'_>,
    from_frame: &str,
    to_frame: &str,
    et: f64,
) -> PyResult<[[f64; 3]; 3]> {
    let spiceypy = PyModule::import(py, "spiceypy")?;
    let rot = spiceypy
        .getattr("pxform")?
        .call1((from_frame, to_frame, et))?;
    extract_mat3(&rot)
}

pub fn sxform(
    py: Python<'_>,
    from_frame: &str,
    to_frame: &str,
    et: f64,
) -> PyResult<[[f64; 6]; 6]> {
    let spiceypy = PyModule::import(py, "spiceypy")?;
    let xform = spiceypy
        .getattr("sxform")?
        .call1((from_frame, to_frame, et))?;
    extract_mat6(&xform)
}
