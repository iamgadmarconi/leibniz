use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyModule;

use crate::errors::{LeibnizError, LeibnizResult};
use super::SpiceBackend;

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

pub struct PySpiceBackend<'py>(pub Python<'py>);

impl SpiceBackend for PySpiceBackend<'_> {
    fn load_kernels(&self) -> LeibnizResult<()> {
        let py = self.0;
        let astro = PyModule::import(py, "leibniz.astro")
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        astro
            .getattr("load_kernels")
            .map_err(|e| LeibnizError::External(Box::new(e)))?
            .call0()
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        let py = self.0;
        let astro = PyModule::import(py, "leibniz.astro")
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        astro
            .getattr("validate_body_fixed_frame")
            .map_err(|e| LeibnizError::External(Box::new(e)))?
            .call1((body_name,))
            .map_err(|e| LeibnizError::External(Box::new(e)))?
            .extract::<String>()
            .map_err(|e| LeibnizError::External(Box::new(e)))
    }

    fn pxform(
        &self,
        from_frame: &str,
        to_frame: &str,
        et: f64,
    ) -> LeibnizResult<[[f64; 3]; 3]> {
        let py = self.0;
        let spiceypy = PyModule::import(py, "spiceypy")
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        let rot = spiceypy
            .getattr("pxform")
            .map_err(|e| LeibnizError::External(Box::new(e)))?
            .call1((from_frame, to_frame, et))
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        extract_mat3(&rot).map_err(|e| LeibnizError::External(Box::new(e)))
    }

    fn sxform(
        &self,
        from_frame: &str,
        to_frame: &str,
        et: f64,
    ) -> LeibnizResult<[[f64; 6]; 6]> {
        let py = self.0;
        let spiceypy = PyModule::import(py, "spiceypy")
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        let xform = spiceypy
            .getattr("sxform")
            .map_err(|e| LeibnizError::External(Box::new(e)))?
            .call1((from_frame, to_frame, et))
            .map_err(|e| LeibnizError::External(Box::new(e)))?;
        extract_mat6(&xform).map_err(|e| LeibnizError::External(Box::new(e)))
    }
}
