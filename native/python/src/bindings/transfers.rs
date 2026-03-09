use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyModule};

use native_core::transfers::{
    LambertRequest, LambertService, LambertSpec, MultiRevBranch, TransferPath,
};

use crate::bindings::common::to_py_err;

fn read_vec3(label: &str, values: PyReadonlyArray1<'_, f64>) -> PyResult<[f64; 3]> {
    let slice = values.as_slice()?;
    if slice.len() != 3 {
        return Err(PyValueError::new_err(format!(
            "{label} must have exactly 3 elements"
        )));
    }
    Ok([slice[0], slice[1], slice[2]])
}

#[pyfunction]
#[pyo3(signature = (r1, r2, tof_seconds, mu, revolutions = 0, path = "short", branch = "right"))]
fn solve_lambert<'py>(
    py: Python<'py>,
    r1: PyReadonlyArray1<'py, f64>,
    r2: PyReadonlyArray1<'py, f64>,
    tof_seconds: f64,
    mu: f64,
    revolutions: usize,
    path: &str,
    branch: &str,
) -> PyResult<Bound<'py, PyDict>> {
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = LambertRequest::from_spec(LambertSpec {
        r1: read_vec3("r1", r1)?,
        r2: read_vec3("r2", r2)?,
        tof_seconds,
        revolutions,
        mu,
        path,
        branch,
    })
    .map_err(to_py_err)?;
    let solution = LambertService::solve(request).map_err(to_py_err)?;

    let out = PyDict::new(py);
    out.set_item("v1", solution.v1.to_vec())?;
    out.set_item("v2", solution.v2.to_vec())?;
    out.set_item("extremal_distances", solution.extremal_distances.to_vec())?;
    out.set_item("solver", solution.solver.as_str())?;
    out.set_item("path", path.as_str())?;
    out.set_item("branch", branch.as_str())?;
    out.set_item("revolutions", revolutions)?;
    Ok(out)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(solve_lambert, m)?)?;
    Ok(())
}
