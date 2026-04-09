use native_core::{bodies::global_body_registry, context::Context, spice::global_native_spice};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    bindings::{bodies::PyBodyRegistry, py_errors::to_py_err},
    types::spice_result::SpiceBodyStates,
};

#[cfg(test)]
use native_core::{
    errors::{LeibnizError, LeibnizResult},
    spice::SpiceBackend,
};

/// Python-visible context wrapping the core `Context<'static>`.
///
/// Holds two `'static` references (SPICE backend + body registry) obtained
/// from the global singletons at construction time.  Because `Context` is
/// `Copy`, the wrapper is cheap to clone and can be moved into `py.detach`
/// closures without issue.
///
/// This is the **only** site in the crate that touches the global singletons.
/// Every other function receives `&PyContext` as an explicit parameter.
#[pyclass(name = "Context", frozen)]
pub struct PyContext {
    pub(crate) inner: Context<'static>,
}

#[pymethods]
impl PyContext {
    #[new]
    fn new() -> PyResult<Self> {
        let spice = global_native_spice().map_err(to_py_err)?;
        let bodies = global_body_registry();
        Ok(Self {
            inner: Context::new(spice, bodies),
        })
    }

    /// Load a single SPICE kernel file.
    fn load_kernel(&self, path: &str) -> PyResult<()> {
        self.inner.spice().furnsh(path).map_err(to_py_err)
    }

    /// Convert UTC time string to ephemeris time (ET seconds past J2000).
    fn epoch_to_et(&self, utc: &str) -> PyResult<f64> {
        self.inner.spice().utc2et(utc).map_err(to_py_err)
    }

    /// Convert ephemeris time to UTC string.
    #[pyo3(signature = (et, fmt = "ISOC", prec = 3))]
    fn et_to_utc(&self, et: f64, fmt: &str, prec: i32) -> PyResult<String> {
        self.inner.spice().et2utc(et, fmt, prec).map_err(to_py_err)
    }

    /// Get body state `[x, y, z, vx, vy, vz]` (km, km/s) at an epoch.
    ///
    /// Resolves the body's SPICE ID from the body registry automatically.
    #[pyo3(signature = (name, epoch_et, observer = "10", frame = "ECLIPJ2000"))]
    fn body_state(
        &self,
        name: &str,
        epoch_et: f64,
        observer: &str,
        frame: &str,
    ) -> PyResult<[f64; 6]> {
        let body = self.inner.bodies().get(name).ok_or_else(|| {
            PyValueError::new_err(format!("Unknown body '{name}' — not in body registry"))
        })?;
        let target = body.naif_id.to_string();
        self.inner
            .spice()
            .spkezr(&target, epoch_et, frame, "NONE", observer)
            .map_err(to_py_err)
    }

    /// Batch-compute states for multiple bodies at an array of times.
    ///
    /// Returns a dict-like `SpiceBodyStates` mapping body name → ndarray(n_times, 6).
    /// Resolves SPICE IDs from the body registry automatically.
    #[pyo3(signature = (names, times, observer = "10", frame = "ECLIPJ2000"))]
    fn body_states_batch(
        &self,
        names: Vec<String>,
        times: Vec<f64>,
        observer: &str,
        frame: &str,
    ) -> PyResult<SpiceBodyStates> {
        let spice = self.inner.spice();
        let n_times = times.len();
        let mut out_names = Vec::with_capacity(names.len());
        let mut all_rows = Vec::with_capacity(names.len());

        for name in &names {
            let body = self.inner.bodies().get(name).ok_or_else(|| {
                PyValueError::new_err(format!("Unknown body '{name}' — not in body registry"))
            })?;
            let target_id = body.naif_id.to_string();
            let rows: Vec<Vec<f64>> = if target_id == observer {
                vec![vec![0.0; 6]; n_times]
            } else {
                let states = spice
                    .spkezr_batch(&target_id, &times, frame, "NONE", observer)
                    .map_err(to_py_err)?;
                states.into_iter().map(|s| s.to_vec()).collect()
            };
            out_names.push(name.clone());
            all_rows.push(rows);
        }

        Ok(SpiceBodyStates {
            names: out_names,
            rows: all_rows,
        })
    }

    /// Query SPK coverage intervals for a body.
    ///
    /// Resolves the SPICE ID from the body registry. Returns list of (start_et, end_et) tuples.
    fn spk_coverage(
        &self,
        body_name: &str,
        kernel_paths: Vec<String>,
    ) -> PyResult<Vec<(f64, f64)>> {
        let body = self.inner.bodies().get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!("Unknown body '{body_name}' — not in body registry"))
        })?;
        self.inner
            .spice()
            .spk_coverage(&kernel_paths, body.naif_id)
            .map_err(to_py_err)
    }

    /// Batch-compute frame transformation matrices at an array of times.
    ///
    /// Returns a list of 3×3 rotation matrices, one per time.
    fn pxform_batch(
        &self,
        from_frame: &str,
        to_frame: &str,
        times: Vec<f64>,
    ) -> PyResult<Vec<[[f64; 3]; 3]>> {
        self.inner
            .spice()
            .pxform_batch(from_frame, to_frame, &times)
            .map_err(to_py_err)
    }

    /// Access the body registry.
    fn bodies(&self) -> PyBodyRegistry {
        PyBodyRegistry {
            inner: self.inner.bodies().clone(),
        }
    }

    fn __repr__(&self) -> &'static str {
        "Context()"
    }
}

impl PyContext {
    /// Test-only constructor that bypasses `#[pymethods]` visibility.
    #[cfg(test)]
    pub(crate) fn for_test() -> Self {
        let spice: &'static dyn SpiceBackend = match global_native_spice() {
            Ok(spice) => spice,
            Err(_) => &NULL_SPICE,
        };
        let bodies = global_body_registry();
        Self {
            inner: Context::new(spice, bodies),
        }
    }
}

#[cfg(test)]
struct NullSpice;

#[cfg(test)]
static NULL_SPICE: NullSpice = NullSpice;

#[cfg(test)]
impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok([
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ])
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime(
            "NullSpice backend does not provide ephemeris states",
        ))
    }
}
