use native_core::environment::bodies::{
    BodyRegistry as CoreRegistry, CelestialBody as CoreBody, MultiBodyStates as CoreMultiBodyStates,
};
use numpy::{PyArray1, PyArray2};
use pyo3::{exceptions::PyKeyError, prelude::*, types::PyDict};

use crate::{
    support::py_errors::to_py_err,
    types::{environment::spice_result::SpiceSpinAngles, runtime::context::PyContext},
};

// ---------------------------------------------------------------------------
// PyCelestialBody
// ---------------------------------------------------------------------------

/// A celestial body with physical parameters and SPICE state query capability.
#[pyclass(name = "CelestialBody", frozen)]
pub struct PyCelestialBody {
    pub(crate) inner: CoreBody,
}

#[pymethods]
impl PyCelestialBody {
    #[getter]
    fn key(&self) -> &str {
        &self.inner.key
    }

    #[getter]
    fn name(&self) -> &str {
        &self.inner.name
    }

    #[getter]
    fn naif_id(&self) -> i32 {
        self.inner.naif_id
    }

    #[getter]
    fn mu(&self) -> f64 {
        self.inner.mu_km3_s2
    }

    #[getter]
    fn radius_km(&self) -> f64 {
        self.inner.radius_km
    }

    #[getter]
    fn j2(&self) -> f64 {
        self.inner.physical.j2
    }

    #[getter]
    fn j3(&self) -> f64 {
        self.inner.physical.j3
    }

    #[getter]
    fn j4(&self) -> f64 {
        self.inner.physical.j4
    }

    #[getter]
    fn pole_ra_deg(&self) -> f64 {
        self.inner.physical.pole_ra_deg
    }

    #[getter]
    fn pole_dec_deg(&self) -> f64 {
        self.inner.physical.pole_dec_deg
    }

    #[getter]
    fn rotation_rate(&self) -> f64 {
        self.inner.physical.rotation_rate_rad_s
    }

    #[getter]
    fn semi_major_axis_km(&self) -> f64 {
        self.inner.physical.semi_major_axis_km
    }

    #[getter]
    fn min_flyby_altitude_km(&self) -> f64 {
        self.inner.physical.min_flyby_altitude_km
    }

    #[getter]
    fn orbital_parent_key(&self) -> Option<&str> {
        self.inner.physical.orbital_parent_key.as_deref()
    }

    #[getter]
    fn has_atmosphere(&self) -> bool {
        self.inner.physical.atmosphere.is_some()
    }

    #[getter]
    fn atmo_rho0(&self) -> f64 {
        self.inner.physical.atmosphere.map_or(0.0, |a| a.rho0)
    }

    #[getter]
    fn atmo_h0(&self) -> f64 {
        self.inner.physical.atmosphere.map_or(0.0, |a| a.h0_km)
    }

    #[getter]
    fn atmo_scale_h(&self) -> f64 {
        self.inner.physical.atmosphere.map_or(0.0, |a| a.scale_h_km)
    }

    /// State [x,y,z,vx,vy,vz] (km, km/s) relative to observer at epoch_et.
    #[pyo3(signature = (epoch_et, observer, ctx, frame = "ECLIPJ2000"))]
    fn state_at(
        &self,
        epoch_et: f64,
        observer: &PyCelestialBody,
        ctx: &PyContext,
        frame: &str,
    ) -> PyResult<[f64; 6]> {
        let ctx = ctx.inner;
        self.inner
            .state_at(epoch_et, &observer.inner, frame, &ctx)
            .map_err(to_py_err)
    }

    /// Batch states at multiple epochs. Returns ndarray(n_times, 6).
    #[pyo3(signature = (epochs, observer, ctx, frame = "ECLIPJ2000"))]
    fn states_at<'py>(
        &self,
        py: Python<'py>,
        epochs: Vec<f64>,
        observer: &PyCelestialBody,
        ctx: &PyContext,
        frame: &str,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let ctx = ctx.inner;
        let body = self.inner.clone();
        let observer_inner = observer.inner.clone();
        let frame = frame.to_owned();
        let states = py
            .detach(move || body.states_at(&epochs, &observer_inner, &frame, &ctx))
            .map_err(to_py_err)?;
        let rows: Vec<Vec<f64>> = states.into_iter().map(|s| s.to_vec()).collect();
        PyArray2::from_vec2(py, &rows)
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
    }

    /// SOI radius (km) relative to a parent body (Hill sphere approximation).
    fn soi_km(&self, parent: &PyCelestialBody) -> f64 {
        self.inner.soi_km(&parent.inner)
    }

    /// Visual spin angle at an epoch (radians).
    ///
    /// Returns None if the body has no PCK/frame coverage in SPICE.
    fn spin_angle_at(&self, epoch_et: f64, ctx: &PyContext) -> Option<f64> {
        self.inner.spin_angle_at(epoch_et, &ctx.inner)
    }

    fn __repr__(&self) -> String {
        format!(
            "CelestialBody(key='{}', name='{}', naif_id={}, mu={:.6})",
            self.inner.key, self.inner.name, self.inner.naif_id, self.inner.mu_km3_s2
        )
    }
}

// ---------------------------------------------------------------------------
// PyMultiBodyStates
// ---------------------------------------------------------------------------

/// Result of a multi-body batch SPICE query.
#[pyclass(name = "MultiBodyStates", frozen)]
pub struct PyMultiBodyStates {
    pub(crate) inner: CoreMultiBodyStates,
}

#[pymethods]
impl PyMultiBodyStates {
    /// Body names in query order.
    #[getter]
    fn body_names(&self) -> Vec<String> {
        self.inner.body_names.clone()
    }

    /// Query times as ndarray.
    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_slice(py, &self.inner.times)
    }

    #[getter]
    fn n_bodies(&self) -> usize {
        self.inner.n_bodies
    }

    #[getter]
    fn n_times(&self) -> usize {
        self.inner.n_times
    }

    /// States for a single body as ndarray(n_times, 6).
    fn body_states<'py>(&self, py: Python<'py>, name: &str) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let states = self
            .inner
            .body_states(name)
            .ok_or_else(|| PyKeyError::new_err(format!("Unknown body: '{name}'")))?;
        // states is &[f64] of length n_times * 6 — reshape to (n_times, 6)
        let n = self.inner.n_times;
        let rows: Vec<Vec<f64>> = (0..n)
            .map(|i| states[i * 6..(i + 1) * 6].to_vec())
            .collect();
        PyArray2::from_vec2(py, &rows)
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
    }

    /// Positions for a single body as ndarray(n_times, 3).
    fn body_positions<'py>(
        &self,
        py: Python<'py>,
        name: &str,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let states = self
            .inner
            .body_states(name)
            .ok_or_else(|| PyKeyError::new_err(format!("Unknown body: '{name}'")))?;
        let n = self.inner.n_times;
        let rows: Vec<Vec<f64>> = (0..n).map(|i| states[i * 6..i * 6 + 3].to_vec()).collect();
        PyArray2::from_vec2(py, &rows)
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
    }

    /// Convert to dict: {name: ndarray(n_times, 6)}.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let dict = PyDict::new(py);
        for name in &self.inner.body_names {
            let states = self
                .inner
                .body_states(name)
                .ok_or_else(|| PyKeyError::new_err(format!("Unknown body: '{name}'")))?;
            let n = self.inner.n_times;
            let rows: Vec<Vec<f64>> = (0..n)
                .map(|i| states[i * 6..(i + 1) * 6].to_vec())
                .collect();
            let arr = PyArray2::from_vec2(py, &rows)
                .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
            dict.set_item(name, arr)?;
        }
        Ok(dict)
    }

    fn __repr__(&self) -> String {
        format!(
            "MultiBodyStates(bodies=[{}], n_times={})",
            self.inner.body_names.join(", "),
            self.inner.n_times
        )
    }
}

// ---------------------------------------------------------------------------
// PyBodyRegistry
// ---------------------------------------------------------------------------

/// Read-only view of the context-backed body registry.
#[pyclass(name = "BodyRegistry")]
pub struct PyBodyRegistry {
    pub(crate) inner: &'static CoreRegistry,
}

#[pymethods]
impl PyBodyRegistry {
    /// Case-insensitive body lookup. Returns None if not found.
    fn get(&self, name: &str) -> Option<PyCelestialBody> {
        self.inner
            .get(name)
            .map(|b| PyCelestialBody { inner: b.clone() })
    }

    /// Number of registered bodies.
    fn __len__(&self) -> usize {
        self.inner.len()
    }

    /// Check if a body name exists in the registry.
    fn __contains__(&self, name: &str) -> bool {
        self.inner.get(name).is_some()
    }

    /// All registered body keys.
    fn keys(&self) -> Vec<String> {
        self.inner.keys().iter().map(|s| s.to_string()).collect()
    }

    /// SOI radius (km) for a body by key, resolving parent automatically.
    fn soi_km(&self, name: &str) -> f64 {
        self.inner.soi_km(name)
    }

    /// Infer central body for a Lambert arc between two bodies.
    fn infer_central_body(&self, departure: &str, arrival: &str) -> String {
        self.inner.infer_central_body(departure, arrival)
    }

    /// Multi-body batch query — states for all named bodies at all epochs.
    #[pyo3(signature = (names, epochs, observer, ctx, frame = "ECLIPJ2000"))]
    fn states_for_bodies(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        epochs: Vec<f64>,
        observer: &str,
        ctx: &PyContext,
        frame: &str,
    ) -> PyResult<PyMultiBodyStates> {
        let ctx = ctx.inner;
        let registry = self.inner;
        let observer = observer.to_owned();
        let frame = frame.to_owned();
        let inner = py
            .detach(move || {
                let name_refs: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
                registry.states_for_bodies(&name_refs, &epochs, &observer, &frame, &ctx)
            })
            .map_err(to_py_err)?;
        Ok(PyMultiBodyStates { inner })
    }

    /// Batch spin angles for named bodies at an epoch.
    ///
    /// Returns a dict-like `SpiceSpinAngles` mapping body name → angle (radians).
    /// Bodies without IAU frame coverage are silently skipped.
    fn spin_angles(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        epoch_et: f64,
        ctx: &PyContext,
    ) -> SpiceSpinAngles {
        let ctx = ctx.inner;
        let registry = self.inner;
        let (out_names, out_angles) = py.detach(move || {
            let mut out_names = Vec::new();
            let mut out_angles = Vec::new();
            for name in &names {
                if let Some(body) = registry.get(name) {
                    if let Some(angle) = body.spin_angle_at(epoch_et, &ctx) {
                        out_names.push(name.clone());
                        out_angles.push(angle);
                    }
                }
            }
            (out_names, out_angles)
        });
        SpiceSpinAngles {
            names: out_names,
            angles: out_angles,
        }
    }

    fn __repr__(&self) -> String {
        format!("BodyRegistry(n_bodies={})", self.inner.len())
    }
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyCelestialBody>()?;
    m.add_class::<PyMultiBodyStates>()?;
    m.add_class::<PyBodyRegistry>()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use pyo3::{
        Python,
        types::{PyAnyMethods, PyModule},
    };

    use super::register;

    #[test]
    fn body_registry_does_not_export_context_backed_ephemeris_table_builder() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_bodies").expect("test module should build");
            register(&module.as_borrowed()).expect("body bindings should register");

            let registry_type = module
                .getattr("BodyRegistry")
                .expect("BodyRegistry class should be exported");
            assert!(
                registry_type.getattr("build_ephemeris_tables").is_err(),
                "BodyRegistry should not expose Context-backed ephemeris table assembly",
            );
        });
    }

    #[test]
    fn body_registry_does_not_export_registry_mutation() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_bodies").expect("test module should build");
            register(&module.as_borrowed()).expect("body bindings should register");

            let registry_type = module
                .getattr("BodyRegistry")
                .expect("BodyRegistry class should be exported");
            assert!(
                registry_type.getattr("register").is_err(),
                "context-backed body registry view should not expose detached mutation"
            );
        });
    }
}
