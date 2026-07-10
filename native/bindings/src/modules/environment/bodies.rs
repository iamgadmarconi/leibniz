use std::sync::Arc;

use native_core::environment::bodies::{
    BodyRegistry as CoreRegistry, BodyRegistryKey as CoreBodyRegistryKey,
    CelestialBody as CoreBody, MultiBodyStates as CoreMultiBodyStates,
};
use numpy::{PyArray1, PyArray2};
use pyo3::{
    exceptions::{PyKeyError, PyValueError},
    prelude::*,
    types::PyDict,
};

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
        self.inner.key.as_str()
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
        self.inner
            .physical
            .orbital_parent_key
            .as_ref()
            .map(CoreBodyRegistryKey::as_str)
    }

    #[getter]
    fn has_atmosphere(&self) -> bool {
        self.inner.physical.atmosphere.is_some()
    }

    #[getter]
    fn atmo_rho0(&self) -> Option<f64> {
        self.inner.physical.atmosphere.map(|a| a.rho0)
    }

    #[getter]
    fn atmo_h0(&self) -> Option<f64> {
        self.inner.physical.atmosphere.map(|a| a.h0_km)
    }

    #[getter]
    fn atmo_scale_h(&self) -> Option<f64> {
        self.inner.physical.atmosphere.map(|a| a.scale_h_km)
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
        let ctx = ctx.get();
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
        let ctx = ctx.get();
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
    fn soi_km(&self, parent: &PyCelestialBody) -> PyResult<f64> {
        self.inner.soi_km(&parent.inner).map_err(to_py_err)
    }

    /// Visual spin angle at an epoch (radians).
    ///
    /// Raises when the body has no PCK/frame coverage in the runtime context.
    fn spin_angle_at(&self, epoch_et: f64, ctx: &PyContext) -> PyResult<f64> {
        self.inner
            .spin_angle_at(epoch_et, &ctx.get())
            .map_err(to_py_err)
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
        self.inner
            .body_names()
            .iter()
            .map(ToString::to_string)
            .collect()
    }

    /// Query times as ndarray.
    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_slice(py, self.inner.times())
    }

    #[getter]
    fn n_bodies(&self) -> usize {
        self.inner.n_bodies()
    }

    #[getter]
    fn n_times(&self) -> usize {
        self.inner.n_times()
    }

    /// States for a single body as ndarray(n_times, 6).
    fn body_states<'py>(&self, py: Python<'py>, name: &str) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let key = CoreBodyRegistryKey::new(name)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let states = self
            .inner
            .body_states(&key)
            .ok_or_else(|| PyKeyError::new_err(format!("Unknown body: '{name}'")))?;
        // states is &[f64] of length n_times * 6 — reshape to (n_times, 6)
        let n = self.inner.n_times();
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
        let key = CoreBodyRegistryKey::new(name)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let states = self
            .inner
            .body_states(&key)
            .ok_or_else(|| PyKeyError::new_err(format!("Unknown body: '{name}'")))?;
        let n = self.inner.n_times();
        let rows: Vec<Vec<f64>> = (0..n).map(|i| states[i * 6..i * 6 + 3].to_vec()).collect();
        PyArray2::from_vec2(py, &rows)
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))
    }

    /// Convert to dict: {name: ndarray(n_times, 6)}.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let dict = PyDict::new(py);
        for name in self.inner.body_names() {
            let states = self
                .inner
                .body_states(name)
                .ok_or_else(|| PyKeyError::new_err(format!("Unknown body: '{name}'")))?;
            let n = self.inner.n_times();
            let rows: Vec<Vec<f64>> = (0..n)
                .map(|i| states[i * 6..(i + 1) * 6].to_vec())
                .collect();
            let arr = PyArray2::from_vec2(py, &rows)
                .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
            dict.set_item(name.as_str(), arr)?;
        }
        Ok(dict)
    }

    fn __repr__(&self) -> String {
        format!(
            "MultiBodyStates(bodies=[{}], n_times={})",
            self.inner
                .body_names()
                .iter()
                .map(CoreBodyRegistryKey::as_str)
                .collect::<Vec<_>>()
                .join(", "),
            self.inner.n_times()
        )
    }
}

// ---------------------------------------------------------------------------
// PyBodyRegistry
// ---------------------------------------------------------------------------

/// Read-only view of the context-backed body registry.
#[pyclass(name = "BodyRegistry")]
pub struct PyBodyRegistry {
    pub(crate) inner: Arc<CoreRegistry>,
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
    fn soi_km(&self, name: &str) -> PyResult<Option<f64>> {
        let key = CoreBodyRegistryKey::new(name)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        self.inner.soi_km(key).map_err(to_py_err)
    }

    /// Infer central body for a Lambert arc between two bodies.
    fn infer_central_body(&self, departure: &str, arrival: &str) -> PyResult<String> {
        let departure = CoreBodyRegistryKey::new(departure)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let arrival = CoreBodyRegistryKey::new(arrival)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(self
            .inner
            .infer_central_body(&departure, &arrival)
            .to_string())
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
        let ctx = ctx.get();
        let registry = Arc::clone(&self.inner);
        let names = names
            .into_iter()
            .map(CoreBodyRegistryKey::new)
            .collect::<Result<Vec<_>, _>>()
            .map_err(to_py_err)?;
        let observer = CoreBodyRegistryKey::new(observer).map_err(to_py_err)?;
        let frame = frame.to_owned();
        let inner = py
            .detach(move || registry.states_for_bodies(&names, &epochs, &observer, &frame, &ctx))
            .map_err(to_py_err)?;
        Ok(PyMultiBodyStates { inner })
    }

    /// Batch spin angles for named bodies at an epoch.
    ///
    /// Returns a dict-like `SpiceSpinAngles` mapping body name → angle (radians).
    /// Bodies without usable body-fixed frame coverage are omitted. Unknown
    /// bodies and non-finite epochs remain errors.
    fn spin_angles(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        epoch_et: f64,
        ctx: &PyContext,
    ) -> PyResult<SpiceSpinAngles> {
        let ctx = ctx.get();
        let registry = Arc::clone(&self.inner);
        let (out_names, out_angles) = py
            .detach(move || -> native_core::runtime::errors::LeibnizResult<_> {
                if !epoch_et.is_finite() {
                    return Err(native_core::runtime::errors::LeibnizError::validation(
                        format!("body spin-angle epoch must be finite, got {epoch_et}"),
                    ));
                }
                let mut out_names = Vec::new();
                let mut out_angles = Vec::new();
                for name in &names {
                    let body = registry.get(name).ok_or_else(|| {
                        native_core::runtime::errors::LeibnizError::validation(format!(
                            "unknown body '{name}' in spin-angle request",
                        ))
                    })?;
                    if let Ok(angle) = body.spin_angle_at(epoch_et, &ctx) {
                        out_names.push(body.key.to_string());
                        out_angles.push(angle);
                    }
                }
                Ok((out_names, out_angles))
            })
            .map_err(to_py_err)?;
        Ok(SpiceSpinAngles {
            names: out_names,
            angles: out_angles,
        })
    }

    fn __repr__(&self) -> String {
        format!("BodyRegistry(n_bodies={})", self.inner.len())
    }
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

/// Canonicalize and validate a celestial-body registry identity.
#[pyfunction]
fn canonical_body_registry_key(value: &str) -> PyResult<String> {
    CoreBodyRegistryKey::new(value)
        .map(|key| key.to_string())
        .map_err(to_py_err)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(canonical_body_registry_key, m)?)?;
    m.add_class::<PyCelestialBody>()?;
    m.add_class::<PyMultiBodyStates>()?;
    m.add_class::<PyBodyRegistry>()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use native_core::{
        environment::{
            bodies::{BodyRegistry, CustomBody, EphemerisSource, RegistrationPolicy},
            spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
        },
    };
    use pyo3::{
        Python,
        types::{PyAnyMethods, PyModule},
    };

    use super::{PyBodyRegistry, register};
    use crate::types::runtime::context::PyContext;

    struct MissingCustomFrameSpice;

    impl SpiceBackend for MissingCustomFrameSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::only(SpiceCapability::FrameTransforms)
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            if body_name == "earth" {
                Ok("IAU_EARTH".to_string())
            } else {
                Err(LeibnizError::runtime(format!(
                    "no body-fixed frame for '{body_name}'"
                )))
            }
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            Ok(identity)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn registry_and_context_without_custom_frame() -> (PyBodyRegistry, PyContext) {
        let mut registry = BodyRegistry::default_solar_system();
        let custom = CustomBody::new(
            "2024 YF4",
            Some(9_000_001),
            0.0,
            0.05,
            EphemerisSource::Spice,
        )
        .expect("custom body should validate");
        registry
            .register_custom_body(custom, RegistrationPolicy::RejectExisting)
            .expect("custom body should register");
        let registry = Arc::new(registry);
        let context = Context::from_owned(Arc::new(MissingCustomFrameSpice), Arc::clone(&registry));
        (
            PyBodyRegistry { inner: registry },
            PyContext::from_context(context),
        )
    }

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

    #[test]
    fn spin_angles_skips_custom_body_without_body_fixed_frame() {
        Python::initialize();
        let (registry, context) = registry_and_context_without_custom_frame();

        Python::attach(|py| {
            let angles = registry
                .spin_angles(
                    py,
                    vec!["earth".to_string(), "2024_yf4".to_string()],
                    0.0,
                    &context,
                )
                .expect("missing custom-body frame coverage should be skipped");

            assert_eq!(angles.names, ["earth"]);
        });
    }

    #[test]
    fn spin_angles_still_rejects_non_finite_epoch() {
        Python::initialize();
        let (registry, context) = registry_and_context_without_custom_frame();

        Python::attach(|py| {
            let error = registry
                .spin_angles(py, vec!["earth".to_string()], f64::NAN, &context)
                .expect_err("non-finite batch epoch must remain an error");

            assert!(error.to_string().contains("epoch must be finite"));
        });
    }
}
