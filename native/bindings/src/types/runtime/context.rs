use native_core::{
    environment::{
        bodies::global_body_registry,
        spice::{SpiceBackend, global_native_spice},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::{
    modules::environment::bodies::PyBodyRegistry, support::py_errors::to_py_err,
    types::environment::spice_result::SpiceBodyStates,
};

/// Python-visible context wrapping the core `Context<'static>`.
///
/// Holds two `'static` references (SPICE backend + body registry) obtained
/// from the global singletons at construction time.  Because `Context` is
/// `Copy`, the wrapper is cheap to clone and can be moved into `py.detach`
/// closures without issue.
///
/// The context is stored behind an `RwLock` so custom bodies can be
/// registered after construction: `add_body*` clone the current registry,
/// insert the new body, leak the clone to obtain a fresh `'static` registry,
/// and swap the inner `Context`. Existing copies handed to running
/// operations keep the registry snapshot they started with.
///
/// This is the **only** site in the crate that touches the global singletons.
/// Every other function receives `&PyContext` as an explicit parameter.
#[pyclass(name = "Context", frozen)]
pub struct PyContext {
    inner: std::sync::RwLock<Context<'static>>,
}

impl PyContext {
    pub(crate) fn from_context(ctx: Context<'static>) -> Self {
        Self {
            inner: std::sync::RwLock::new(ctx),
        }
    }

    /// Copy out the current core context (cheap — `Context` is `Copy`).
    pub(crate) fn get(&self) -> Context<'static> {
        *self.inner.read().expect("context lock poisoned")
    }

    /// Clone the current registry, apply `mutate`, and swap in the updated
    /// registry. The new registry is leaked to satisfy `Context<'static>`;
    /// registrations are rare and each leak is a single registry clone.
    fn mutate_registry<T>(
        &self,
        mutate: impl FnOnce(&mut native_core::environment::bodies::BodyRegistry) -> PyResult<T>,
    ) -> PyResult<T> {
        let mut guard = self.inner.write().expect("context lock poisoned");
        let mut registry = guard.bodies().clone();
        let out = mutate(&mut registry)?;
        let leaked: &'static native_core::environment::bodies::BodyRegistry =
            Box::leak(Box::new(registry));
        *guard = Context::new(guard.spice(), leaked);
        Ok(out)
    }
}

#[derive(Clone, Copy)]
struct AnalyticSpice;

static ANALYTIC_SPICE: AnalyticSpice = AnalyticSpice;

impl SpiceBackend for AnalyticSpice {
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
            "analytic context does not provide SPICE ephemeris states",
        ))
    }
}

#[pymethods]
impl PyContext {
    #[new]
    fn new() -> PyResult<Self> {
        let spice = global_native_spice().map_err(to_py_err)?;
        let bodies = global_body_registry();
        Ok(Self::from_context(Context::new(spice, bodies)))
    }

    /// Build a SPICE-free context for analytic dynamics and identity frame transforms.
    #[staticmethod]
    fn analytic() -> Self {
        let bodies = global_body_registry();
        Self::from_context(Context::new(&ANALYTIC_SPICE, bodies))
    }

    /// Load a single SPICE kernel file.
    fn load_kernel(&self, path: &str) -> PyResult<()> {
        self.get().spice().furnsh(path).map_err(to_py_err)
    }

    /// Register a SPICE-backed custom body (e.g. a small body shipped as a
    /// BSP kernel that is not in the built-in catalog).
    ///
    /// When `kernel` is given, the kernel is loaded first and — where the
    /// backend supports coverage queries — validated to actually cover
    /// `naif_id`, so a wrong ID fails here instead of mid-propagation.
    /// Returns the registry key of the new body.
    #[pyo3(signature = (name, *, naif_id, mu_km3_s2 = 0.0, radius_km = 0.0, kernel = None))]
    fn add_body(
        &self,
        name: &str,
        naif_id: i32,
        mu_km3_s2: f64,
        radius_km: f64,
        kernel: Option<&str>,
    ) -> PyResult<String> {
        if let Some(path) = kernel {
            let ctx = self.get();
            ctx.spice().furnsh(path).map_err(to_py_err)?;
            if let Ok(coverage) = ctx.spice().spk_coverage(&[path.to_string()], naif_id) {
                if coverage.is_empty() {
                    return Err(PyValueError::new_err(format!(
                        "kernel '{path}' has no SPK coverage for NAIF ID {naif_id}"
                    )));
                }
            }
        }
        self.mutate_registry(|registry| {
            let key = name.trim().to_ascii_lowercase().replace(' ', "_");
            if key.is_empty() {
                return Err(PyValueError::new_err("body name must not be empty"));
            }
            registry.register(native_core::environment::bodies::CelestialBody {
                key: key.clone(),
                name: name.trim().to_string(),
                naif_id,
                mu_km3_s2,
                radius_km,
                physical: native_core::environment::bodies::BodyPhysicalData::default(),
                ephemeris: native_core::environment::bodies::EphemerisSource::Spice,
            });
            Ok(key)
        })
    }

    /// Register a custom body from mean Keplerian elements about a center
    /// body (SBDB/MPC small-body convention: heliocentric ECLIPJ2000).
    ///
    /// `elements` is a mapping with keys `sma_km` **or** `sma_au`, plus
    /// `ecc`, `inc_deg`, `raan_deg`, `aop_deg`, `mean_anomaly_deg`.
    /// Returns the registry key of the new body.
    #[pyo3(signature = (
        name, *, elements, epoch_et, center = "sun",
        mu_km3_s2 = 0.0, radius_km = 0.0, naif_id = None,
    ))]
    #[allow(clippy::too_many_arguments)]
    fn add_body_from_elements(
        &self,
        name: &str,
        elements: &Bound<'_, PyDict>,
        epoch_et: f64,
        center: &str,
        mu_km3_s2: f64,
        radius_km: f64,
        naif_id: Option<i32>,
    ) -> PyResult<String> {
        let elements = parse_keplerian_elements(elements)?;
        self.mutate_registry(|registry| {
            registry
                .register_keplerian(
                    name, naif_id, mu_km3_s2, radius_km, elements, epoch_et, center,
                )
                .map_err(to_py_err)
        })
    }

    /// Register a custom Earth-orbiting body from a two-line element set,
    /// propagated with SGP4. Returns the registry key of the new body.
    #[pyo3(signature = (name, line1, line2, *, mu_km3_s2 = 0.0, radius_km = 0.0, naif_id = None))]
    fn add_body_from_tle(
        &self,
        name: &str,
        line1: &str,
        line2: &str,
        mu_km3_s2: f64,
        radius_km: f64,
        naif_id: Option<i32>,
    ) -> PyResult<String> {
        let source = native_core::environment::bodies::TleSource::from_lines(
            line1,
            line2,
            Some(self.get().spice()),
        )
        .map_err(to_py_err)?;
        self.mutate_registry(|registry| {
            registry
                .register_tle(name, naif_id, mu_km3_s2, radius_km, source)
                .map_err(to_py_err)
        })
    }

    /// Convert UTC time string to ephemeris time (ET seconds past J2000).
    fn epoch_to_et(&self, utc: &str) -> PyResult<f64> {
        self.get().spice().utc2et(utc).map_err(to_py_err)
    }

    /// Convert ephemeris time to UTC string.
    #[pyo3(signature = (et, fmt = "ISOC", prec = 3))]
    fn et_to_utc(&self, et: f64, fmt: &str, prec: i32) -> PyResult<String> {
        self.get().spice().et2utc(et, fmt, prec).map_err(to_py_err)
    }

    /// Get body state `[x, y, z, vx, vy, vz]` (km, km/s) at an epoch.
    ///
    /// Resolves the body's SPICE ID from the body registry automatically.
    /// Element-based custom bodies (Keplerian/TLE) are supported; for those,
    /// `observer` must be a registry body name or a NAIF ID of one.
    #[pyo3(signature = (name, epoch_et, observer = "10", frame = "ECLIPJ2000"))]
    fn body_state(
        &self,
        name: &str,
        epoch_et: f64,
        observer: &str,
        frame: &str,
    ) -> PyResult<[f64; 6]> {
        Ok(self
            .body_states_batch(vec![name.to_string()], vec![epoch_et], observer, frame)?
            .rows[0][0]
            .clone()
            .try_into()
            .expect("state row has 6 components"))
    }

    /// Batch-compute states for multiple bodies at an array of times.
    ///
    /// Returns a dict-like `SpiceBodyStates` mapping body name → ndarray(n_times, 6).
    /// Resolves SPICE IDs from the body registry automatically. Element-based
    /// custom bodies (Keplerian/TLE) are supported.
    #[pyo3(signature = (names, times, observer = "10", frame = "ECLIPJ2000"))]
    fn body_states_batch(
        &self,
        names: Vec<String>,
        times: Vec<f64>,
        observer: &str,
        frame: &str,
    ) -> PyResult<SpiceBodyStates> {
        let ctx = self.get();
        let n_times = times.len();
        let observer_body = resolve_observer_body(&ctx, observer);
        let mut out_names = Vec::with_capacity(names.len());
        let mut all_rows = Vec::with_capacity(names.len());

        for name in &names {
            let body = ctx.bodies().get(name).ok_or_else(|| {
                PyValueError::new_err(format!("Unknown body '{name}' — not in body registry"))
            })?;
            let rows: Vec<Vec<f64>> = match &observer_body {
                Some(obs) => body
                    .states_at(&times, obs, frame, &ctx)
                    .map_err(to_py_err)?
                    .into_iter()
                    .map(|s| s.to_vec())
                    .collect(),
                None if body.ephemeris.is_spice() => {
                    // Unresolvable observer string (e.g. a raw SPICE name):
                    // pass it through for kernel-backed targets.
                    let target_id = body.naif_id.to_string();
                    if target_id == observer {
                        vec![vec![0.0; 6]; n_times]
                    } else {
                        ctx.spice()
                            .spkezr_batch(&target_id, &times, frame, "NONE", observer)
                            .map_err(to_py_err)?
                            .into_iter()
                            .map(|s| s.to_vec())
                            .collect()
                    }
                }
                None => {
                    return Err(PyValueError::new_err(format!(
                        "observer '{observer}' is not in the body registry; element-based \
                         body '{name}' requires a registry observer"
                    )));
                }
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
        let ctx = self.get();
        let body = ctx.bodies().get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!("Unknown body '{body_name}' — not in body registry"))
        })?;
        ctx.spice()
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
        self.get()
            .spice()
            .pxform_batch(from_frame, to_frame, &times)
            .map_err(to_py_err)
    }

    /// Access the body registry.
    fn bodies(&self) -> PyBodyRegistry {
        PyBodyRegistry {
            inner: self.get().bodies(),
        }
    }

    fn __repr__(&self) -> &'static str {
        "Context()"
    }
}

/// Resolve an observer string to a registry body, accepting either a registry
/// key or a NAIF ID that some registered body carries.
fn resolve_observer_body(
    ctx: &Context<'static>,
    observer: &str,
) -> Option<native_core::environment::bodies::CelestialBody> {
    if let Some(body) = ctx.bodies().get(observer) {
        return Some(body.clone());
    }
    let naif_id: i32 = observer.parse().ok()?;
    ctx.bodies()
        .keys()
        .into_iter()
        .find_map(|key| ctx.bodies().get(key).filter(|b| b.naif_id == naif_id))
        .cloned()
}

const AU_KM: f64 = 149_597_870.7;

/// Parse a Keplerian element mapping: `sma_km` xor `sma_au`, plus `ecc`,
/// `inc_deg`, `raan_deg`, `aop_deg`, `mean_anomaly_deg`.
fn parse_keplerian_elements(
    dict: &Bound<'_, PyDict>,
) -> PyResult<native_core::dynamics::transfers::kepler::MeanOrbitalElements> {
    fn optional(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<f64>> {
        dict.get_item(key)?
            .map(|value| value.extract::<f64>())
            .transpose()
            .map_err(|_| PyValueError::new_err(format!("elements['{key}'] must be a number")))
    }
    fn required(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<f64> {
        optional(dict, key)?
            .ok_or_else(|| PyValueError::new_err(format!("elements missing required key '{key}'")))
    }

    let sma_km = match (optional(dict, "sma_km")?, optional(dict, "sma_au")?) {
        (Some(km), None) => km,
        (None, Some(au)) => au * AU_KM,
        (Some(_), Some(_)) => {
            return Err(PyValueError::new_err(
                "elements must provide exactly one of 'sma_km' or 'sma_au'",
            ));
        }
        (None, None) => {
            return Err(PyValueError::new_err(
                "elements must provide 'sma_km' or 'sma_au'",
            ));
        }
    };
    let ecc = required(dict, "ecc")?;
    let inc = required(dict, "inc_deg")?.to_radians();
    let raan = required(dict, "raan_deg")?.to_radians();
    let aop = required(dict, "aop_deg")?.to_radians();
    let mean_anomaly = required(dict, "mean_anomaly_deg")?.to_radians();

    for (label, value) in [
        ("sma", sma_km),
        ("ecc", ecc),
        ("inc_deg", inc),
        ("raan_deg", raan),
        ("aop_deg", aop),
        ("mean_anomaly_deg", mean_anomaly),
    ] {
        if !value.is_finite() {
            return Err(PyValueError::new_err(format!(
                "elements['{label}'] must be finite"
            )));
        }
    }

    Ok(
        native_core::dynamics::transfers::kepler::MeanOrbitalElements::new(
            sma_km,
            ecc,
            inc,
            raan,
            aop,
            mean_anomaly,
        ),
    )
}

#[cfg(test)]
mod tests {
    use pyo3::{
        Python,
        types::{PyDict, PyDictMethods},
    };

    use super::PyContext;

    #[test]
    fn add_body_from_elements_registers_and_answers_state_queries() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = PyContext::analytic();
            let elements = PyDict::new(py);
            elements.set_item("sma_au", 1.2).unwrap();
            elements.set_item("ecc", 0.1).unwrap();
            elements.set_item("inc_deg", 5.0).unwrap();
            elements.set_item("raan_deg", 40.0).unwrap();
            elements.set_item("aop_deg", 10.0).unwrap();
            elements.set_item("mean_anomaly_deg", 20.0).unwrap();

            let key = ctx
                .add_body_from_elements("2024 YF4", &elements, 0.0, "sun", 0.0, 0.05, None)
                .expect("registration should succeed");
            assert_eq!(key, "2024_yf4");

            // Observer "10" (Sun) shares the element anchor, so the state is
            // answerable without SPICE ephemeris data even on the analytic
            // backend.
            let state = ctx
                .body_state("2024_yf4", 86_400.0, "10", "ECLIPJ2000")
                .expect("state query should succeed");
            let r = (state[0] * state[0] + state[1] * state[1] + state[2] * state[2]).sqrt();
            const AU_KM: f64 = 149_597_870.7;
            assert!(
                (0.9 * AU_KM..1.5 * AU_KM).contains(&r),
                "heliocentric distance {r} km out of range"
            );
        });
    }

    #[test]
    fn add_body_from_elements_rejects_conflicting_sma_keys() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = PyContext::analytic();
            let elements = PyDict::new(py);
            elements.set_item("sma_au", 1.2).unwrap();
            elements.set_item("sma_km", 1.0e8).unwrap();
            elements.set_item("ecc", 0.1).unwrap();
            elements.set_item("inc_deg", 5.0).unwrap();
            elements.set_item("raan_deg", 40.0).unwrap();
            elements.set_item("aop_deg", 10.0).unwrap();
            elements.set_item("mean_anomaly_deg", 20.0).unwrap();

            assert!(
                ctx.add_body_from_elements("x", &elements, 0.0, "sun", 0.0, 0.0, None)
                    .is_err()
            );
        });
    }

    #[test]
    fn add_body_registers_spice_backed_body_without_kernel() {
        Python::initialize();
        Python::attach(|_py| {
            let ctx = PyContext::analytic();
            let key = ctx
                .add_body("Apophis Test", 2_099_942, 0.0, 0.185, None)
                .expect("registration should succeed");
            assert_eq!(key, "apophis_test");
            let registry = ctx.get();
            let body = registry.bodies().get("apophis_test").unwrap();
            assert_eq!(body.naif_id, 2_099_942);
            assert!(body.ephemeris.is_spice());
        });
    }
}
