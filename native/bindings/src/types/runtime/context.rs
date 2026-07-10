use std::sync::{Arc, RwLock};

use native_core::{
    environment::{
        bodies::{BodyStateBatchShape, RegistrationPolicy, global_body_registry},
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability, global_native_spice},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        registration::SpiceBodyRegistrationRequest,
    },
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::{
    modules::environment::bodies::PyBodyRegistry, support::py_errors::to_py_err,
    types::environment::spice_result::SpiceBodyStates,
};

/// Python-visible context wrapping an owned-capable core `Context<'static>`.
///
/// The context is stored behind an `RwLock` so custom bodies can be registered
/// after construction. Each mutation clones the current registry, installs one
/// new `Arc` snapshot, and drops the superseded snapshot when no detached
/// operation still references it.
///
/// This is the **only** site in the crate that touches the global singletons.
/// Every other function receives `&PyContext` as an explicit parameter.
#[pyclass(name = "Context", frozen)]
pub struct PyContext {
    inner: RwLock<Context<'static>>,
}

impl PyContext {
    pub(crate) fn from_context(ctx: Context<'static>) -> Self {
        Self {
            inner: RwLock::new(ctx),
        }
    }

    /// Clone the current core context handles and preserve its exact snapshot.
    pub(crate) fn get(&self) -> Context<'static> {
        self.inner.read().expect("context lock poisoned").clone()
    }

    /// Clone the current registry, apply `mutate`, and swap in the updated
    /// registry. Existing detached operations retain the old `Arc` snapshot.
    fn mutate_registry<T>(
        &self,
        mutate: impl FnOnce(&mut native_core::environment::bodies::BodyRegistry) -> PyResult<T>,
    ) -> PyResult<T> {
        let mut guard = self.inner.write().expect("context lock poisoned");
        let mut registry = guard.bodies().clone();
        let out = mutate(&mut registry)?;
        *guard = guard.replacing_bodies(Arc::new(registry));
        Ok(out)
    }
}

#[derive(Clone, Copy)]
struct AnalyticSpice;

static ANALYTIC_SPICE: AnalyticSpice = AnalyticSpice;

impl SpiceBackend for AnalyticSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::NONE
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Err(LeibnizError::runtime(
            "analytic context does not provide kernel loading",
        ))
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Err(LeibnizError::runtime(
            "analytic context does not provide body-fixed frames",
        ))
    }

    fn pxform(&self, from_frame: &str, to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        }
        Err(LeibnizError::runtime(format!(
            "analytic context cannot transform frame '{from_frame}' to '{to_frame}'"
        )))
    }

    fn sxform(&self, from_frame: &str, to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            return Ok(identity);
        }
        Err(LeibnizError::runtime(format!(
            "analytic context cannot transform frame '{from_frame}' to '{to_frame}'"
        )))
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
    fn new() -> Self {
        let bodies = Arc::new(global_body_registry().clone());
        Self::from_context(Context::with_owned_bodies(&ANALYTIC_SPICE, bodies))
    }

    /// Build a SPICE-free context for analytic dynamics.
    #[staticmethod]
    fn analytic() -> Self {
        Self::new()
    }

    /// Names of the runtime capabilities genuinely supplied by this context.
    fn capabilities(&self) -> Vec<&'static str> {
        let available = self.get().capabilities();
        [
            SpiceCapability::KernelLoading,
            SpiceCapability::EphemerisStates,
            SpiceCapability::FrameTransforms,
            SpiceCapability::TimeConversion,
            SpiceCapability::CoverageQueries,
        ]
        .into_iter()
        .filter(|capability| available.contains(*capability))
        .map(SpiceCapability::as_str)
        .collect()
    }

    /// Build an explicit native-SPICE context.
    ///
    /// Supplying `dll_path` initializes the process-wide native backend first.
    /// Without a path, a backend previously initialized by the host environment
    /// is required.
    #[staticmethod]
    #[pyo3(signature = (dll_path=None))]
    fn spice(dll_path: Option<&str>) -> PyResult<Self> {
        if let Some(dll_path) = dll_path {
            native_core::environment::spice::init_native_spice(std::path::Path::new(dll_path))
                .map_err(to_py_err)?;
        }
        let spice = global_native_spice().map_err(to_py_err)?;
        let bodies = Arc::new(global_body_registry().clone());
        Ok(Self::from_context(Context::with_owned_bodies(
            spice, bodies,
        )))
    }

    /// Load a single SPICE kernel file.
    fn load_kernel(&self, path: &str) -> PyResult<()> {
        self.get().spice().furnsh(path).map_err(to_py_err)
    }

    /// Register a SPICE-backed custom body (e.g. a small body shipped as a
    /// BSP kernel that is not in the built-in catalog).
    ///
    /// When `kernel` is given, the context must explicitly support kernel
    /// loading and coverage queries. The kernel is loaded and validated to
    /// cover `naif_id`, so a wrong ID fails here instead of mid-propagation.
    /// Returns the registry key of the new body.
    #[pyo3(signature = (
        name, *, naif_id, mu_km3_s2 = 0.0, radius_km = 0.0,
        kernel = None, registration_policy = "reject_existing",
    ))]
    fn add_body(
        &self,
        name: &str,
        naif_id: i32,
        mu_km3_s2: f64,
        radius_km: f64,
        kernel: Option<&str>,
        registration_policy: &str,
    ) -> PyResult<String> {
        let policy = parse_registration_policy(registration_policy)?;
        let kernel_paths = kernel
            .into_iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>();
        let ctx = self.get();
        let validated = ctx
            .prepare_spice_body_registration(SpiceBodyRegistrationRequest {
                name,
                naif_id,
                mu_km3_s2,
                radius_km,
                registration_policy: policy,
                kernel_paths: &kernel_paths,
            })
            .and_then(|prepared| prepared.load_and_validate(&ctx))
            .map_err(to_py_err)?;
        self.mutate_registry(move |registry| {
            validated
                .register(registry)
                .map(|key| key.to_string())
                .map_err(to_py_err)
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
        registration_policy = "reject_existing",
    ))]
    #[allow(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn add_body_from_elements(
        &self,
        name: &str,
        elements: &Bound<'_, PyDict>,
        epoch_et: f64,
        center: &str,
        mu_km3_s2: f64,
        radius_km: f64,
        naif_id: Option<i32>,
        registration_policy: &str,
    ) -> PyResult<String> {
        let elements = parse_keplerian_elements(elements)?;
        let policy = parse_registration_policy(registration_policy)?;
        self.mutate_registry(|registry| {
            registry
                .register_keplerian(
                    name, naif_id, mu_km3_s2, radius_km, elements, epoch_et, center, policy,
                )
                .map(|key| key.to_string())
                .map_err(to_py_err)
        })
    }

    /// Register a custom Earth-orbiting body from a two-line element set,
    /// propagated with SGP4. Returns the registry key of the new body.
    #[pyo3(signature = (
        name, line1, line2, *, mu_km3_s2 = 0.0, radius_km = 0.0,
        naif_id = None, registration_policy = "reject_existing",
    ))]
    fn add_body_from_tle(
        &self,
        name: &str,
        line1: &str,
        line2: &str,
        mu_km3_s2: f64,
        radius_km: f64,
        naif_id: Option<i32>,
        registration_policy: &str,
    ) -> PyResult<String> {
        let source = native_core::environment::bodies::TleSource::from_lines(
            line1,
            line2,
            Some(self.get().spice()),
        )
        .map_err(to_py_err)?;
        let policy = parse_registration_policy(registration_policy)?;
        self.mutate_registry(|registry| {
            registry
                .register_tle(name, naif_id, mu_km3_s2, radius_km, source, policy)
                .map(|key| key.to_string())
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
        let _shape = BodyStateBatchShape::new(names.len(), times.len()).map_err(to_py_err)?;
        if let Some((index, time)) = times
            .iter()
            .copied()
            .enumerate()
            .find(|(_, time)| !time.is_finite())
        {
            return Err(PyValueError::new_err(format!(
                "body-state batch time at index {index} must be finite, got {time}"
            )));
        }
        let ctx = self.get();
        let n_times = times.len();
        let observer_body = resolve_observer_body(&ctx, observer);
        let mut out_names = Vec::with_capacity(names.len());
        let mut all_rows = Vec::with_capacity(names.len());

        let mut canonical_names = std::collections::HashSet::with_capacity(names.len());
        for name in &names {
            let body = ctx.bodies().get(name).ok_or_else(|| {
                PyValueError::new_err(format!("Unknown body '{name}' — not in body registry"))
            })?;
            if !canonical_names.insert(body.key.clone()) {
                return Err(PyValueError::new_err(format!(
                    "body-state batch contains duplicate body '{}'",
                    body.key
                )));
            }
        }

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
            inner: self.get().bodies_arc(),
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
        .find_map(|key| {
            ctx.bodies()
                .get_by_key(key)
                .filter(|body| body.naif_id == naif_id)
        })
        .cloned()
}

const AU_KM: f64 = 149_597_870.7;

fn parse_registration_policy(value: &str) -> PyResult<RegistrationPolicy> {
    match value {
        "reject_existing" => Ok(RegistrationPolicy::RejectExisting),
        "replace_explicit" => Ok(RegistrationPolicy::ReplaceExplicit),
        _ => Err(PyValueError::new_err(format!(
            "registration_policy must be 'reject_existing' or 'replace_explicit', got '{value}'"
        ))),
    }
}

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

    native_core::dynamics::transfers::kepler::MeanOrbitalElements::new(
        sma_km,
        ecc,
        inc,
        raan,
        aop,
        mean_anomaly,
    )
    .map_err(to_py_err)
}

#[cfg(test)]
mod tests {
    use std::sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    };

    use native_core::{
        environment::{
            bodies::{BodyRegistry, MAX_BODY_STATE_BATCH_BODIES, MAX_BODY_STATE_BATCH_STATES},
            spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
        },
    };
    use pyo3::{
        Python,
        types::{PyDict, PyDictMethods},
    };

    use super::PyContext;

    const CUSTOM_BODY_PARITY_CASES: &str =
        include_str!("../../../../../validation/cases/custom_body_registration.json");

    #[derive(Clone, Copy)]
    enum CoverageResult {
        Present,
        Empty,
        Error,
    }

    #[derive(Default)]
    struct BackendCalls {
        operations: AtomicUsize,
        kernel_loads: AtomicUsize,
        coverage_queries: AtomicUsize,
    }

    struct RegistrationSpice {
        capabilities: SpiceCapabilities,
        coverage: CoverageResult,
        calls: Arc<BackendCalls>,
    }

    impl RegistrationSpice {
        fn called(&self) {
            self.calls.operations.fetch_add(1, Ordering::SeqCst);
        }
    }

    impl SpiceBackend for RegistrationSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            self.capabilities
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            self.called();
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            self.called();
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            self.called();
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            self.called();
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
            self.called();
            Ok([0.0; 6])
        }

        fn furnsh(&self, _path: &str) -> LeibnizResult<()> {
            self.called();
            self.calls.kernel_loads.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn spk_coverage(
            &self,
            _kernel_paths: &[String],
            _spice_id: i32,
        ) -> LeibnizResult<Vec<(f64, f64)>> {
            self.called();
            self.calls.coverage_queries.fetch_add(1, Ordering::SeqCst);
            match self.coverage {
                CoverageResult::Present => Ok(vec![(0.0, 1.0)]),
                CoverageResult::Empty => Ok(Vec::new()),
                CoverageResult::Error => Err(LeibnizError::runtime("coverage query failed")),
            }
        }
    }

    fn registration_context_with_capabilities(
        capabilities: SpiceCapabilities,
        coverage: CoverageResult,
    ) -> (PyContext, Arc<BackendCalls>) {
        let calls = Arc::new(BackendCalls::default());
        let spice: Arc<dyn SpiceBackend> = Arc::new(RegistrationSpice {
            capabilities,
            coverage,
            calls: Arc::clone(&calls),
        });
        (
            PyContext::from_context(Context::from_owned(
                spice,
                Arc::new(BodyRegistry::default_solar_system()),
            )),
            calls,
        )
    }

    fn registration_context(coverage: CoverageResult) -> (PyContext, Arc<BackendCalls>) {
        registration_context_with_capabilities(
            SpiceCapabilities::only(SpiceCapability::EphemerisStates)
                .with(SpiceCapability::KernelLoading)
                .with(SpiceCapability::CoverageQueries),
            coverage,
        )
    }

    fn ephemeris_context() -> PyContext {
        registration_context(CoverageResult::Error).0
    }

    #[test]
    fn analytic_context_rejects_capabilities_and_cross_frame_transforms() {
        let ctx = PyContext::analytic();
        let ctx = ctx.get();

        assert!(
            ctx.require_capability(SpiceCapability::FrameTransforms)
                .is_err()
        );
        assert!(ctx.spice().pxform("J2000", "IAU_EARTH", 0.0).is_err());
        assert!(ctx.spice().sxform("J2000", "IAU_EARTH", 0.0).is_err());
        assert_eq!(
            ctx.spice()
                .pxform("J2000", "j2000", 0.0)
                .expect("same-frame transform is an identity"),
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
    }

    #[test]
    fn body_state_batch_rejects_aggregate_product_before_backend_work() {
        Python::initialize();
        let (ctx, calls) = registration_context(CoverageResult::Present);
        let names = vec!["earth".to_string(); MAX_BODY_STATE_BATCH_BODIES];
        let times = vec![0.0; MAX_BODY_STATE_BATCH_STATES / MAX_BODY_STATE_BATCH_BODIES + 1];

        let error = ctx
            .body_states_batch(names, times, "sun", "J2000")
            .expect_err("limit-plus-one body-by-time product must fail before provider work");

        assert!(error.to_string().contains("exceeding the supported limit"));
        assert_eq!(calls.operations.load(Ordering::SeqCst), 0);
    }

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
                .add_body_from_elements(
                    "2024 YF4",
                    &elements,
                    0.0,
                    "sun",
                    0.0,
                    0.05,
                    None,
                    "reject_existing",
                )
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
                ctx.add_body_from_elements(
                    "x",
                    &elements,
                    0.0,
                    "sun",
                    0.0,
                    0.0,
                    None,
                    "reject_existing",
                )
                .is_err()
            );
        });
    }

    #[test]
    fn python_element_registration_delegates_conic_invariants_to_core() {
        Python::initialize();
        Python::attach(|py| {
            for (name, sma_km, eccentricity, expected) in [
                ("elliptic_bad_sign", -7_000.0, 0.2, "elliptic"),
                ("hyperbolic_bad_sign", 7_000.0, 1.2, "hyperbolic"),
                ("parabolic", 7_000.0, 1.0, "parabolic"),
                ("non_finite", f64::NAN, 0.2, "finite"),
            ] {
                let ctx = PyContext::analytic();
                let elements = PyDict::new(py);
                elements.set_item("sma_km", sma_km).unwrap();
                elements.set_item("ecc", eccentricity).unwrap();
                elements.set_item("inc_deg", 5.0).unwrap();
                elements.set_item("raan_deg", 40.0).unwrap();
                elements.set_item("aop_deg", 10.0).unwrap();
                elements.set_item("mean_anomaly_deg", 20.0).unwrap();

                let error = ctx
                    .add_body_from_elements(
                        name,
                        &elements,
                        0.0,
                        "sun",
                        0.0,
                        0.0,
                        None,
                        "reject_existing",
                    )
                    .expect_err("invalid conic elements must not cross the Python boundary");

                assert!(
                    error.to_string().contains(expected),
                    "'{error}' should identify {expected}"
                );
                assert!(ctx.get().bodies().get(name).is_none());
            }
        });
    }

    #[test]
    fn analytic_context_rejects_spice_body_registration_without_ephemeris_capability() {
        Python::initialize();
        Python::attach(|_py| {
            let ctx = PyContext::analytic();
            let error = ctx
                .add_body(
                    "Apophis Test",
                    2_099_942,
                    0.0,
                    0.185,
                    None,
                    "reject_existing",
                )
                .expect_err("analytic contexts must reject SPICE-backed bodies");

            assert!(error.to_string().contains("ephemeris states"));
            assert!(ctx.get().bodies().get("apophis_test").is_none());
        });
    }

    #[test]
    fn callable_none_context_rejects_spice_registration_before_backend_call_or_snapshot_swap() {
        Python::initialize();
        Python::attach(|_py| {
            let (ctx, calls) = registration_context_with_capabilities(
                SpiceCapabilities::NONE,
                CoverageResult::Present,
            );
            let before = ctx.get();

            let error = ctx
                .add_body(
                    "Callable Analytic Probe",
                    9_123_399,
                    0.0,
                    1.0,
                    None,
                    "reject_existing",
                )
                .expect_err("NONE-capability context must reject registration");

            assert!(error.to_string().contains("ephemeris states"));
            assert_eq!(calls.operations.load(Ordering::SeqCst), 0);
            assert!(before.bodies().get("callable_analytic_probe").is_none());
            assert!(ctx.get().bodies().get("callable_analytic_probe").is_none());
            assert!(Arc::ptr_eq(&before.bodies_arc(), &ctx.get().bodies_arc()));
        });
    }

    #[test]
    fn supplied_kernel_coverage_query_failures_are_propagated() {
        Python::initialize();
        Python::attach(|_py| {
            let (ctx, calls) = registration_context(CoverageResult::Error);

            let error = ctx
                .add_body(
                    "Coverage Failure Probe",
                    9_123_400,
                    0.0,
                    1.0,
                    Some("probe.bsp"),
                    "reject_existing",
                )
                .expect_err("coverage-query errors must fail registration");

            assert!(error.to_string().contains("coverage query failed"));
            assert!(ctx.get().bodies().get("coverage_failure_probe").is_none());
            assert_eq!(calls.kernel_loads.load(Ordering::SeqCst), 1);
            assert_eq!(calls.coverage_queries.load(Ordering::SeqCst), 1);
        });
    }

    #[test]
    fn supplied_kernel_without_spk_coverage_is_rejected_before_python_registry_mutation() {
        Python::initialize();
        Python::attach(|_py| {
            let (ctx, calls) = registration_context(CoverageResult::Empty);

            let error = ctx
                .add_body(
                    "Empty Coverage Probe",
                    9_123_401,
                    0.0,
                    1.0,
                    Some("probe.bsp"),
                    "reject_existing",
                )
                .expect_err("empty coverage must fail registration");

            assert!(error.to_string().contains("no SPK coverage"));
            assert!(ctx.get().bodies().get("empty_coverage_probe").is_none());
            assert_eq!(calls.kernel_loads.load(Ordering::SeqCst), 1);
            assert_eq!(calls.coverage_queries.load(Ordering::SeqCst), 1);
        });
    }

    #[test]
    fn supplied_kernel_with_explicit_capabilities_registers_python_body() {
        Python::initialize();
        Python::attach(|_py| {
            let (ctx, calls) = registration_context(CoverageResult::Present);

            let key = ctx
                .add_body(
                    "Capable Probe",
                    9_123_402,
                    0.0,
                    1.0,
                    Some("probe.bsp"),
                    "reject_existing",
                )
                .expect("kernel coverage must permit registration");

            assert_eq!(key, "capable_probe");
            assert!(ctx.get().bodies().get("capable_probe").is_some());
            assert_eq!(calls.kernel_loads.load(Ordering::SeqCst), 1);
            assert_eq!(calls.coverage_queries.load(Ordering::SeqCst), 1);
        });
    }

    #[test]
    fn registry_mutation_installs_a_new_snapshot() {
        Python::initialize();
        Python::attach(|_py| {
            let ctx = ephemeris_context();
            let before = ctx.get();
            assert!(before.bodies().get("snapshot_probe").is_none());

            ctx.add_body(
                "Snapshot Probe",
                9_123_456,
                0.0,
                1.0,
                None,
                "reject_existing",
            )
            .expect("registration should install a replacement snapshot");

            let current = ctx.get();
            assert!(current.bodies().get("snapshot_probe").is_some());
            assert!(
                before.bodies().get("snapshot_probe").is_none(),
                "a previously captured context must retain its immutable registry snapshot"
            );
        });
    }

    #[test]
    fn add_body_rejects_catalog_collision_by_default() {
        Python::initialize();
        Python::attach(|_py| {
            let ctx = ephemeris_context();

            let error = ctx
                .add_body(" Earth ", 399, 1.0, 1.0, None, "reject_existing")
                .expect_err("catalog replacement must be rejected by default");

            assert!(error.to_string().contains("already registered"));
        });
    }

    #[test]
    fn add_body_allows_catalog_collision_only_when_explicit() {
        Python::initialize();
        Python::attach(|_py| {
            let ctx = ephemeris_context();

            ctx.add_body(" Earth ", 399, 1.0, 1.0, None, "replace_explicit")
                .expect("explicit replacement should succeed");

            assert_eq!(ctx.get().bodies().get("earth").unwrap().mu_km3_s2, 1.0);
        });
    }

    #[test]
    fn add_body_rejects_non_finite_physics() {
        Python::initialize();
        Python::attach(|_py| {
            let ctx = ephemeris_context();

            let error = ctx
                .add_body("invalid", 9_000_001, f64::NAN, 1.0, None, "reject_existing")
                .expect_err("NaN gravity must fail");

            assert!(error.to_string().contains("mu_km3_s2"));
        });
    }

    #[test]
    fn binding_custom_body_registration_matches_shared_cli_cases() {
        Python::initialize();
        Python::attach(|_py| {
            let fixture: serde_json::Value = serde_json::from_str(CUSTOM_BODY_PARITY_CASES)
                .expect("parity fixture should parse");
            for case in fixture["cases"].as_array().expect("fixture cases") {
                let id = case["id"].as_str().expect("fixture case id");
                let (ctx, _) = registration_context(CoverageResult::Present);
                let result = ctx.add_body(
                    case["name"].as_str().expect("fixture name"),
                    case["naif_id"].as_i64().expect("fixture NAIF ID") as i32,
                    case["mu_km3_s2"].as_f64().expect("fixture mu"),
                    case["radius_km"].as_f64().expect("fixture radius"),
                    None,
                    case["registration_policy"]
                        .as_str()
                        .expect("fixture registration policy"),
                );
                match case["outcome"].as_str().expect("fixture outcome") {
                    "success" => {
                        let key = result
                            .unwrap_or_else(|error| panic!("case '{id}' should pass: {error}"));
                        assert_eq!(
                            key,
                            case["canonical_key"].as_str().expect("canonical key"),
                            "case '{id}'"
                        );
                    }
                    "error" => {
                        let error = result
                            .err()
                            .unwrap_or_else(|| panic!("case '{id}' should fail"));
                        let needle = case["message_contains"].as_str().expect("message fragment");
                        assert!(
                            error.to_string().contains(needle),
                            "case '{id}' error '{error}' should contain '{needle}'"
                        );
                    }
                    other => panic!("unsupported fixture outcome '{other}'"),
                }
            }
        });
    }
}
