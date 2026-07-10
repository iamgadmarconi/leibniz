//! Runtime wiring: SPICE backend selection and `Context` construction.
//!
//! The `NullSpice` analytic backend is vendored from `examples/rust/src/lib.rs`
//! (which is `publish = false`, so it cannot be depended on as a library). It
//! permits only same-frame identities and rejects ephemeris/frame-dependent
//! work — sufficient for analytic dynamics (two-body, CR3BP) and operations
//! that only need body physical constants from the registry.
//!
//! When `--cspice <dll>` is given, the process-global [`NativeSpiceBackend`] is
//! initialized (after env vars are set from the CLI flags) and used as the
//! `&dyn SpiceBackend` in the [`Context`]. Otherwise the analytic `NullSpice`
//! backend is used.

use std::path::Path;

use leibniz_config::{
    Backend, CliError,
    dto::{CustomBodyEphemerisDto, CustomBodyRegistrationPolicyDto, EnvironmentSetupDto},
};
use native_core::{
    dynamics::transfers::kepler::MeanOrbitalElements,
    environment::{
        bodies::{BodyRegistry, RegistrationPolicy, TleSource},
        spice::{
            NativeSpiceBackend, SpiceBackend, SpiceCapabilities, global_native_spice,
            init_native_spice,
        },
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        registration::SpiceBodyRegistrationRequest,
    },
};

/// One astronomical unit (km); matches the constant used by the bindings.
const AU_KM: f64 = 149_597_870.7;

/// A restricted analytic backend with no SPICE capabilities.
///
/// Use this when an operation only needs the body registry for physical
/// constants (mu, radius, J2, …). Unsupported runtime operations fail instead
/// of returning fabricated transforms or states.
pub struct NullSpice;

impl SpiceBackend for NullSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::NONE
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Err(LeibnizError::runtime(
            "analytic runtime does not provide body-fixed frames",
        ))
    }

    fn pxform(&self, from_frame: &str, to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        }
        Err(LeibnizError::runtime(
            "analytic runtime does not provide cross-frame transforms",
        ))
    }

    fn sxform(&self, from_frame: &str, to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        if !from_frame.eq_ignore_ascii_case(to_frame) {
            return Err(LeibnizError::runtime(
                "analytic runtime does not provide cross-frame transforms",
            ));
        }
        let mut m = [[0.0f64; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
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
            "analytic runtime does not provide ephemeris states",
        ))
    }
}

/// The selected SPICE backend: either the owned analytic [`NullSpice`] or a
/// borrowed reference to the process-global [`NativeSpiceBackend`].
enum SpiceSource {
    /// Owned analytic backend (zero ephemeris, identity frames).
    Null(NullSpice),
    /// Borrowed process-global native backend (`OnceLock`-backed, `'static`).
    Native(&'static NativeSpiceBackend),
    #[cfg(test)]
    Test(std::sync::Arc<dyn SpiceBackend>),
}

impl SpiceSource {
    /// Borrow the active backend as a trait object.
    fn as_backend(&self) -> &dyn SpiceBackend {
        match self {
            SpiceSource::Null(b) => b,
            SpiceSource::Native(b) => *b,
            #[cfg(test)]
            SpiceSource::Test(b) => b.as_ref(),
        }
    }
}

/// Owns the SPICE backend and body registry so a borrowed [`Context`] can be
/// constructed from them with a stable lifetime.
pub struct Runtime {
    spice: SpiceSource,
    bodies: BodyRegistry,
    backend: Backend,
}

impl Runtime {
    /// Build the default analytic runtime (NullSpice + default solar system).
    pub fn null_spice() -> Self {
        Self {
            spice: SpiceSource::Null(NullSpice),
            bodies: BodyRegistry::default_solar_system(),
            backend: Backend::AnalyticOnly,
        }
    }

    /// Borrow a [`Context`] for the lifetime of this runtime.
    pub fn context(&self) -> Context<'_> {
        Context::new(self.spice.as_backend(), &self.bodies)
    }

    /// The capability level of the active backend.
    pub fn backend(&self) -> Backend {
        self.backend
    }

    /// Apply an envelope's environment setup: load extra kernels, then
    /// register custom bodies (kernel-, Keplerian-, or TLE-backed).
    ///
    /// Must be called before [`Runtime::context`] borrows the registry.
    pub fn apply_environment(&mut self, setup: &EnvironmentSetupDto) -> Result<(), CliError> {
        if setup.is_empty() {
            return Ok(());
        }

        // Prepare every SPICE-backed registration before the first backend
        // operation or registry mutation. This makes the capability set an
        // authoritative fail-closed boundary for the whole environment.
        let validated_spice = {
            let context = self.context();
            let prepared_spice = setup
                .custom_bodies
                .iter()
                .map(|body| {
                    if !matches!(&body.ephemeris, CustomBodyEphemerisDto::Spice) {
                        return Ok(None);
                    }
                    let name = body.name.as_str();
                    let naif_id = body.naif_id.ok_or_else(|| {
                        CliError::config(format!(
                            "custom body '{name}': spice-backed bodies require 'naif_id'"
                        ))
                    })?;
                    context
                        .prepare_spice_body_registration(SpiceBodyRegistrationRequest {
                            name,
                            naif_id,
                            mu_km3_s2: body.mu_km3_s2,
                            radius_km: body.radius_km,
                            registration_policy: registration_policy(body.registration_policy),
                            kernel_paths: &setup.kernels,
                        })
                        .map(Some)
                        .map_err(|error| CliError::config(format!("custom body '{name}': {error}")))
                })
                .collect::<Result<Vec<_>, CliError>>()?;

            // The load receipt is proof about this exact capability-gated
            // context. Keep the same context facade through coverage
            // validation, then release its registry borrow before mutation.
            let loaded_kernels = context
                .load_kernel_paths(&setup.kernels)
                .map_err(|error| CliError::config(error.to_string()))?;

            prepared_spice
                .into_iter()
                .zip(&setup.custom_bodies)
                .map(|(prepared, body)| {
                    prepared
                        .map(|prepared| {
                            prepared
                                .validate_loaded_kernel_coverage(&context, &loaded_kernels)
                                .map_err(|error| {
                                    CliError::config(format!(
                                        "custom body '{}': {error}",
                                        body.name
                                    ))
                                })
                        })
                        .transpose()
                })
                .collect::<Result<Vec<_>, CliError>>()?
        };

        for (body, validated_spice) in setup.custom_bodies.iter().zip(validated_spice) {
            let name = body.name.as_str();
            let registration_policy = registration_policy(body.registration_policy);
            match &body.ephemeris {
                CustomBodyEphemerisDto::Spice => {
                    let validated = validated_spice.ok_or_else(|| {
                        CliError::config(format!(
                            "custom body '{name}': SPICE registration preparation was not retained"
                        ))
                    })?;
                    validated.register(&mut self.bodies).map_err(|error| {
                        CliError::config(format!("custom body '{name}': {error}"))
                    })?;
                }
                CustomBodyEphemerisDto::Keplerian {
                    sma_km,
                    sma_au,
                    ecc,
                    inc_deg,
                    raan_deg,
                    aop_deg,
                    mean_anomaly_deg,
                    epoch_et_s,
                    center,
                } => {
                    let sma_km = match (sma_km, sma_au) {
                        (Some(km), None) => *km,
                        (None, Some(au)) => au * AU_KM,
                        _ => {
                            return Err(CliError::config(format!(
                                "custom body '{name}': provide exactly one of 'sma_km' or \
                                 'sma_au'"
                            )));
                        }
                    };
                    let elements = MeanOrbitalElements::new(
                        sma_km,
                        *ecc,
                        inc_deg.to_radians(),
                        raan_deg.to_radians(),
                        aop_deg.to_radians(),
                        mean_anomaly_deg.to_radians(),
                    )
                    .map_err(|err| CliError::config(format!("custom body '{name}': {err}")))?;
                    self.bodies
                        .register_keplerian(
                            name,
                            body.naif_id,
                            body.mu_km3_s2,
                            body.radius_km,
                            elements,
                            *epoch_et_s,
                            center,
                            registration_policy,
                        )
                        .map_err(|err| CliError::config(format!("custom body '{name}': {err}")))?;
                }
                CustomBodyEphemerisDto::Tle { line1, line2 } => {
                    let source = {
                        let context = self.context();
                        TleSource::from_lines(line1, line2, Some(context.spice())).map_err(
                            |error| CliError::config(format!("custom body '{name}': {error}")),
                        )?
                    };
                    self.bodies
                        .register_tle(
                            name,
                            body.naif_id,
                            body.mu_km3_s2,
                            body.radius_km,
                            source,
                            registration_policy,
                        )
                        .map_err(|err| CliError::config(format!("custom body '{name}': {err}")))?;
                }
            }
        }
        Ok(())
    }
}

fn registration_policy(policy: CustomBodyRegistrationPolicyDto) -> RegistrationPolicy {
    match policy {
        CustomBodyRegistrationPolicyDto::RejectExisting => RegistrationPolicy::RejectExisting,
        CustomBodyRegistrationPolicyDto::ReplaceExplicit => RegistrationPolicy::ReplaceExplicit,
    }
}

/// Options controlling which SPICE backend to construct.
///
/// Borrows the flag strings from the long-lived `Cli` so no allocation is
/// required to pass them down to [`build_runtime`].
#[derive(Debug, Clone, Copy, Default)]
pub struct SpiceOptions<'a> {
    /// Path to the CSPICE shared library (`--cspice <dll>`). When `Some`, the
    /// real native SPICE backend is initialized and used.
    pub cspice: Option<&'a str>,
    /// Override kernel directory (`--kernels-dir` => `LEIBNIZ_KERNELS`).
    pub kernels_dir: Option<&'a str>,
    /// Override data directory (`--data-dir` => `LEIBNIZ_DATA`).
    pub data_dir: Option<&'a str>,
    /// NRLMSIS parameter file path (`--nrlmsis-param-file` => `LEIBNIZ_NRLMSIS_PARAM`).
    pub nrlmsis_param_file: Option<&'a str>,
}

/// Set an environment variable from a CLI flag, with precedence flag > existing
/// env. Only overwrites when the flag is provided.
fn set_env_from_flag(var: &str, value: Option<&str>) {
    if let Some(v) = value {
        // SAFETY: the CLI is single-threaded at this point (flags are applied
        // before any SPICE backend or worker threads are constructed), so the
        // process-global env mutation has no concurrent reader.
        unsafe {
            std::env::set_var(var, v);
        }
    }
}

/// Build a runtime according to the requested SPICE options.
///
/// Order matters: env vars are set from the flags FIRST (because the native
/// backend resolves kernel/data/parameter paths from process-global env via an
/// `OnceLock`), and only THEN is the native backend initialized. Without a
/// `--cspice` DLL path the analytic [`NullSpice`] backend is used.
///
/// # Errors
///
/// Returns a [`CliError`] (config kind) when `--cspice` is set but the native
/// SPICE backend cannot be brought up: the CSPICE shared library fails to load,
/// the process-global backend `OnceLock` cannot be resolved, or the standard
/// kernel set fails to load (e.g. a missing/unreachable kernel directory).
pub fn build_runtime(opts: &SpiceOptions) -> Result<Runtime, CliError> {
    // 1. Env-setup first: flag overrides existing env for every provided flag.
    set_env_from_flag("LEIBNIZ_KERNELS", opts.kernels_dir);
    set_env_from_flag("LEIBNIZ_DATA", opts.data_dir);
    set_env_from_flag("LEIBNIZ_NRLMSIS_PARAM", opts.nrlmsis_param_file);

    // 2. Backend selection.
    let Some(dll) = opts.cspice else {
        return Ok(Runtime::null_spice());
    };

    let dll_path = Path::new(dll);
    // `init_native_spice` populates a process-global `OnceLock`. If it is already
    // initialized (e.g. a prior invocation in the same process) the set fails;
    // we fall through to `global_native_spice()` and reuse the existing backend.
    if let Err(err) = init_native_spice(dll_path) {
        // A genuine load failure (missing/invalid DLL) is distinct from an
        // already-initialized OnceLock. Probe the global to tell them apart.
        if global_native_spice().is_err() {
            return Err(spice_config_error(err));
        }
    }

    let backend = global_native_spice().map_err(spice_config_error)?;

    // Eagerly load the standard kernel set so a missing kernel directory is
    // reported now (as an actionable config error) rather than mid-propagation.
    let runtime = Runtime {
        spice: SpiceSource::Native(backend),
        bodies: BodyRegistry::default_solar_system(),
        backend: Backend::Full,
    };
    runtime
        .context()
        .spice()
        .load_kernels()
        .map_err(spice_config_error)?;

    Ok(runtime)
}

/// Translate a SPICE / path-resolver [`LeibnizError`] into an actionable config
/// [`CliError`] that points the user at the relevant flags and env vars.
fn spice_config_error(err: LeibnizError) -> CliError {
    let detail = match &err {
        LeibnizError::Validation(m)
        | LeibnizError::ValueError(m)
        | LeibnizError::Config(m)
        | LeibnizError::Integration(m)
        | LeibnizError::Runtime(m) => m.clone(),
        LeibnizError::DimensionMismatch { .. } => err.to_string(),
        LeibnizError::External(e) => e.to_string(),
    };
    CliError::config(format!(
        "SPICE backend setup failed: {detail}. Check --cspice <cspice-dll> points at a valid \
         CSPICE shared library, and that kernels are reachable via --kernels-dir or \
         LEIBNIZ_KERNELS (or LEIBNIZ_DATA/kernels) and gravity coefficients via LEIBNIZ_DATA"
    ))
}

#[cfg(test)]
mod tests {
    use std::sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    };

    use leibniz_config::dto::{
        CustomBodyDto, CustomBodyEphemerisDto, CustomBodyRegistrationPolicyDto, EnvironmentSetupDto,
    };

    use super::*;

    const CUSTOM_BODY_PARITY_CASES: &str =
        include_str!("../../../validation/cases/custom_body_registration.json");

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

        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            self.called();
            Ok("IAU_TEST".to_string())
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

        fn utc2et(&self, _utcstr: &str) -> LeibnizResult<f64> {
            self.called();
            Ok(0.0)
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

    fn test_runtime(
        capabilities: SpiceCapabilities,
        coverage: CoverageResult,
    ) -> (Runtime, Arc<BackendCalls>) {
        let calls = Arc::new(BackendCalls::default());
        let spice: Arc<dyn SpiceBackend> = Arc::new(RegistrationSpice {
            capabilities,
            coverage,
            calls: Arc::clone(&calls),
        });
        let backend = if capabilities == SpiceCapabilities::NONE {
            Backend::AnalyticOnly
        } else {
            Backend::Full
        };
        (
            Runtime {
                spice: SpiceSource::Test(spice),
                bodies: BodyRegistry::default_solar_system(),
                backend,
            },
            calls,
        )
    }

    fn ephemeris_runtime() -> Runtime {
        test_runtime(
            SpiceCapabilities::only(
                native_core::environment::spice::SpiceCapability::EphemerisStates,
            ),
            CoverageResult::Present,
        )
        .0
    }

    fn spice_dto(name: &str, naif_id: i32) -> CustomBodyDto {
        CustomBodyDto {
            name: name.to_string(),
            naif_id: Some(naif_id),
            mu_km3_s2: 0.0,
            radius_km: 1.0,
            registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
            ephemeris: CustomBodyEphemerisDto::Spice,
        }
    }

    fn parity_case_body(case: &serde_json::Value) -> CustomBodyDto {
        CustomBodyDto {
            name: case["name"].as_str().expect("fixture name").to_string(),
            naif_id: Some(case["naif_id"].as_i64().expect("fixture NAIF ID") as i32),
            mu_km3_s2: case["mu_km3_s2"].as_f64().expect("fixture mu"),
            radius_km: case["radius_km"].as_f64().expect("fixture radius"),
            registration_policy: match case["registration_policy"]
                .as_str()
                .expect("fixture registration policy")
            {
                "reject_existing" => CustomBodyRegistrationPolicyDto::RejectExisting,
                "replace_explicit" => CustomBodyRegistrationPolicyDto::ReplaceExplicit,
                other => panic!("unsupported fixture registration policy '{other}'"),
            },
            ephemeris: CustomBodyEphemerisDto::Spice,
        }
    }

    fn keplerian_dto(name: &str) -> CustomBodyDto {
        CustomBodyDto {
            name: name.to_string(),
            naif_id: None,
            mu_km3_s2: 0.0,
            radius_km: 0.05,
            registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
            ephemeris: CustomBodyEphemerisDto::Keplerian {
                sma_km: None,
                sma_au: Some(1.96),
                ecc: 0.51,
                inc_deg: 8.3,
                raan_deg: 94.3,
                aop_deg: 335.8,
                mean_anomaly_deg: 197.2,
                epoch_et_s: 834_235_200.0,
                center: "sun".to_string(),
            },
        }
    }

    #[test]
    fn apply_environment_registers_keplerian_body() {
        let mut rt = Runtime::null_spice();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![keplerian_dto("2024 YF4")],
        };
        rt.apply_environment(&setup).expect("apply should succeed");
        let ctx = rt.context();
        let body = ctx.bodies().get("2024_yf4").expect("body registered");
        assert!(!body.ephemeris.is_spice());
    }

    #[test]
    fn apply_environment_registers_tle_body_with_time_conversion_capability() {
        let mut rt = test_runtime(
            SpiceCapabilities::only(
                native_core::environment::spice::SpiceCapability::TimeConversion,
            ),
            CoverageResult::Present,
        )
        .0;
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: "testsat".to_string(),
                naif_id: None,
                mu_km3_s2: 0.0,
                radius_km: 0.0,
                registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
                ephemeris: CustomBodyEphemerisDto::Tle {
                    line1: "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998"
                        .to_string(),
                    line2: "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574"
                        .to_string(),
                },
            }],
        };
        rt.apply_environment(&setup).expect("apply should succeed");
        assert!(rt.context().bodies().get("testsat").is_some());
    }

    #[test]
    fn analytic_environment_rejects_tle_without_time_conversion_before_mutation() {
        let mut rt = Runtime::null_spice();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: "testsat".to_string(),
                naif_id: None,
                mu_km3_s2: 0.0,
                radius_km: 0.0,
                registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
                ephemeris: CustomBodyEphemerisDto::Tle {
                    line1: "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998"
                        .to_string(),
                    line2: "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574"
                        .to_string(),
                },
            }],
        };

        let error = rt
            .apply_environment(&setup)
            .expect_err("analytic runtime must not approximate supplied-backend TLE time");
        assert!(error.to_string().contains("time conversion"));
        assert!(rt.context().bodies().get("testsat").is_none());
    }

    #[test]
    fn apply_environment_rejects_spice_body_without_naif_id() {
        let mut rt = Runtime::null_spice();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: "mystery".to_string(),
                naif_id: None,
                mu_km3_s2: 0.0,
                radius_km: 0.0,
                registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
                ephemeris: CustomBodyEphemerisDto::Spice,
            }],
        };
        assert!(rt.apply_environment(&setup).is_err());
    }

    #[test]
    fn apply_environment_rejects_ambiguous_sma() {
        let mut rt = Runtime::null_spice();
        let mut dto = keplerian_dto("x");
        if let CustomBodyEphemerisDto::Keplerian { sma_km, .. } = &mut dto.ephemeris {
            *sma_km = Some(1.0e8);
        }
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![dto],
        };
        assert!(rt.apply_environment(&setup).is_err());
    }

    #[test]
    fn apply_environment_delegates_keplerian_conic_validation_to_core() {
        for (name, sma, eccentricity, expected) in [
            ("bad_ellipse", -7_000.0, 0.2, "elliptic"),
            ("bad_hyperbola", 7_000.0, 1.2, "hyperbolic"),
            ("parabola", 7_000.0, 1.0, "parabolic"),
        ] {
            let mut runtime = Runtime::null_spice();
            let mut body = keplerian_dto(name);
            if let CustomBodyEphemerisDto::Keplerian {
                sma_km,
                sma_au,
                ecc,
                ..
            } = &mut body.ephemeris
            {
                *sma_km = Some(sma);
                *sma_au = None;
                *ecc = eccentricity;
            }
            let error = runtime
                .apply_environment(&EnvironmentSetupDto {
                    kernels: vec![],
                    custom_bodies: vec![body],
                })
                .expect_err("invalid conics must fail before CLI registry mutation");

            assert!(
                error.to_string().contains(expected),
                "'{error}' should identify {expected}"
            );
            assert!(runtime.context().bodies().get(name).is_none());
        }
    }

    #[test]
    fn apply_environment_rejects_catalog_collision_by_default() {
        let mut rt = ephemeris_runtime();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: " Earth ".to_string(),
                naif_id: Some(399),
                mu_km3_s2: 1.0,
                radius_km: 1.0,
                registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
                ephemeris: CustomBodyEphemerisDto::Spice,
            }],
        };

        assert!(rt.apply_environment(&setup).is_err());
    }

    #[test]
    fn apply_environment_permits_catalog_collision_only_when_explicit() {
        let mut rt = ephemeris_runtime();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: " Earth ".to_string(),
                naif_id: Some(399),
                mu_km3_s2: 1.0,
                radius_km: 1.0,
                registration_policy: CustomBodyRegistrationPolicyDto::ReplaceExplicit,
                ephemeris: CustomBodyEphemerisDto::Spice,
            }],
        };

        rt.apply_environment(&setup)
            .expect("explicit catalog replacement should succeed");

        assert_eq!(rt.context().bodies().get("earth").unwrap().mu_km3_s2, 1.0);
    }

    #[test]
    fn apply_environment_rejects_non_finite_custom_body_physics() {
        let mut rt = ephemeris_runtime();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: "test".to_string(),
                naif_id: Some(9_000_001),
                mu_km3_s2: f64::NAN,
                radius_km: 1.0,
                registration_policy: CustomBodyRegistrationPolicyDto::RejectExisting,
                ephemeris: CustomBodyEphemerisDto::Spice,
            }],
        };

        assert!(rt.apply_environment(&setup).is_err());
    }

    #[test]
    fn custom_body_registration_matches_shared_cli_python_cases() {
        let fixture: serde_json::Value =
            serde_json::from_str(CUSTOM_BODY_PARITY_CASES).expect("parity fixture should parse");
        for case in fixture["cases"].as_array().expect("fixture cases") {
            let id = case["id"].as_str().expect("fixture case id");
            let mut runtime = ephemeris_runtime();
            let setup = EnvironmentSetupDto {
                kernels: vec![],
                custom_bodies: vec![parity_case_body(case)],
            };
            match case["outcome"].as_str().expect("fixture outcome") {
                "success" => {
                    runtime
                        .apply_environment(&setup)
                        .unwrap_or_else(|error| panic!("case '{id}' should succeed: {error}"));
                    let key = case["canonical_key"].as_str().expect("canonical key");
                    assert!(runtime.context().bodies().get(key).is_some(), "case '{id}'");
                }
                "error" => {
                    let error = match runtime.apply_environment(&setup) {
                        Ok(()) => panic!("case '{id}' should fail"),
                        Err(error) => error,
                    };
                    let needle = case["message_contains"]
                        .as_str()
                        .expect("error-message fragment");
                    assert!(
                        error.to_string().contains(needle),
                        "case '{id}' error '{error}' should contain '{needle}'"
                    );
                }
                other => panic!("unsupported fixture outcome '{other}'"),
            }
        }
    }

    #[test]
    fn analytic_runtime_rejects_spice_body_registration_before_mutation_or_backend_call() {
        let (mut runtime, calls) = test_runtime(SpiceCapabilities::NONE, CoverageResult::Present);
        let original_len = runtime.context().bodies().len();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![spice_dto("analytic probe", 9_100_001)],
        };

        let error = runtime
            .apply_environment(&setup)
            .expect_err("NONE-capability runtime must reject a SPICE-backed body");

        assert!(error.to_string().contains("ephemeris states"));
        assert_eq!(calls.operations.load(Ordering::SeqCst), 0);
        assert_eq!(runtime.context().bodies().len(), original_len);
        assert!(runtime.context().bodies().get("analytic_probe").is_none());
    }

    #[test]
    fn environment_kernels_require_kernel_loading_before_backend_call() {
        let capabilities = SpiceCapabilities::only(
            native_core::environment::spice::SpiceCapability::EphemerisStates,
        );
        let (mut runtime, calls) = test_runtime(capabilities, CoverageResult::Present);
        let setup = EnvironmentSetupDto {
            kernels: vec!["probe.bsp".to_string()],
            custom_bodies: vec![],
        };

        let error = runtime
            .apply_environment(&setup)
            .expect_err("kernel loading must require an explicit capability");

        assert!(error.to_string().contains("kernel loading"));
        assert_eq!(calls.operations.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn spk_coverage_failure_is_propagated_before_cli_registry_mutation() {
        let (mut runtime, calls) = test_runtime(SpiceCapabilities::ALL, CoverageResult::Error);
        let original_len = runtime.context().bodies().len();
        let setup = EnvironmentSetupDto {
            kernels: vec!["probe.bsp".to_string()],
            custom_bodies: vec![spice_dto("coverage failure probe", 9_100_002)],
        };

        let error = runtime
            .apply_environment(&setup)
            .expect_err("coverage-query failure must propagate");

        assert!(error.to_string().contains("coverage query failed"));
        assert_eq!(calls.kernel_loads.load(Ordering::SeqCst), 1);
        assert_eq!(calls.coverage_queries.load(Ordering::SeqCst), 1);
        assert_eq!(runtime.context().bodies().len(), original_len);
        assert!(
            runtime
                .context()
                .bodies()
                .get("coverage_failure_probe")
                .is_none()
        );
    }

    #[test]
    fn empty_spk_coverage_is_rejected_before_cli_registry_mutation() {
        let (mut runtime, calls) = test_runtime(SpiceCapabilities::ALL, CoverageResult::Empty);
        let original_len = runtime.context().bodies().len();
        let setup = EnvironmentSetupDto {
            kernels: vec!["probe.bsp".to_string()],
            custom_bodies: vec![spice_dto("empty coverage probe", 9_100_003)],
        };

        let error = runtime
            .apply_environment(&setup)
            .expect_err("empty coverage must reject registration");

        assert!(error.to_string().contains("no SPK coverage"));
        assert_eq!(calls.kernel_loads.load(Ordering::SeqCst), 1);
        assert_eq!(calls.coverage_queries.load(Ordering::SeqCst), 1);
        assert_eq!(runtime.context().bodies().len(), original_len);
        assert!(
            runtime
                .context()
                .bodies()
                .get("empty_coverage_probe")
                .is_none()
        );
    }

    #[test]
    fn explicit_spice_capabilities_load_verify_and_register_cli_body() {
        let (mut runtime, calls) = test_runtime(SpiceCapabilities::ALL, CoverageResult::Present);
        let setup = EnvironmentSetupDto {
            kernels: vec!["probe.bsp".to_string()],
            custom_bodies: vec![spice_dto("capable probe", 9_100_004)],
        };

        runtime
            .apply_environment(&setup)
            .expect("explicit capabilities and coverage must register the body");

        assert_eq!(calls.kernel_loads.load(Ordering::SeqCst), 1);
        assert_eq!(calls.coverage_queries.load(Ordering::SeqCst), 1);
        assert!(runtime.context().bodies().get("capable_probe").is_some());
    }
}
