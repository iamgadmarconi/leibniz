//! Runtime wiring: SPICE backend selection and `Context` construction.
//!
//! The `NullSpice` analytic backend is vendored from `examples/rust/src/lib.rs`
//! (which is `publish = false`, so it cannot be depended on as a library). It
//! returns identity transforms and zero ephemeris states — sufficient for
//! analytic dynamics (two-body, CR3BP) and anything that only needs body
//! physical constants from the registry.
//!
//! When `--cspice <dll>` is given, the process-global [`NativeSpiceBackend`] is
//! initialized (after env vars are set from the CLI flags) and used as the
//! `&dyn SpiceBackend` in the [`Context`]. Otherwise the analytic `NullSpice`
//! backend is used.

use std::path::Path;

use leibniz_config::{
    Backend, CliError,
    dto::{CustomBodyEphemerisDto, EnvironmentSetupDto},
};
use native_core::{
    dynamics::transfers::kepler::MeanOrbitalElements,
    environment::{
        bodies::{BodyPhysicalData, BodyRegistry, CelestialBody, EphemerisSource, TleSource},
        spice::{NativeSpiceBackend, SpiceBackend, global_native_spice, init_native_spice},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// One astronomical unit (km); matches the constant used by the bindings.
const AU_KM: f64 = 149_597_870.7;

/// A SPICE backend that returns identity transforms and zero-state vectors.
///
/// Vendored from `examples/rust/src/lib.rs`. Use this when an operation only
/// needs the body registry for physical constants (mu, radius, J2, …) and does
/// not require real ephemeris data.
pub struct NullSpice;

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
        Ok([0.0; 6])
    }
}

/// The selected SPICE backend: either the owned analytic [`NullSpice`] or a
/// borrowed reference to the process-global [`NativeSpiceBackend`].
enum SpiceSource {
    /// Owned analytic backend (zero ephemeris, identity frames).
    Null(NullSpice),
    /// Borrowed process-global native backend (`OnceLock`-backed, `'static`).
    Native(&'static NativeSpiceBackend),
}

impl SpiceSource {
    /// Borrow the active backend as a trait object.
    fn as_backend(&self) -> &dyn SpiceBackend {
        match self {
            SpiceSource::Null(b) => b,
            SpiceSource::Native(b) => *b,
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
        let spice = self.spice.as_backend();

        for path in &setup.kernels {
            spice.furnsh(path).map_err(|err| {
                CliError::config(format!("failed to load kernel '{path}': {err}"))
            })?;
        }

        for body in &setup.custom_bodies {
            let name = body.name.as_str();
            match &body.ephemeris {
                CustomBodyEphemerisDto::Spice => {
                    let naif_id = body.naif_id.ok_or_else(|| {
                        CliError::config(format!(
                            "custom body '{name}': spice-backed bodies require 'naif_id'"
                        ))
                    })?;
                    if !setup.kernels.is_empty() {
                        // Best-effort coverage check — backends without SPK
                        // coverage support (analytic) skip it.
                        if let Ok(coverage) = spice.spk_coverage(&setup.kernels, naif_id) {
                            if coverage.is_empty() {
                                return Err(CliError::config(format!(
                                    "custom body '{name}': no SPK coverage for NAIF ID \
                                     {naif_id} in the listed kernels"
                                )));
                            }
                        }
                    }
                    let key = name.trim().to_ascii_lowercase().replace(' ', "_");
                    if key.is_empty() {
                        return Err(CliError::config("custom body name must not be empty"));
                    }
                    self.bodies.register(CelestialBody {
                        key,
                        name: name.trim().to_string(),
                        naif_id,
                        mu_km3_s2: body.mu_km3_s2,
                        radius_km: body.radius_km,
                        physical: BodyPhysicalData::default(),
                        ephemeris: EphemerisSource::Spice,
                    });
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
                    );
                    self.bodies
                        .register_keplerian(
                            name,
                            body.naif_id,
                            body.mu_km3_s2,
                            body.radius_km,
                            elements,
                            *epoch_et_s,
                            center,
                        )
                        .map_err(|err| CliError::config(format!("custom body '{name}': {err}")))?;
                }
                CustomBodyEphemerisDto::Tle { line1, line2 } => {
                    let source = TleSource::from_lines(line1, line2, Some(spice))
                        .map_err(|err| CliError::config(format!("custom body '{name}': {err}")))?;
                    self.bodies
                        .register_tle(name, body.naif_id, body.mu_km3_s2, body.radius_km, source)
                        .map_err(|err| CliError::config(format!("custom body '{name}': {err}")))?;
                }
            }
        }
        Ok(())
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
    backend.load_kernels().map_err(spice_config_error)?;

    Ok(Runtime {
        spice: SpiceSource::Native(backend),
        bodies: BodyRegistry::default_solar_system(),
        backend: Backend::Full,
    })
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
    use leibniz_config::dto::{CustomBodyDto, CustomBodyEphemerisDto, EnvironmentSetupDto};

    use super::*;

    fn keplerian_dto(name: &str) -> CustomBodyDto {
        CustomBodyDto {
            name: name.to_string(),
            naif_id: None,
            mu_km3_s2: 0.0,
            radius_km: 0.05,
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
    fn apply_environment_registers_tle_body() {
        let mut rt = Runtime::null_spice();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: "testsat".to_string(),
                naif_id: None,
                mu_km3_s2: 0.0,
                radius_km: 0.0,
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
    fn apply_environment_rejects_spice_body_without_naif_id() {
        let mut rt = Runtime::null_spice();
        let setup = EnvironmentSetupDto {
            kernels: vec![],
            custom_bodies: vec![CustomBodyDto {
                name: "mystery".to_string(),
                naif_id: None,
                mu_km3_s2: 0.0,
                radius_km: 0.0,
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
}
