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

use leibniz_config::{Backend, CliError};
use native_core::{
    environment::{
        bodies::BodyRegistry,
        spice::{NativeSpiceBackend, SpiceBackend, global_native_spice, init_native_spice},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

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
