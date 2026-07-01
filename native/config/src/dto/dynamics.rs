//! Serde mirror DTOs for the dynamics-analysis operations `correct` and
//! `continuation`.
//!
//! These mirror the public request/spec surface of
//! [`native_core::dynamics::correctors`] and
//! [`native_core::dynamics::continuation`]. As with every DTO in this crate,
//! only string-enum parsing happens here; all structural validation is
//! delegated to the core validated constructors (`CorrectionRequest::from_spec`
//! and `ContinuationRequest::from_spec`).
//!
//! Both domains speak the CR3BP periodic-orbit representation only (the core
//! `CorrectionSpec` / `ContinuationSpec` enums each currently have a single
//! `Cr3bpPeriodicOrbit` variant). The CR3BP mass ratio `mu` is drawn from the
//! shared [`Cr3bpSystemDto`] (so a named system resolves it), matching the rest
//! of the CR3BP surface, rather than being passed as a bare number.

use serde::Deserialize;

use native_core::dynamics::correctors::types::{
    ConvergenceOptions, Cr3bpPeriodicOrbitCorrectionSpec, LineSearchOptions,
};
use native_core::dynamics::dynamics::variational::StmPropagationOptions;
use native_core::dynamics::integrators::fixed_step::FixedStepMethod;
use native_core::dynamics::poincare::singlehit::SingleHitSearchSpec;
use native_core::dynamics::continuation::types::{
    ContinuationDiagnosticsOptions, ContinuationParameterSelector, ContinuationPredictor,
    Cr3bpPeriodicOrbitContinuationSpec, PseudoArclengthOptions,
};

use crate::dto::cr3bp::{Cr3bpPeriodicOrbitFamilyDto, Cr3bpSystemDto};
use crate::error::CliError;

// ── Shared sub-specs (correction options) ─────────────────────────────────────

/// Fixed-step Runge-Kutta method for the state-transition-matrix propagation.
///
/// Mirror of the fixed-step subset of [`FixedStepMethod`] that the corrector's
/// STM propagation accepts (`rk4` | `rk6` | `rk8`). The core request validates
/// that only these three are used.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum FixedStepMethodDto {
    /// Classic 4th-order Runge-Kutta.
    Rk4,
    /// 6th-order Runge-Kutta.
    Rk6,
    /// 8th-order Runge-Kutta.
    Rk8,
}

impl FixedStepMethodDto {
    pub(crate) fn into_core(self) -> FixedStepMethod {
        match self {
            FixedStepMethodDto::Rk4 => FixedStepMethod::Rk4,
            FixedStepMethodDto::Rk6 => FixedStepMethod::Rk6,
            FixedStepMethodDto::Rk8 => FixedStepMethod::Rk8,
        }
    }
}

fn default_stm_method() -> FixedStepMethodDto {
    FixedStepMethodDto::Rk4
}

fn default_stm_steps() -> usize {
    2000
}

/// Mirror of [`StmPropagationOptions`]. Defaults match the core `Default`.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct StmPropagationOptionsDto {
    /// Fixed-step Runge-Kutta method (`rk4` | `rk6` | `rk8`).
    #[serde(default = "default_stm_method")]
    pub method: FixedStepMethodDto,
    /// Number of fixed integration steps.
    #[serde(default = "default_stm_steps")]
    pub steps: usize,
}

impl Default for StmPropagationOptionsDto {
    fn default() -> Self {
        Self {
            method: default_stm_method(),
            steps: default_stm_steps(),
        }
    }
}

impl StmPropagationOptionsDto {
    pub(crate) fn into_core(self) -> StmPropagationOptions {
        StmPropagationOptions {
            method: self.method.into_core(),
            steps: self.steps,
        }
    }
}

fn default_convergence_max_attempts() -> usize {
    50
}

fn default_convergence_tol() -> f64 {
    1.0e-12
}

fn default_convergence_max_delta() -> Option<f64> {
    Some(1.0e-2)
}

fn default_convergence_fd_step() -> f64 {
    1.0e-8
}

/// Mirror of [`ConvergenceOptions`]. Defaults match the core `Default`.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ConvergenceOptionsDto {
    /// Maximum Newton iterations (1..=256 in core).
    #[serde(default = "default_convergence_max_attempts")]
    pub max_attempts: usize,
    /// Residual-norm convergence tolerance.
    #[serde(default = "default_convergence_tol")]
    pub tol: f64,
    /// Optional maximum per-step correction delta magnitude (`null` = unbounded).
    #[serde(default = "default_convergence_max_delta")]
    pub max_delta: Option<f64>,
    /// Finite-difference step for the Jacobian.
    #[serde(default = "default_convergence_fd_step")]
    pub fd_step: f64,
}

impl Default for ConvergenceOptionsDto {
    fn default() -> Self {
        Self {
            max_attempts: default_convergence_max_attempts(),
            tol: default_convergence_tol(),
            max_delta: default_convergence_max_delta(),
            fd_step: default_convergence_fd_step(),
        }
    }
}

impl ConvergenceOptionsDto {
    pub(crate) fn into_core(self) -> ConvergenceOptions {
        ConvergenceOptions {
            max_attempts: self.max_attempts,
            tol: self.tol,
            max_delta: self.max_delta,
            fd_step: self.fd_step,
        }
    }
}

fn default_line_search_enabled() -> bool {
    true
}

fn default_line_search_alpha_reduction() -> f64 {
    0.5
}

fn default_line_search_min_alpha() -> f64 {
    1.0e-4
}

fn default_line_search_armijo_c() -> f64 {
    0.1
}

/// Mirror of [`LineSearchOptions`]. Defaults match the core `Default`
/// (Armijo backtracking).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct LineSearchOptionsDto {
    /// Whether Armijo backtracking is applied.
    #[serde(default = "default_line_search_enabled")]
    pub enabled: bool,
    /// Step-length reduction factor per rejected step, in `(0, 1)`.
    #[serde(default = "default_line_search_alpha_reduction")]
    pub alpha_reduction: f64,
    /// Minimum step length before the line search gives up, in `(0, 1]`.
    #[serde(default = "default_line_search_min_alpha")]
    pub min_alpha: f64,
    /// Armijo sufficient-decrease constant, in `(0, 1)`.
    #[serde(default = "default_line_search_armijo_c")]
    pub armijo_c: f64,
}

impl Default for LineSearchOptionsDto {
    fn default() -> Self {
        Self {
            enabled: default_line_search_enabled(),
            alpha_reduction: default_line_search_alpha_reduction(),
            min_alpha: default_line_search_min_alpha(),
            armijo_c: default_line_search_armijo_c(),
        }
    }
}

impl LineSearchOptionsDto {
    pub(crate) fn into_core(self) -> LineSearchOptions {
        LineSearchOptions {
            enabled: self.enabled,
            alpha_reduction: self.alpha_reduction,
            min_alpha: self.min_alpha,
            armijo_c: self.armijo_c,
        }
    }
}

fn default_event_projection() -> [usize; 2] {
    [0, 1]
}

fn default_event_rtol() -> f64 {
    1.0e-12
}

fn default_event_atol() -> f64 {
    1.0e-12
}

/// `+inf` sentinel matching the core `SingleHitSearchSpec` default `max_step`.
fn default_event_max_step() -> f64 {
    f64::INFINITY
}

fn default_event_min_step() -> f64 {
    1.0e-12
}

fn default_event_max_steps() -> usize {
    1_000_000
}

fn default_event_xtol() -> f64 {
    1.0e-12
}

fn default_event_gtol() -> f64 {
    1.0e-12
}

fn default_event_t0_offset() -> f64 {
    0.15
}

/// Mirror of [`SingleHitSearchSpec`] (the periodic-orbit half-period event
/// search). Defaults match the core `Default`.
///
/// `max_step` accepts a JSON number or `null`; `null` maps to `+inf` (the core
/// default), i.e. no upper bound on the integrator step.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SingleHitSearchSpecDto {
    /// Two state components spanning the event-search projection plane.
    #[serde(default = "default_event_projection")]
    pub projection: [usize; 2],
    /// Integrator relative tolerance.
    #[serde(default = "default_event_rtol")]
    pub rtol: f64,
    /// Integrator absolute tolerance.
    #[serde(default = "default_event_atol")]
    pub atol: f64,
    /// Maximum integrator step; `null` (or omitted) = unbounded (`+inf`).
    #[serde(default)]
    pub max_step: Option<f64>,
    /// Minimum integrator step.
    #[serde(default = "default_event_min_step")]
    pub min_step: f64,
    /// Maximum number of integrator steps.
    #[serde(default = "default_event_max_steps")]
    pub max_steps: usize,
    /// Event-refinement x-tolerance.
    #[serde(default = "default_event_xtol")]
    pub xtol: f64,
    /// Event-refinement g-tolerance.
    #[serde(default = "default_event_gtol")]
    pub gtol: f64,
    /// Initial-time offset (fraction of the guessed half-period) that skips the
    /// trivial crossing at t0.
    #[serde(default = "default_event_t0_offset")]
    pub t0_offset: f64,
}

impl Default for SingleHitSearchSpecDto {
    fn default() -> Self {
        Self {
            projection: default_event_projection(),
            rtol: default_event_rtol(),
            atol: default_event_atol(),
            max_step: None,
            min_step: default_event_min_step(),
            max_steps: default_event_max_steps(),
            xtol: default_event_xtol(),
            gtol: default_event_gtol(),
            t0_offset: default_event_t0_offset(),
        }
    }
}

impl SingleHitSearchSpecDto {
    pub(crate) fn into_core(self) -> SingleHitSearchSpec {
        SingleHitSearchSpec {
            projection: self.projection,
            rtol: self.rtol,
            atol: self.atol,
            max_step: self.max_step.unwrap_or_else(default_event_max_step),
            min_step: self.min_step,
            max_steps: self.max_steps,
            xtol: self.xtol,
            gtol: self.gtol,
            t0_offset: self.t0_offset,
        }
    }
}

// ── correct ────────────────────────────────────────────────────────────────

/// Mirror of [`Cr3bpPeriodicOrbitCorrectionSpec`].
///
/// Differentially corrects a CR3BP periodic-orbit initial guess in the
/// requested family (`halo` | `lyapunov` | `vertical`). `mu` is drawn from the
/// shared [`Cr3bpSystemDto`] (named or typed). The nested option sub-specs all
/// default to the core defaults when omitted; all structural bounds are
/// enforced by `CorrectionRequest::from_spec`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CorrectionDto {
    /// The CR3BP system (supplies the mass ratio `mu`).
    pub system: Cr3bpSystemDto,
    /// Periodic-orbit family to correct into.
    pub family: Cr3bpPeriodicOrbitFamilyDto,
    /// Rotating-frame nondimensional initial guess `[x, y, z, vx, vy, vz]`.
    pub initial_state: [f64; 6],
    /// Optional target Jacobi constant to enforce during correction.
    #[serde(default)]
    pub target_jacobi: Option<f64>,
    /// Optional half-period guess (nondimensional) seeding the event search.
    #[serde(default)]
    pub half_period_guess: Option<f64>,
    /// Optional half-period search window (nondimensional).
    #[serde(default)]
    pub half_period_window: Option<f64>,
    /// Half-period event-search options.
    #[serde(default)]
    pub event_search: SingleHitSearchSpecDto,
    /// State-transition-matrix propagation options.
    #[serde(default)]
    pub stm_options: StmPropagationOptionsDto,
    /// Newton convergence options.
    #[serde(default)]
    pub convergence: ConvergenceOptionsDto,
    /// Line-search options.
    #[serde(default)]
    pub line_search: LineSearchOptionsDto,
}

impl CorrectionDto {
    /// Build the core [`Cr3bpPeriodicOrbitCorrectionSpec`] (still unvalidated;
    /// `CorrectionRequest::from_spec` performs validation).
    pub(crate) fn into_core_spec(self) -> Result<Cr3bpPeriodicOrbitCorrectionSpec, CliError> {
        let system = self.system.into_core()?;
        Ok(Cr3bpPeriodicOrbitCorrectionSpec {
            mu: system.mu,
            initial_state: self.initial_state,
            family: self.family.into_core(),
            target_jacobi: self.target_jacobi,
            half_period_guess: self.half_period_guess,
            half_period_window: self.half_period_window,
            event_search: self.event_search.into_core(),
            stm_options: self.stm_options.into_core(),
            convergence: self.convergence.into_core(),
            line_search: self.line_search.into_core(),
        })
    }
}

// ── continuation ─────────────────────────────────────────────────────────────

/// Continuation predictor step (`natural` | `secant` | `pseudo_arclength`).
///
/// Mirror of [`ContinuationPredictor`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ContinuationPredictorDto {
    /// Natural-parameter continuation.
    Natural,
    /// Secant predictor.
    Secant,
    /// Pseudo-arclength continuation (requires `pseudo_arclength` options).
    PseudoArclength,
}

impl ContinuationPredictorDto {
    pub(crate) fn into_core(self) -> ContinuationPredictor {
        match self {
            ContinuationPredictorDto::Natural => ContinuationPredictor::Natural,
            ContinuationPredictorDto::Secant => ContinuationPredictor::Secant,
            ContinuationPredictorDto::PseudoArclength => ContinuationPredictor::PseudoArclength,
        }
    }
}

fn default_predictor() -> ContinuationPredictorDto {
    ContinuationPredictorDto::Natural
}

/// Continuation-parameter selector.
///
/// Mirror of [`ContinuationParameterSelector`]:
///   * `{ "kind": "all_state" }` — continue the full 6-D state,
///   * `{ "kind": "state_indices", "indices": [..] }` — continue selected state
///     components,
///   * `{ "kind": "target_jacobi" }` — continue in the Jacobi constant.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", tag = "kind")]
pub enum ContinuationParameterSelectorDto {
    /// Continue the full 6-D CR3BP state.
    AllState,
    /// Continue the listed state-vector components (indices in `0..6`).
    StateIndices {
        /// State-vector component indices to continue along.
        indices: Vec<usize>,
    },
    /// Continue in the Jacobi constant.
    TargetJacobi,
}

impl ContinuationParameterSelectorDto {
    pub(crate) fn into_core(self) -> ContinuationParameterSelector {
        match self {
            ContinuationParameterSelectorDto::AllState => ContinuationParameterSelector::AllState,
            ContinuationParameterSelectorDto::StateIndices { indices } => {
                ContinuationParameterSelector::StateIndices(indices)
            }
            ContinuationParameterSelectorDto::TargetJacobi => {
                ContinuationParameterSelector::TargetJacobi
            }
        }
    }
}

fn default_pa_ds() -> f64 {
    1.0e-3
}

fn default_pa_max_attempts() -> usize {
    12
}

fn default_pa_tol() -> f64 {
    1.0e-10
}

fn default_pa_fd_step() -> f64 {
    1.0e-8
}

/// Mirror of [`PseudoArclengthOptions`]. Only meaningful when `predictor` is
/// `pseudo_arclength`. Defaults match the core `Default`.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PseudoArclengthOptionsDto {
    /// Arclength step size.
    #[serde(default = "default_pa_ds")]
    pub ds: f64,
    /// Maximum corrector attempts per predicted point (1..=128 in core).
    #[serde(default = "default_pa_max_attempts")]
    pub max_attempts: usize,
    /// Corrector convergence tolerance.
    #[serde(default = "default_pa_tol")]
    pub tol: f64,
    /// Finite-difference step for the augmented Jacobian.
    #[serde(default = "default_pa_fd_step")]
    pub fd_step: f64,
}

impl Default for PseudoArclengthOptionsDto {
    fn default() -> Self {
        Self {
            ds: default_pa_ds(),
            max_attempts: default_pa_max_attempts(),
            tol: default_pa_tol(),
            fd_step: default_pa_fd_step(),
        }
    }
}

impl PseudoArclengthOptionsDto {
    pub(crate) fn into_core(self) -> PseudoArclengthOptions {
        PseudoArclengthOptions {
            ds: self.ds,
            max_attempts: self.max_attempts,
            tol: self.tol,
            fd_step: self.fd_step,
        }
    }
}

fn default_diag_stability_tolerance() -> f64 {
    1.0e-6
}

/// Mirror of [`ContinuationDiagnosticsOptions`]. Defaults match the core
/// `Default` (all diagnostics off).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ContinuationDiagnosticsOptionsDto {
    /// Emit the monodromy matrix at each accepted member.
    #[serde(default)]
    pub include_monodromy: bool,
    /// Emit stability indices / eigenvalues at each accepted member.
    #[serde(default)]
    pub include_stability: bool,
    /// Tolerance used when classifying stability (must be > 0 when diagnostics
    /// are enabled).
    #[serde(default = "default_diag_stability_tolerance")]
    pub stability_tolerance: f64,
}

impl Default for ContinuationDiagnosticsOptionsDto {
    fn default() -> Self {
        Self {
            include_monodromy: false,
            include_stability: false,
            stability_tolerance: default_diag_stability_tolerance(),
        }
    }
}

impl ContinuationDiagnosticsOptionsDto {
    pub(crate) fn into_core(self) -> ContinuationDiagnosticsOptions {
        ContinuationDiagnosticsOptions {
            include_monodromy: self.include_monodromy,
            include_stability: self.include_stability,
            stability_tolerance: self.stability_tolerance,
        }
    }
}

fn default_continuation_max_members() -> usize {
    100
}

fn default_continuation_max_retries() -> usize {
    50
}

fn default_continuation_step_min() -> f64 {
    1.0e-10
}

fn default_continuation_step_max() -> f64 {
    1.0
}

fn default_continuation_shrink_factor() -> f64 {
    0.5
}

/// Mirror of [`Cr3bpPeriodicOrbitContinuationSpec`].
///
/// Continues a CR3BP periodic-orbit family from a corrected `seed` along a
/// selected `parameter` toward a `target` range. `target` is `[min, max]` where
/// each bound is a vector matching the parameter dimension (a scalar parameter
/// uses length-1 vectors). `step` is either length-1 (broadcast) or matches the
/// parameter dimension. `pseudo_arclength` options are required only when
/// `predictor` is `pseudo_arclength`, and rejected otherwise (core enforces
/// this). All bounds and cross-field constraints are validated by
/// `ContinuationRequest::from_spec`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ContinuationDto {
    /// The corrected periodic-orbit seed to continue from.
    pub seed: CorrectionDto,
    /// Continuation-parameter selector.
    pub parameter: ContinuationParameterSelectorDto,
    /// Predictor step.
    #[serde(default = "default_predictor")]
    pub predictor: ContinuationPredictorDto,
    /// Target range `[min_bounds, max_bounds]`; each is a vector matching the
    /// parameter dimension.
    pub target: [Vec<f64>; 2],
    /// Continuation step (length 1 to broadcast, or matching parameter dim).
    pub step: Vec<f64>,
    /// Maximum number of family members (1..=10000 in core).
    #[serde(default = "default_continuation_max_members")]
    pub max_members: usize,
    /// Maximum corrector retries per step before shrinking.
    #[serde(default = "default_continuation_max_retries")]
    pub max_retries_per_step: usize,
    /// Minimum allowed step magnitude.
    #[serde(default = "default_continuation_step_min")]
    pub step_min: f64,
    /// Maximum allowed step magnitude (must be > `step_min`).
    #[serde(default = "default_continuation_step_max")]
    pub step_max: f64,
    /// Step-shrink factor on retry, in `(0, 1)`.
    #[serde(default = "default_continuation_shrink_factor")]
    pub shrink_factor: f64,
    /// Optional pseudo-arclength options (only for the `pseudo_arclength`
    /// predictor).
    #[serde(default)]
    pub pseudo_arclength: Option<PseudoArclengthOptionsDto>,
    /// Per-member diagnostics options.
    #[serde(default)]
    pub diagnostics: ContinuationDiagnosticsOptionsDto,
}

impl ContinuationDto {
    /// Build the core [`Cr3bpPeriodicOrbitContinuationSpec`] (still unvalidated;
    /// `ContinuationRequest::from_spec` performs validation).
    pub(crate) fn into_core_spec(self) -> Result<Cr3bpPeriodicOrbitContinuationSpec, CliError> {
        let seed = self.seed.into_core_spec()?;
        Ok(Cr3bpPeriodicOrbitContinuationSpec {
            seed,
            parameter: self.parameter.into_core(),
            predictor: self.predictor.into_core(),
            target: self.target,
            step: self.step,
            max_members: self.max_members,
            max_retries_per_step: self.max_retries_per_step,
            step_min: self.step_min,
            step_max: self.step_max,
            shrink_factor: self.shrink_factor,
            pseudo_arclength: self.pseudo_arclength.map(|p| p.into_core()),
            diagnostics: self.diagnostics.into_core(),
        })
    }
}
