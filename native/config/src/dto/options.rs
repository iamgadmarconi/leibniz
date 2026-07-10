//! Mirror DTOs for [`native_core::dynamics::propagation::PropagationOptions`]
//! and its components.

use serde::Deserialize;

/// Mirror of [`native_core::dynamics::propagation::PropagationOptions`].
///
/// `t_eval_s` is either an explicit list of evaluation times or a `linspace`
/// generator (`{start, stop, num}`) expanded *before* the core constructor.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PropagationOptionsDto {
    /// Output evaluation grid (seconds).
    pub t_eval_s: TEvalDto,
    /// Integrator configuration.
    pub integrator: IntegratorConfigDto,
    /// Optional terminal/locating event.
    #[serde(default)]
    pub event: Option<EventConfigDto>,
    /// Optional propagation diagnostics.
    #[serde(default)]
    pub diagnostics: Option<DiagnosticsOptionsDto>,
    /// Optional output sampling mode override.
    #[serde(default)]
    pub output_sampling: Option<OutputSamplingDto>,
}

/// Evaluation grid: explicit values or a linspace generator.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(untagged, deny_unknown_fields)]
pub enum TEvalDto {
    /// Explicit, strictly increasing evaluation times (seconds).
    Explicit(Vec<f64>),
    /// `linspace`-style generator expanded to `num` points in `[start, stop]`.
    Linspace { start: f64, stop: f64, num: usize },
}

/// Mirror of [`native_core::dynamics::integrators::IntegratorConfig`].
///
/// `method` is parsed by the core (`fixed`, `rk4`, `rk6`, `rk8`, `rk45`,
/// `dop853`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct IntegratorConfigDto {
    /// Integrator method id.
    pub method: String,
    /// Order (only meaningful for the `fixed` method: 4, 6, or 8).
    #[serde(default)]
    pub order: u8,
    /// Relative tolerance.
    pub rtol: f64,
    /// Absolute tolerance.
    pub atol: f64,
    /// Maximum step size (seconds).
    pub max_step: f64,
    /// Minimum step size (seconds).
    pub min_step: f64,
    /// Maximum number of integration steps.
    pub max_steps: usize,
}

fn default_integrator_method() -> String {
    "dop853".to_string()
}

fn default_integrator_order() -> u8 {
    4
}

fn default_integrator_tolerance() -> f64 {
    1.0e-12
}

fn default_integrator_max_step() -> f64 {
    1.0e300
}

fn default_integrator_min_step() -> f64 {
    1.0e-15
}

fn default_integrator_max_steps() -> usize {
    10_000_000
}

impl Default for IntegratorConfigDto {
    fn default() -> Self {
        Self {
            method: default_integrator_method(),
            order: default_integrator_order(),
            rtol: default_integrator_tolerance(),
            atol: default_integrator_tolerance(),
            max_step: default_integrator_max_step(),
            min_step: default_integrator_min_step(),
            max_steps: default_integrator_max_steps(),
        }
    }
}

/// Mirror of [`native_core::dynamics::propagation::NativeEventConfig`] +
/// [`native_core::dynamics::propagation::EventOptions`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EventConfigDto {
    /// Event type id (e.g. `"plane_crossing"`, `"sphere_crossing"`).
    pub event_type: String,
    /// State component index the event tests (for component-based events).
    #[serde(default)]
    pub component: usize,
    /// Threshold value (plane offset / sphere radius).
    #[serde(default)]
    pub value: f64,
    /// Crossing direction: -1, 0, or 1.
    #[serde(default)]
    pub direction: i32,
    /// Whether the event terminates propagation.
    #[serde(default = "default_true")]
    pub terminal: bool,
    /// Time-bisection tolerance.
    #[serde(default = "default_tol")]
    pub xtol: f64,
    /// Switching-function tolerance.
    #[serde(default = "default_tol")]
    pub gtol: f64,
}

fn default_true() -> bool {
    true
}

fn default_tol() -> f64 {
    1e-12
}

/// Mirror of [`native_core::dynamics::propagation::DiagnosticsOptions`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct DiagnosticsOptionsDto {
    /// Whether to collect per-term acceleration diagnostics.
    #[serde(default)]
    pub return_accel_diagnostics: bool,
    /// Whether to collect per-term body-frame rigid-body torque diagnostics.
    #[serde(default)]
    pub return_torque_diagnostics: bool,
    /// Maximum number of diagnostic sample points.
    #[serde(default)]
    pub max_points: Option<usize>,
}

/// Mirror of [`native_core::dynamics::propagation::OutputSampling`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum OutputSamplingDto {
    /// Sample on the requested `t_eval` grid.
    RequestedGrid,
    /// Sample on the runtime-accepted integrator steps.
    RuntimeAcceptedSteps,
}
