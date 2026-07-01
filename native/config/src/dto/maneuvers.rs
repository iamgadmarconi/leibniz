//! Mirror DTOs for [`native_core::dynamics::maneuvers::types`].
//!
//! v1 supports impulsive, epoch-triggered burns fully (plain data). Finite
//! burns carry an `Arc<dyn GuidanceLaw>` and event-triggered burns reference
//! complex orbital-event conditions; both are reported as unsupported by the
//! translator until a faithful mirror is wired.

use serde::Deserialize;

/// Mirror of [`native_core::dynamics::maneuvers::types::ManeuverPlan`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ManeuverPlanDto {
    /// Ordered maneuver commands.
    pub commands: Vec<ManeuverCommandDto>,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::ManeuverCommand`].
///
/// Internally tagged on `type`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ManeuverCommandDto {
    /// Instantaneous velocity change at a fixed epoch.
    Impulsive(ImpulsiveBurnDto),
    /// Continuous finite burn (unsupported in v1; reported clearly).
    Finite(FiniteBurnDto),
}

/// Mirror of an epoch-triggered
/// [`native_core::dynamics::maneuvers::types::ImpulsiveBurnSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ImpulsiveBurnDto {
    /// Burn epoch (seconds, in the propagation time scale).
    pub epoch_s: f64,
    /// Delta-V vector (km/s) expressed in `frame`.
    pub delta_v_kms: [f64; 3],
    /// Frame the delta-V is expressed in. Defaults to inertial.
    #[serde(default)]
    pub frame: BurnFrameDto,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::BurnFrame`].
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum BurnFrameDto {
    /// Integration (inertial) frame.
    #[default]
    Inertial,
    /// Local-vertical / local-horizontal (RSW) frame.
    Lvlh,
    /// Velocity-normal-binormal frame.
    Vnb,
}

/// Placeholder mirror for finite burns. Captured for a clear unsupported error;
/// fields are intentionally permissive so the translator can report the reason
/// rather than fail deserialization.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FiniteBurnDto {
    /// Burn epoch (seconds).
    #[serde(default)]
    pub epoch_s: Option<f64>,
}
