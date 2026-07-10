//! Environment setup DTOs: extra SPICE kernels and custom bodies.
//!
//! Carried on the [`OperationEnvelope`](crate::OperationEnvelope) (not inside
//! operation specs) so every operation — simulation, transfers, analysis —
//! can reference custom bodies by name. The CLI applies the setup to its
//! runtime (kernel loading + body registration) before dispatching the
//! operation.

use serde::{Deserialize, Serialize};

/// Extra kernels to load and custom bodies to register before dispatch.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EnvironmentSetupDto {
    /// Paths of additional SPICE kernels (e.g. small-body BSPs) to load.
    #[serde(default)]
    pub kernels: Vec<String>,
    /// Custom bodies to register in the body registry.
    #[serde(default)]
    pub custom_bodies: Vec<CustomBodyDto>,
}

impl EnvironmentSetupDto {
    pub fn is_empty(&self) -> bool {
        self.kernels.is_empty() && self.custom_bodies.is_empty()
    }
}

/// A body that is not in the built-in catalog.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CustomBodyDto {
    /// Display name; the registry key is the lowercased/underscored form.
    pub name: String,
    /// NAIF ID. Required for `spice`-backed bodies; optional otherwise
    /// (a synthetic ID is allocated when omitted).
    #[serde(default)]
    pub naif_id: Option<i32>,
    /// Gravitational parameter (km^3/s^2). Zero for massless targets.
    #[serde(default)]
    pub mu_km3_s2: f64,
    /// Mean radius (km).
    #[serde(default)]
    pub radius_km: f64,
    /// Registry collision behavior. Existing catalog bodies are protected by
    /// default; replacement must be requested explicitly.
    #[serde(default)]
    pub registration_policy: CustomBodyRegistrationPolicyDto,
    /// Where the body's states come from.
    pub ephemeris: CustomBodyEphemerisDto,
}

/// Explicit policy for custom-body identity collisions.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum CustomBodyRegistrationPolicyDto {
    /// Reject an existing registry key or NAIF ID.
    #[default]
    RejectExisting,
    /// Replace the body at the same key while retaining NAIF uniqueness.
    ReplaceExplicit,
}

fn default_center() -> String {
    "sun".to_string()
}

/// Ephemeris source declaration for a custom body.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum CustomBodyEphemerisDto {
    /// SPICE kernels (list the BSP under `kernels`). Requires `naif_id`.
    Spice,
    /// Mean Keplerian elements about `center` (ecliptic J2000, SBDB/MPC
    /// convention). Exactly one of `sma_km` / `sma_au` must be given;
    /// angles are degrees.
    Keplerian {
        #[serde(default)]
        sma_km: Option<f64>,
        #[serde(default)]
        sma_au: Option<f64>,
        ecc: f64,
        inc_deg: f64,
        raan_deg: f64,
        aop_deg: f64,
        mean_anomaly_deg: f64,
        /// Epoch of the elements (TDB seconds past J2000).
        epoch_et_s: f64,
        /// Center body registry key.
        #[serde(default = "default_center")]
        center: String,
    },
    /// Two-line element set, propagated with SGP4 (Earth-anchored).
    Tle { line1: String, line2: String },
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_body_registration_policy_defaults_to_reject_existing() {
        let body: CustomBodyDto = serde_json::from_value(serde_json::json!({
            "name": "test",
            "naif_id": 1_000_001,
            "ephemeris": { "type": "spice" }
        }))
        .expect("custom body DTO should deserialize");

        assert!(matches!(
            body.registration_policy,
            CustomBodyRegistrationPolicyDto::RejectExisting
        ));
    }

    #[test]
    fn custom_body_registration_policy_parses_explicit_replacement() {
        let body: CustomBodyDto = serde_json::from_value(serde_json::json!({
            "name": "test",
            "naif_id": 1_000_001,
            "registration_policy": "replace_explicit",
            "ephemeris": { "type": "spice" }
        }))
        .expect("custom body DTO should deserialize");

        assert!(matches!(
            body.registration_policy,
            CustomBodyRegistrationPolicyDto::ReplaceExplicit
        ));
    }
}
