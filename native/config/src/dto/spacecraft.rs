//! Mirror DTO for [`native_core::mission::spacecraft::Spacecraft`].

use serde::Deserialize;

use crate::dto::adcs::AttitudeSubsystemDto;

/// Mirror of [`native_core::mission::spacecraft::PhysicalProperties`] wrapped in
/// a [`native_core::mission::spacecraft::Spacecraft`].
///
/// Propulsion and payload subsystems are not exposed by the v1 propagate DTO;
/// impulsive maneuvers do not require them. Finite burns (which do) are
/// reported as unsupported by the translator.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SpacecraftDto {
    /// Dry/seed mass in kilograms (must be finite and positive).
    pub mass_kg: f64,
    /// Reference area in square metres (drag/SRP), non-negative.
    pub area_m2: f64,
    /// Drag coefficient (non-negative).
    pub cd: f64,
    /// Radiation-pressure coefficient (non-negative).
    pub cr: f64,
    /// Optional attitude subsystem (mass properties plus actuator/sensor
    /// hardware). Additive: propagate accepts (and dynamically ignores) it;
    /// `simulate-adcs` REQUIRES it.
    #[serde(default)]
    pub attitude: Option<AttitudeSubsystemDto>,
}
