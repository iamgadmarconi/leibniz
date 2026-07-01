//! Mirror DTOs for [`native_core::mission::scenario`] types.

use serde::Deserialize;

/// Mirror of [`native_core::mission::scenario::ScenarioSpec`].
///
/// The dynamics model is selected by the internally tagged `dynamics.type`
/// field. Bodies are plain strings (canonicalized by `BodyId::new`); the
/// central body and perturbations are validated by the core constructor.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ScenarioSpecDto {
    /// Dynamics model selector.
    pub dynamics: DynamicsSpecDto,
    /// Frame name (e.g. `"J2000"`, `"EM_ROT"`). Must match the state frame.
    pub frame: String,
    /// Optional ephemeris-time epoch (TDB seconds past J2000).
    #[serde(default)]
    pub epoch_et_s: Option<f64>,
    /// Optional central body (required for two-body / n-body).
    #[serde(default)]
    pub central_body: Option<String>,
    /// All body identifiers referenced by the scenario.
    #[serde(default)]
    pub body_ids: Vec<String>,
    /// Optional perturbation declarations.
    #[serde(default)]
    pub perturbations: Vec<PerturbationSpecDto>,
}

/// Mirror of [`native_core::mission::scenario::DynamicsSpec`].
///
/// Internally tagged on `type`. `hamiltonian` carries the polynomial payload
/// directly; CR3BP carries either a named system or explicit body/mu data.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum DynamicsSpecDto {
    /// Keplerian two-body dynamics about a central body.
    TwoBody,
    /// Circular restricted three-body problem.
    Cr3bp {
        #[serde(flatten)]
        system: Cr3bpSystemDto,
    },
    /// Full n-body ephemeris dynamics.
    NBody,
    /// Polynomial Hamiltonian dynamics (center-manifold style payload).
    Hamiltonian {
        /// Jacobian-of-Hamiltonian polynomial coefficient blocks.
        jac_h: Vec<Vec<Vec<f64>>>,
        /// Packed monomial-exponent lookup tables.
        clmo: Vec<Vec<u32>>,
    },
}

/// CR3BP system selector: either a registry name or explicit dynamic data.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(untagged, deny_unknown_fields)]
pub enum Cr3bpSystemDto {
    /// Named registry system (e.g. `"earth_moon"`).
    Named { system: String },
    /// Explicitly specified primary/secondary with gravitational parameters.
    Explicit {
        primary: String,
        secondary: String,
        mu_primary_km3_s2: f64,
        mu_secondary_km3_s2: f64,
        distance_scale_km: f64,
    },
}

/// Mirror of [`native_core::mission::scenario::PerturbationSpec`].
///
/// Internally tagged on `type`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum PerturbationSpecDto {
    /// Zonal-only gravity field of the given degree.
    ZonalGravity { body: String, degree: usize },
    /// Full spherical-harmonics gravity field.
    SphericalHarmonics {
        body: String,
        degree: usize,
        #[serde(default)]
        order: Option<usize>,
    },
    /// Atmospheric drag using a named atmosphere model.
    Drag {
        body: String,
        /// Atmosphere model id (see `AtmosphereModelId::supported_ids`).
        atmosphere_model: String,
    },
    /// Solar radiation pressure with a named eclipse model.
    Srp {
        body: String,
        /// Eclipse model id (`"conical"` or `"cylindrical"`).
        eclipse_model: String,
    },
}
