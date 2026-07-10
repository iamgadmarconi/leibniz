//! Mirror DTOs for [`native_core::mission::scenario`] types.

use serde::{Deserialize, Deserializer};

use crate::dto::{cr3bp::Cr3bpSystemDto, deserialize_bounded_vec};

fn deserialize_body_ids<'de, D>(deserializer: D) -> Result<Vec<String>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::mission::scenario::MAX_SCENARIO_BODY_IDS }>(
        deserializer,
    )
}

fn deserialize_perturbations<'de, D>(deserializer: D) -> Result<Vec<PerturbationSpecDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::mission::scenario::MAX_SCENARIO_PERTURBATIONS }>(
        deserializer,
    )
}

#[cfg(feature = "schema")]
fn schema_body_ids(generator: &mut schemars::r#gen::SchemaGenerator) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        String,
        { native_core::mission::scenario::MAX_SCENARIO_BODY_IDS },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_perturbations(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        PerturbationSpecDto,
        { native_core::mission::scenario::MAX_SCENARIO_PERTURBATIONS },
    >(generator)
}

/// Mirror of [`native_core::mission::scenario::ScenarioSpec`].
///
/// The dynamics model is selected by the internally tagged `dynamics.type`
/// field. Bodies are plain strings (canonicalized by `BodyRegistryKey::new`); the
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
    #[serde(default, deserialize_with = "deserialize_body_ids")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_body_ids"))]
    pub body_ids: Vec<String>,
    /// Optional perturbation declarations.
    #[serde(default, deserialize_with = "deserialize_perturbations")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_perturbations"))]
    pub perturbations: Vec<PerturbationSpecDto>,
}

/// Mirror of [`native_core::mission::scenario::DynamicsSpec`].
///
/// Internally tagged on `type`. `hamiltonian` carries the polynomial payload
/// directly; CR3BP carries either a named system or explicit body/mu data,
/// described by the shared [`Cr3bpSystemDto`] flattened alongside the `type`
/// tag (so a named system is `{ "type": "cr3bp", "name": "earth_moon" }` and a
/// typed system carries `primary` / `secondary` / `mu_primary` /
/// `mu_secondary` / `distance_scale_km`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum DynamicsSpecDto {
    /// Keplerian two-body dynamics about a central body.
    TwoBody,
    /// Circular restricted three-body problem.
    Cr3bp {
        /// The CR3BP system (shared with the `cr3bp-*` operations).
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

#[cfg(test)]
mod tests {
    use super::*;

    fn scenario_value(body_count: usize, perturbation_count: usize) -> serde_json::Value {
        serde_json::json!({
            "dynamics": {"type": "two_body"},
            "frame": "J2000",
            "central_body": "earth",
            "body_ids": (0..body_count)
                .map(|index| format!("body_{index}"))
                .collect::<Vec<_>>(),
            "perturbations": (0..perturbation_count)
                .map(|_| serde_json::json!({
                    "type": "zonal_gravity",
                    "body": "earth",
                    "degree": 2
                }))
                .collect::<Vec<_>>()
        })
    }

    #[test]
    fn scenario_vectors_accept_exact_limits_and_reject_limit_plus_one() {
        serde_json::from_value::<ScenarioSpecDto>(scenario_value(
            native_core::mission::scenario::MAX_SCENARIO_BODY_IDS,
            native_core::mission::scenario::MAX_SCENARIO_PERTURBATIONS,
        ))
        .expect("exact scenario vector ceilings should deserialize");

        let body_error = serde_json::from_value::<ScenarioSpecDto>(scenario_value(
            native_core::mission::scenario::MAX_SCENARIO_BODY_IDS + 1,
            0,
        ))
        .expect_err("body_ids limit + 1 must fail during serde");
        assert!(
            body_error
                .to_string()
                .contains("sequence length exceeds ceiling")
        );

        let perturbation_error = serde_json::from_value::<ScenarioSpecDto>(scenario_value(
            0,
            native_core::mission::scenario::MAX_SCENARIO_PERTURBATIONS + 1,
        ))
        .expect_err("perturbations limit + 1 must fail during serde");
        assert!(
            perturbation_error
                .to_string()
                .contains("sequence length exceeds ceiling")
        );
    }

    #[cfg(feature = "schema")]
    #[test]
    fn scenario_vector_schema_uses_canonical_core_ceilings() {
        let schema = serde_json::to_value(schemars::schema_for!(ScenarioSpecDto))
            .expect("scenario schema should serialize");
        let properties = schema
            .get("properties")
            .and_then(serde_json::Value::as_object)
            .expect("scenario schema should expose object properties");
        assert_eq!(
            properties["body_ids"]["maxItems"],
            native_core::mission::scenario::MAX_SCENARIO_BODY_IDS
        );
        assert_eq!(
            properties["perturbations"]["maxItems"],
            native_core::mission::scenario::MAX_SCENARIO_PERTURBATIONS
        );
    }
}
