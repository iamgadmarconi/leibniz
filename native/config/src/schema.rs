//! JSON Schema generation for the operation spec DTOs.
//!
//! This module is gated behind the `schema` feature. It derives JSON Schema
//! (draft 2020-12) for the per-operation mirror DTOs (and the
//! [`OperationEnvelope`](crate::OperationEnvelope) when no operation is given).
//!
//! schemars 0.8 has no built-in draft-2020-12 preset, so we start from the
//! 2019-09 settings (the closest superset) and adjust:
//! * the `$schema` meta-schema URI to the 2020-12 dialect, and
//! * the definitions path / key to `$defs` (2019-09+ renamed `definitions`),
//!
//! producing a document that validates against the 2020-12 dialect.

use schemars::{
    JsonSchema,
    r#gen::{SchemaGenerator, SchemaSettings},
};
use serde_json::Value;

use crate::error::CliError;

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum TransferLambertSchema {
    Lambert(crate::dto::transfers::LambertDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum TransferPorkchopSchema {
    Porkchop(crate::dto::transfers::PorkchopDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum TransferFlybySchema {
    Flyby(crate::dto::transfers::FlybyDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum TransferTisserandSchema {
    Tisserand(crate::dto::transfers::TisserandDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum TransferMgaEnumerationSchema {
    MgaEnumeration(crate::dto::transfers::MgaEnumerationDto),
}

/// The 2020-12 meta-schema URI emitted as the document `$schema`.
const DRAFT_2020_12: &str = "https://json-schema.org/draft/2020-12/schema";

/// Build a [`SchemaGenerator`] configured for draft 2020-12 output.
fn generator() -> SchemaGenerator {
    SchemaSettings::draft2019_09()
        .with(|s| {
            s.meta_schema = Some(DRAFT_2020_12.to_owned());
            // Draft 2019-09+ uses `$defs` for reusable subschemas; point both
            // the `$ref` targets and (below) the emitted key at it.
            s.definitions_path = "#/$defs/".to_owned();
        })
        .into_generator()
}

/// Serialize a derived root schema to a draft-2020-12 JSON value.
///
/// schemars always serializes the reusable-subschema map under the legacy
/// `definitions` key; we rename it to `$defs` to match the 2020-12 dialect (and
/// the `$ref` paths produced via `definitions_path`).
fn schema_value<T: JsonSchema>() -> Result<Value, CliError> {
    let root = generator().into_root_schema_for::<T>();
    let mut value = serde_json::to_value(&root).map_err(CliError::from)?;
    if let Value::Object(map) = &mut value
        && let Some(defs) = map.remove("definitions")
    {
        map.insert("$defs".to_owned(), defs);
    }
    Ok(value)
}

/// Catalog handler: emit the schema derived for `T` regardless of the routed
/// operation name. Referenced by the per-operation entries in
/// [`crate::registry::operations`].
pub(crate) fn schema_of<T: JsonSchema>(_operation: &str) -> Result<Value, CliError> {
    schema_value::<T>()
}

/// Catalog handler for known-but-unimplemented operations, whose DTOs do not
/// yet derive `JsonSchema`.
pub(crate) fn unavailable(operation: &str) -> Result<Value, CliError> {
    Err(CliError::unsupported(format!(
        "schema for operation '{operation}' is not yet available in this build"
    )))
}

/// Emit the JSON Schema for an operation spec, or the envelope when `operation`
/// is `None`.
///
/// Returns an `unsupported` [`CliError`] for operations whose DTOs do not yet
/// derive `JsonSchema`.
pub fn schema_for(operation: Option<&str>) -> Result<Value, CliError> {
    match operation {
        None => schema_value::<crate::OperationEnvelope>(),
        Some(other) => {
            let info = crate::registry::find(other)
                .ok_or_else(|| CliError::unsupported(format!("unknown operation '{other}'")))?;
            info.enforce_availability()?;
            (info.schema)(other)
        }
    }
}

/// Whether the running build has schema support compiled in. Always `true` here
/// because this module only exists under the `schema` feature.
pub fn is_available() -> bool {
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn property_max_items(schema: &Value, property_name: &str) -> Vec<u64> {
        fn visit(value: &Value, property_name: &str, out: &mut Vec<u64>) {
            match value {
                Value::Object(object) => {
                    if let Some(property) = object
                        .get("properties")
                        .and_then(Value::as_object)
                        .and_then(|properties| properties.get(property_name))
                        && let Some(max_items) = property.get("maxItems").and_then(Value::as_u64)
                    {
                        out.push(max_items);
                    }
                    for child in object.values() {
                        visit(child, property_name, out);
                    }
                }
                Value::Array(values) => {
                    for child in values {
                        visit(child, property_name, out);
                    }
                }
                Value::Null | Value::Bool(_) | Value::Number(_) | Value::String(_) => {}
            }
        }

        let mut values = Vec::new();
        visit(schema, property_name, &mut values);
        values
    }

    fn assert_property_has_max(schema: &Value, property_name: &str, expected: usize) {
        let values = property_max_items(schema, property_name);
        assert!(
            values.contains(&(expected as u64)),
            "property '{property_name}' schemas had maxItems {values:?}, expected {expected}"
        );
    }

    fn property_max_lengths(schema: &Value, property_name: &str) -> Vec<u64> {
        fn visit(value: &Value, property_name: &str, out: &mut Vec<u64>) {
            match value {
                Value::Object(object) => {
                    if let Some(property) = object
                        .get("properties")
                        .and_then(Value::as_object)
                        .and_then(|properties| properties.get(property_name))
                        && let Some(max_length) = property.get("maxLength").and_then(Value::as_u64)
                    {
                        out.push(max_length);
                    }
                    for child in object.values() {
                        visit(child, property_name, out);
                    }
                }
                Value::Array(values) => {
                    for child in values {
                        visit(child, property_name, out);
                    }
                }
                Value::Null | Value::Bool(_) | Value::Number(_) | Value::String(_) => {}
            }
        }

        let mut values = Vec::new();
        visit(schema, property_name, &mut values);
        values
    }

    fn assert_property_has_max_length(schema: &Value, property_name: &str, expected: usize) {
        let values = property_max_lengths(schema, property_name);
        assert!(
            values.contains(&(expected as u64)),
            "property '{property_name}' schemas had maxLength {values:?}, expected {expected}"
        );
    }

    #[test]
    fn simulate_schema_is_draft_2020_12_object() {
        let schema = schema_for(Some("simulate")).expect("simulate schema");
        let obj = schema.as_object().expect("schema is an object");
        assert_eq!(obj["$schema"], DRAFT_2020_12);
        assert_eq!(obj["type"], "object");
        // Reusable subschemas must be under `$defs`, not `definitions`.
        assert!(
            !obj.contains_key("definitions"),
            "legacy key must be renamed"
        );
        assert!(obj.contains_key("$defs"), "expected $defs map");
        // The top-level spec requires the unified simulation sections.
        let props = obj["properties"].as_object().expect("properties");
        for key in ["spacecraft", "scenario", "options"] {
            assert!(props.contains_key(key), "missing property {key}");
        }
        assert!(
            !props.contains_key("initial_state"),
            "unified simulate schema must not expose the old scalar propagate state root"
        );
    }

    #[test]
    fn simulate_schema_is_spacecraft_centric() {
        let schema = schema_for(Some("simulate")).expect("simulate schema");
        let obj = schema.as_object().expect("schema is an object");
        assert_eq!(obj["$schema"], DRAFT_2020_12);
        let props = obj["properties"].as_object().expect("properties");
        assert!(props.contains_key("scenario"));
        assert!(props.contains_key("spacecraft"));
        assert!(props.contains_key("options"));
        assert!(
            !props.contains_key("initial_state"),
            "unified simulate schema must not expose the old scalar propagate state root"
        );
        assert_eq!(props["spacecraft"]["type"], "array");
    }

    #[test]
    fn envelope_schema_when_no_operation() {
        let schema = schema_for(None).expect("envelope schema");
        let obj = schema.as_object().expect("schema is an object");
        assert_eq!(obj["$schema"], DRAFT_2020_12);
        assert_eq!(obj["additionalProperties"], false);
        let props = obj["properties"].as_object().expect("properties");
        assert!(props.contains_key("operation"));
        assert!(props.contains_key("schema_version"));
        let version_ref = props["schema_version"]["$ref"]
            .as_str()
            .expect("schema version should reference its schema");
        let version_key = version_ref
            .strip_prefix("#/$defs/")
            .expect("schema-version schema should live in $defs");
        assert_eq!(
            obj["$defs"][version_key]["oneOf"][0]["enum"],
            serde_json::json!(["1"])
        );
        let output_ref = props["output"]["$ref"]
            .as_str()
            .expect("output should reference its schema");
        let output_key = output_ref
            .strip_prefix("#/$defs/")
            .expect("output schema should live in $defs");
        assert_eq!(obj["$defs"][output_key]["additionalProperties"], false);
    }

    #[test]
    fn unknown_operation_is_unsupported() {
        let err = schema_for(Some("does-not-exist")).expect_err("should fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
    }

    #[test]
    fn every_implemented_operation_has_a_schema() {
        for info in crate::registry::operations()
            .iter()
            .filter(|op| op.is_available())
        {
            schema_for(Some(info.operation)).unwrap_or_else(|err| {
                panic!(
                    "implemented operation '{}' should have schema, got {:?}: {}",
                    info.operation, err.kind, err.message
                )
            });
        }
    }

    #[test]
    fn transfer_schema_preserves_operation_type_discriminant() {
        for (operation, type_tag) in [
            ("transfer-lambert", "lambert"),
            ("transfer-porkchop", "porkchop"),
            ("transfer-flyby", "flyby"),
            ("transfer-tisserand", "tisserand"),
            ("transfer-mga-enumeration", "mga_enumeration"),
        ] {
            let schema = schema_for(Some(operation)).expect("transfer schema");
            let variant = schema["oneOf"][0]
                .as_object()
                .expect("transfer schema has one variant object");
            let required = variant["required"]
                .as_array()
                .expect("transfer variant has required fields");
            assert!(
                required.iter().any(|value| value == "type"),
                "{operation} schema must require its type tag"
            );
            assert_eq!(
                variant["properties"]["type"]["enum"][0], type_tag,
                "{operation} schema must constrain type to {type_tag}"
            );
            assert_eq!(
                variant["additionalProperties"], false,
                "{operation} schema must reject unknown fields like its DTO"
            );
        }
    }

    #[test]
    fn known_but_unimplemented_operations_are_unsupported() {
        for info in crate::registry::operations()
            .iter()
            .filter(|op| !op.is_available())
        {
            let err = schema_for(Some(info.operation)).expect_err("should fail");
            assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
        }
    }

    #[test]
    fn refs_point_at_defs() {
        // Ensure `$ref`s use the `#/$defs/` path so they resolve against the
        // renamed map.
        let schema = schema_for(Some("simulate")).expect("simulate schema");
        let text = serde_json::to_string(&schema).unwrap();
        assert!(!text.contains("#/definitions/"), "no legacy ref paths");
    }

    #[test]
    fn bounded_dto_vectors_publish_their_canonical_max_items() {
        let plan = schema_for(Some("plan")).expect("plan schema");
        assert_property_has_max(
            &plan,
            "targets",
            native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS,
        );
        assert_property_has_max(
            &plan,
            "objectives",
            native_core::mission::objectives::MAX_OBJECTIVE_TREE_NODES,
        );
        assert_property_has_max(
            &plan,
            "legs",
            native_core::mission::objectives::MAX_OBJECTIVE_TREE_LEAVES,
        );
        assert_property_has_max(
            &plan,
            "commands",
            native_core::dynamics::maneuvers::types::MAX_MANEUVER_COMMANDS,
        );
        assert_property_has_max(
            &plan,
            "thruster_throttles",
            native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY,
        );

        let contacts = schema_for(Some("comms-contacts")).expect("contacts schema");
        assert_property_has_max(
            &contacts,
            "ground_terminals",
            native_core::comms::MAX_CONTACT_BATCH_SIZE,
        );
        for property in ["antennas", "transmitters", "receivers"] {
            assert_property_has_max(
                &contacts,
                property,
                native_core::comms::MAX_RF_COMPONENTS_PER_KIND,
            );
        }
        assert_property_has_max(
            &contacts,
            "transponders",
            native_core::comms::MAX_RF_COMPONENTS_PER_KIND,
        );
        assert_property_has_max(&contacts, "modcods", native_core::comms::MAX_MODEM_MODCODS);
        assert_property_has_max(
            &contacts,
            "points",
            native_core::comms::MAX_GAIN_PATTERN_POINTS,
        );
        assert_property_has_max(
            &contacts,
            "times_s",
            native_core::analysis::adcs::MAX_ATTITUDE_SOURCE_SAMPLES,
        );
        assert_property_has_max(
            &contacts,
            "q_true_bi",
            native_core::analysis::adcs::MAX_ATTITUDE_SOURCE_SAMPLES,
        );
        assert_property_has_max(
            &contacts,
            "extra_constraints",
            native_core::comms::MAX_CONTACT_EXTRA_CONSTRAINTS,
        );
        assert_property_has_max(&contacts, "legs", native_core::comms::MAX_RELAY_LEGS);
        assert_property_has_max(
            &contacts,
            "transponders",
            native_core::comms::MAX_RELAY_TRANSPONDERS,
        );
        assert_property_has_max(
            &contacts,
            "occluders",
            native_core::analysis::budget::MAX_OCCLUSION_BODIES,
        );
        assert_property_has_max(
            &contacts,
            "bodies",
            native_core::analysis::budget::MAX_OCCLUSION_BODIES,
        );

        let schedule = schema_for(Some("comms-schedule")).expect("schedule schema");
        assert_property_has_max(
            &schedule,
            "spacecraft",
            native_core::comms::MAX_CONTACT_BATCH_SIZE,
        );
        assert_property_has_max(
            &schedule,
            "ground_terminals",
            native_core::comms::MAX_CONTACT_BATCH_SIZE,
        );

        let simulation = schema_for(Some("simulate")).expect("simulation schema");
        assert_property_has_max(
            &simulation,
            "torques",
            native_core::dynamics::attitude::MAX_TORQUE_MODELS,
        );
        assert_property_has_max(
            &simulation,
            "commands",
            native_core::dynamics::maneuvers::types::MAX_MANEUVER_COMMANDS,
        );
        assert_property_has_max(
            &simulation,
            "thruster_throttles",
            native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY,
        );
        assert_property_has_max(
            &simulation,
            "body_ids",
            native_core::mission::scenario::MAX_SCENARIO_BODY_IDS,
        );
        assert_property_has_max(
            &simulation,
            "perturbations",
            native_core::mission::scenario::MAX_SCENARIO_PERTURBATIONS,
        );
        assert_property_has_max(
            &simulation,
            "spacecraft",
            native_core::simulation::MAX_SIMULATION_LANES,
        );
        assert_property_has_max(
            &simulation,
            "components",
            native_core::simulation::MAX_SIMULATION_COMPONENTS,
        );
        assert_property_has_max(
            &simulation,
            "phases",
            native_core::dynamics::rpo::MAX_RPO_PHASES,
        );
        assert_property_has_max(
            &simulation,
            "exit",
            native_core::dynamics::rpo::MAX_RPO_EXIT_RULES_PER_PHASE,
        );
        assert_property_has_max(
            &simulation,
            "conditions",
            native_core::dynamics::rpo::MAX_RPO_SAFETY_CONDITIONS,
        );
        assert_property_has_max(
            &simulation,
            "knots",
            native_core::dynamics::rpo::MAX_RPO_CLOSING_RATE_KNOTS,
        );
        assert_property_has_max(
            &simulation,
            "payloads",
            native_core::mission::spacecraft::MAX_SPACECRAFT_PAYLOADS,
        );
        for property in [
            "reaction_wheels",
            "cmgs",
            "magnetorquers",
            "gyros",
            "star_trackers",
            "magnetometers",
            "sun_sensors",
            "tanks",
            "thrusters",
            "thruster_tank_map",
        ] {
            assert_property_has_max(
                &simulation,
                property,
                native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY,
            );
        }
        assert_property_has_max_length(
            &simulation,
            "id",
            native_core::simulation::MAX_SIMULATION_ID_BYTES,
        );
        assert_property_has_max_length(
            &simulation,
            "name",
            native_core::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES,
        );
    }
}
