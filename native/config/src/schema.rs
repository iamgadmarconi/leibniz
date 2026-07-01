//! JSON Schema generation for the operation spec DTOs.
//!
//! This module is gated behind the `schema` feature. It derives JSON Schema
//! (draft 2020-12) for the per-operation mirror DTOs (and the
//! [`OperationEnvelope`](crate::OperationEnvelope) when no operation is given).
//!
//! schemars 0.8 has no built-in draft-2020-12 preset, so we start from the
//! 2019-09 settings (the closest superset) and adjust:
//!   * the `$schema` meta-schema URI to the 2020-12 dialect, and
//!   * the definitions path / key to `$defs` (2019-09+ renamed `definitions`),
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
enum TransferLambertSchema {
    Lambert(crate::dto::transfers::LambertDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum TransferPorkchopSchema {
    Porkchop(crate::dto::transfers::PorkchopDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum TransferFlybySchema {
    Flyby(crate::dto::transfers::FlybyDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum TransferTisserandSchema {
    Tisserand(crate::dto::transfers::TisserandDto),
}

#[derive(JsonSchema)]
#[expect(
    dead_code,
    reason = "schema-only wrapper for operation-specific transfer specs"
)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum TransferMgaEnumerationSchema {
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
    if let Value::Object(map) = &mut value {
        if let Some(defs) = map.remove("definitions") {
            map.insert("$defs".to_owned(), defs);
        }
    }
    Ok(value)
}

/// Emit the JSON Schema for an operation spec, or the envelope when `operation`
/// is `None`.
///
/// Returns an `unsupported` [`CliError`] for operations whose DTOs do not yet
/// derive `JsonSchema`.
pub fn schema_for(operation: Option<&str>) -> Result<Value, CliError> {
    match operation {
        None => schema_value::<crate::OperationEnvelope>(),
        Some("propagate") => schema_value::<crate::dto::PropagationDto>(),
        Some("transfer-lambert") => schema_value::<TransferLambertSchema>(),
        Some("transfer-porkchop") => schema_value::<TransferPorkchopSchema>(),
        Some("transfer-flyby") => schema_value::<TransferFlybySchema>(),
        Some("transfer-tisserand") => schema_value::<TransferTisserandSchema>(),
        Some("transfer-mga-enumeration") => schema_value::<TransferMgaEnumerationSchema>(),
        Some("cr3bp-libration-points") => {
            schema_value::<crate::dto::cr3bp::Cr3bpLibrationPointsDto>()
        }
        Some("cr3bp-initial-condition") => {
            schema_value::<crate::dto::cr3bp::Cr3bpInitialConditionDto>()
        }
        Some("cr3bp-orbit-family") => schema_value::<crate::dto::cr3bp::Cr3bpOrbitFamilyDto>(),
        Some("cr3bp-manifold") => schema_value::<crate::dto::cr3bp::Cr3bpManifoldDto>(),
        Some("cr3bp-center-manifold") => {
            schema_value::<crate::dto::cr3bp::Cr3bpCenterManifoldDto>()
        }
        Some("cr3bp-center-manifold-map") => {
            schema_value::<crate::dto::cr3bp::Cr3bpCenterManifoldMapDto>()
        }
        Some("cr3bp-center-manifold-lift") => {
            schema_value::<crate::dto::cr3bp::Cr3bpCenterManifoldLiftDto>()
        }
        Some("cr3bp-state-geometry") => schema_value::<crate::dto::cr3bp::Cr3bpStateGeometryDto>(),
        Some("cr3bp-heteroclinic") => schema_value::<crate::dto::cr3bp::Cr3bpHeteroclinicDto>(),
        Some("continuation") => schema_value::<crate::dto::dynamics::ContinuationDto>(),
        Some("correct") => schema_value::<crate::dto::dynamics::CorrectionDto>(),
        Some("access") => schema_value::<crate::dto::analysis::AccessDto>(),
        Some("coverage-grid") => schema_value::<crate::dto::analysis::CoverageGridDto>(),
        Some("ground-track") => schema_value::<crate::dto::analysis::GroundTrackDto>(),
        Some("plan") | Some("list-recipes") => schema_value::<crate::dto::planning::PlanningDto>(),
        Some(other) => {
            let known = crate::registry::operations()
                .iter()
                .any(|o| o.operation == other);
            if known {
                Err(CliError::unsupported(format!(
                    "schema for operation '{other}' is not yet available in this build"
                )))
            } else {
                Err(CliError::unsupported(format!(
                    "unknown operation '{other}'"
                )))
            }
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

    #[test]
    fn propagate_schema_is_draft_2020_12_object() {
        let schema = schema_for(Some("propagate")).expect("propagate schema");
        let obj = schema.as_object().expect("schema is an object");
        assert_eq!(obj["$schema"], DRAFT_2020_12);
        assert_eq!(obj["type"], "object");
        // Reusable subschemas must be under `$defs`, not `definitions`.
        assert!(
            !obj.contains_key("definitions"),
            "legacy key must be renamed"
        );
        assert!(obj.contains_key("$defs"), "expected $defs map");
        // The top-level spec requires the four core sections.
        let props = obj["properties"].as_object().expect("properties");
        for key in ["spacecraft", "initial_state", "scenario", "options"] {
            assert!(props.contains_key(key), "missing property {key}");
        }
    }

    #[test]
    fn envelope_schema_when_no_operation() {
        let schema = schema_for(None).expect("envelope schema");
        let obj = schema.as_object().expect("schema is an object");
        assert_eq!(obj["$schema"], DRAFT_2020_12);
        let props = obj["properties"].as_object().expect("properties");
        assert!(props.contains_key("operation"));
        assert!(props.contains_key("schema_version"));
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
            .filter(|op| op.implemented)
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
            .filter(|op| !op.implemented)
        {
            let err = schema_for(Some(info.operation)).expect_err("should fail");
            assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
        }
    }

    #[test]
    fn refs_point_at_defs() {
        // Ensure `$ref`s use the `#/$defs/` path so they resolve against the
        // renamed map.
        let schema = schema_for(Some("propagate")).expect("propagate schema");
        let text = serde_json::to_string(&schema).unwrap();
        assert!(!text.contains("#/definitions/"), "no legacy ref paths");
    }
}
