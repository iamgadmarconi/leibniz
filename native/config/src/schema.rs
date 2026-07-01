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

use schemars::JsonSchema;
use schemars::r#gen::{SchemaGenerator, SchemaSettings};
use serde_json::Value;

use crate::error::CliError;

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
        Some("cr3bp-libration-points") => {
            schema_value::<crate::dto::cr3bp::Cr3bpLibrationPointsDto>()
        }
        Some("cr3bp-initial-condition") => {
            schema_value::<crate::dto::cr3bp::Cr3bpInitialConditionDto>()
        }
        Some("cr3bp-orbit-family") => schema_value::<crate::dto::cr3bp::Cr3bpOrbitFamilyDto>(),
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
                Err(CliError::unsupported(format!("unknown operation '{other}'")))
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
        assert!(!obj.contains_key("definitions"), "legacy key must be renamed");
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
    fn known_but_unimplemented_operation_is_unsupported() {
        let err = schema_for(Some("transfer-lambert")).expect_err("should fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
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
