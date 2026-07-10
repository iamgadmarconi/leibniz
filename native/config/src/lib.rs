//! `leibniz-config`: the agent-native, JSON-config-driven interface to
//! `native-core`.
//!
//! This crate owns ALL serde. `native-core` has no serde derives, so every
//! request is expressed here as a *mirror DTO* that converts into a core type
//! through the core's public validated constructors. DTOs perform only
//! string-enum parsing; all structural validation is delegated to core
//! `::new()` constructors (the `Validatable`/`Validated<T>` pattern).
//!
//! The public application entry points are [`registry::operations`] (the
//! static catalog), [`registry::dispatch`] (run one operation), and
//! [`registry::validate`] (perform executable preparation against the same
//! [`Context`](native_core::runtime::context::Context) and capabilities).

pub mod dto;
pub mod error;
pub mod operations;
pub mod output;
pub mod registry;
#[cfg(feature = "schema")]
pub mod schema;
pub mod translate;

/// Maximum UTF-8 JSON input accepted by the CLI before envelope/spec staging.
///
/// Operation DTOs apply finer per-field and aggregate work budgets. This
/// process-wide ingress ceiling bounds the raw byte buffer and `serde_json::Value`
/// that necessarily exist before an operation-specific DTO can be selected.
pub const MAX_OPERATION_INPUT_BYTES: usize = 16 * 1024 * 1024;

pub use error::{CliError, ErrorKind};
pub use registry::{
    Backend, BackendRequirement, ExecutableValidation, OperationAvailability, OperationInfo,
    OperationOutput, OutputPolicy, OutputProjection, ValidationLevel, dispatch,
    dispatch_with_projection, operations,
};

/// Emit the JSON Schema (draft 2020-12) for an operation spec, or the envelope
/// when `operation` is `None`.
///
/// This is the stable entry point the CLI calls regardless of build features.
/// When the crate is built **without** the `schema` feature it returns a
/// `config` [`CliError`] explaining that schema support must be enabled; with
/// the feature it delegates to [`schema::schema_for`].
#[cfg(feature = "schema")]
pub fn schema_for(operation: Option<&str>) -> Result<serde_json::Value, CliError> {
    schema::schema_for(operation)
}

/// Feature-off stub: schema generation requires the `schema` feature.
#[cfg(not(feature = "schema"))]
pub fn schema_for(_operation: Option<&str>) -> Result<serde_json::Value, CliError> {
    Err(CliError::config(
        "schema generation requires building leibniz-config with the `schema` feature \
         (e.g. `cargo build -p leibniz-config -p leibniz-cli --features leibniz-config/schema`)",
    ))
}

/// Re-export the core error type so downstream crates can map it without a
/// direct `native-core` dependency.
pub use native_core::runtime::errors::LeibnizError;
use serde::{Deserialize, Serialize};

/// Top-level envelope for a JSON-config-driven run.
///
/// `spec` is operation-specific and left as raw JSON until [`dispatch`]
/// (and later phases) deserialize it into the appropriate mirror DTO.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct OperationEnvelope {
    /// Strictly supported schema version of this envelope.
    pub schema_version: SchemaVersion,
    /// The operation to run (must appear in [`operations`]).
    pub operation: String,
    /// Operation-specific specification, deserialized later by `dispatch`.
    #[serde(default)]
    pub spec: serde_json::Value,
    /// Output shaping options.
    #[serde(default)]
    pub output: OutputOptions,
    /// Environment setup applied before dispatch: extra SPICE kernels and
    /// custom bodies (kernel-, Keplerian-, or TLE-backed).
    #[serde(default)]
    pub environment: dto::EnvironmentSetupDto,
}

/// Reserved output-shaping options.
///
/// V1 catalog entries use `canonical_only` output and reject either field when
/// authored. Keeping the typed object in the envelope reserves a strict,
/// forward-compatible location for a future operation that explicitly
/// advertises and implements shaping.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct OutputOptions {
    /// Reserved field allow-list; unsupported under `canonical_only`.
    pub include: Option<Vec<String>>,
    /// Reserved trajectory format; unsupported under `canonical_only`.
    pub trajectory_format: Option<String>,
}

/// Supported operation-envelope schema versions.
///
/// Deserialization rejects every value other than `"1"`; callers therefore
/// cannot accidentally run a document under an unknown compatibility contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum SchemaVersion {
    /// The initial operation-envelope contract.
    #[serde(rename = "1")]
    V1,
}

impl Default for SchemaVersion {
    fn default() -> Self {
        Self::V1
    }
}

impl std::fmt::Display for SchemaVersion {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::V1 => f.write_str("1"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn envelope_defaults_spec_and_output() {
        let env: OperationEnvelope =
            serde_json::from_str(r#"{"schema_version":"1","operation":"simulate"}"#).unwrap();
        assert_eq!(env.schema_version, SchemaVersion::V1);
        assert_eq!(env.operation, "simulate");
        assert!(env.spec.is_null());
        assert!(env.output.include.is_none());
        assert!(env.output.trajectory_format.is_none());
    }

    #[test]
    fn envelope_roundtrips_spec() {
        let env: OperationEnvelope = serde_json::from_str(
            r#"{"schema_version":"1","operation":"simulate","spec":{"k":1},"output":{"include":["trajectory"]}}"#,
        )
        .unwrap();
        assert_eq!(env.spec["k"], 1);
        assert_eq!(env.output.include.unwrap(), vec!["trajectory".to_string()]);
    }

    #[test]
    fn envelope_rejects_unsupported_schema_version_explicitly() {
        let error = serde_json::from_str::<OperationEnvelope>(
            r#"{"schema_version":"2","operation":"simulate"}"#,
        )
        .expect_err("unknown schema versions must be rejected");

        let message = error.to_string();
        assert!(message.contains("unknown variant `2`"), "{message}");
        assert!(message.contains("expected `1`"), "{message}");
    }

    #[test]
    fn envelope_and_output_options_reject_unknown_fields() {
        let envelope_error = serde_json::from_str::<OperationEnvelope>(
            r#"{"schema_version":"1","operation":"simulate","mystery":true}"#,
        )
        .expect_err("unknown envelope fields must be rejected");
        assert!(
            envelope_error
                .to_string()
                .contains("unknown field `mystery`")
        );

        let output_error = serde_json::from_str::<OperationEnvelope>(
            r#"{"schema_version":"1","operation":"simulate","output":{"mystery":true}}"#,
        )
        .expect_err("unknown output fields must be rejected");
        assert!(output_error.to_string().contains("unknown field `mystery`"));
    }
}
