//! `leibniz-config`: the agent-native, JSON-config-driven interface to
//! `native-core`.
//!
//! This crate owns ALL serde. `native-core` has no serde derives, so every
//! request is expressed here as a *mirror DTO* that converts into a core type
//! through the core's public validated constructors. DTOs perform only
//! string-enum parsing; all structural validation is delegated to core
//! `::new()` constructors (the `Validatable`/`Validated<T>` pattern).
//!
//! The two public entry points are [`registry::operations`] (the static
//! catalog) and [`registry::dispatch`] (run one operation against a
//! [`Context`](native_core::runtime::context::Context)).

pub mod dto;
pub mod error;
pub mod operations;
pub mod output;
pub mod registry;
#[cfg(feature = "schema")]
pub mod schema;
pub mod translate;

pub use error::{CliError, ErrorKind};
pub use registry::{Backend, OperationInfo, OperationOutput, dispatch, operations};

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
pub struct OperationEnvelope {
    /// Schema version of this envelope (e.g. `"1"`).
    pub schema_version: String,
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

/// Output shaping options controlling which result fields are emitted and in
/// what trajectory representation.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct OutputOptions {
    /// Optional allow-list of result field names to include.
    pub include: Option<Vec<String>>,
    /// Optional trajectory serialization format hint.
    pub trajectory_format: Option<String>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn envelope_defaults_spec_and_output() {
        let env: OperationEnvelope =
            serde_json::from_str(r#"{"schema_version":"1","operation":"simulate"}"#).unwrap();
        assert_eq!(env.schema_version, "1");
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
}
