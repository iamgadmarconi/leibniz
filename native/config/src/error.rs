//! Structured CLI error type with stable JSON serialization and exit-code mapping.
//!
//! The exit-code policy mirrors `native/bindings/src/support/py_errors.rs`:
//! validation / value errors map to a `PyValueError` (exit code 2 here), while
//! config / integration / runtime / external errors map to a `PyRuntimeError`
//! (exit code 1 here). Parse errors (malformed JSON) and unsupported operations
//! are treated as caller-fixable input problems and therefore use exit code 2.

use std::sync::Arc;

use native_core::runtime::errors::LeibnizError;
use serde::de::{DeserializeOwned, IntoDeserializer};
use serde_json::{Value, json};

/// Coarse classification of a CLI failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ErrorKind {
    /// A domain validation failure (bad physical values, inconsistent state).
    Validation,
    /// The input could not be parsed (malformed JSON, bad enum string).
    Parse,
    /// A configuration / setup failure (missing kernels, bad options).
    Config,
    /// A runtime / integration failure during computation.
    Runtime,
    /// The requested operation is not (yet) implemented by this build.
    Unsupported,
}

impl ErrorKind {
    /// Stable lowercase tag used in the JSON envelope.
    pub fn as_str(self) -> &'static str {
        match self {
            ErrorKind::Validation => "validation",
            ErrorKind::Parse => "parse",
            ErrorKind::Config => "config",
            ErrorKind::Runtime => "runtime",
            ErrorKind::Unsupported => "unsupported",
        }
    }
}

/// A structured, serializable error returned by every config/CLI operation.
///
/// Only `kind` / `message` / `path` are serialized into the JSON envelope; the
/// optional `source` preserves the underlying error chain (notably a
/// [`LeibnizError::External`] wrapping an [`std::io::Error`] or a callback error)
/// for downstream consumers that walk [`std::error::Error::source`]. It is boxed
/// behind an [`Arc`] so `CliError` can remain `Clone`.
#[derive(Debug, Clone)]
pub struct CliError {
    /// Coarse classification.
    pub kind: ErrorKind,
    /// Human-readable message.
    pub message: String,
    /// Optional JSON-pointer-ish path locating the offending input.
    pub path: Option<String>,
    /// Optional underlying cause, preserved for the [`std::error::Error`] chain
    /// (never serialized into the JSON envelope).
    source: Option<Arc<dyn std::error::Error + Send + Sync>>,
}

impl CliError {
    /// Construct an error of the given kind.
    pub fn new(kind: ErrorKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            message: message.into(),
            path: None,
            source: None,
        }
    }

    /// Attach an underlying cause, preserving it for the [`std::error::Error`]
    /// chain. The source is never serialized into the JSON envelope.
    pub fn with_source(mut self, source: impl std::error::Error + Send + Sync + 'static) -> Self {
        self.source = Some(Arc::new(source));
        self
    }

    /// A validation error (exit code 2).
    pub fn validation(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Validation, message)
    }

    /// A parse error (exit code 2).
    pub fn parse(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Parse, message)
    }

    /// A config error (exit code 1).
    pub fn config(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Config, message)
    }

    /// A runtime error (exit code 1).
    pub fn runtime(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Runtime, message)
    }

    /// An unsupported-operation error (exit code 2).
    pub fn unsupported(message: impl Into<String>) -> Self {
        Self::new(ErrorKind::Unsupported, message)
    }

    /// Attach a JSON-pointer-ish path to this error, returning self for chaining.
    pub fn at(mut self, path: &str) -> Self {
        self.path = Some(path.to_string());
        self
    }

    /// Process exit code for this error.
    ///
    /// Validation / Parse / Unsupported => 2 (caller input is fixable).
    /// Config / Runtime => 1.
    pub fn exit_code(&self) -> i32 {
        match self.kind {
            ErrorKind::Validation | ErrorKind::Parse | ErrorKind::Unsupported => 2,
            ErrorKind::Config | ErrorKind::Runtime => 1,
        }
    }

    /// Serialize to the stable error envelope:
    /// `{"ok":false,"error":{kind,message,path,exit_code}}`.
    pub fn to_json(&self) -> Value {
        json!({
            "ok": false,
            "error": {
                "kind": self.kind.as_str(),
                "message": self.message,
                "path": self.path,
                "exit_code": self.exit_code(),
            }
        })
    }
}

impl std::fmt::Display for CliError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match &self.path {
            Some(p) => write!(f, "{} error at {}: {}", self.kind.as_str(), p, self.message),
            None => write!(f, "{} error: {}", self.kind.as_str(), self.message),
        }
    }
}

impl std::error::Error for CliError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        self.source
            .as_ref()
            .map(|s| &**s as &(dyn std::error::Error + 'static))
    }
}

impl From<LeibnizError> for CliError {
    fn from(err: LeibnizError) -> Self {
        // Mirror native/bindings/src/support/py_errors.rs:
        //   Validation | Config | ValueError -> PyValueError
        //   Runtime | Integration -> PyRuntimeError
        //   External -> PyRuntimeError
        // but split Config out as exit code 1 (Config/Runtime) per the IO contract,
        // keeping Validation/ValueError as exit code 2.
        match err {
            LeibnizError::Validation(msg) | LeibnizError::ValueError(msg) => {
                CliError::validation(msg)
            }
            LeibnizError::Config(msg) => CliError::config(msg),
            // A dimension / length mismatch is a caller-fixable input problem;
            // map it to a validation error, rendering its structured context via
            // the `thiserror` `Display` impl.
            dim @ LeibnizError::DimensionMismatch { .. } => CliError::validation(dim.to_string()),
            LeibnizError::Integration(msg) | LeibnizError::Runtime(msg) => CliError::runtime(msg),
            // Preserve the boxed underlying cause (e.g. an `io::Error` or a
            // callback error) as the `source()` of the resulting error rather
            // than discarding it via `to_string()`, so downstream consumers can
            // still walk the error chain.
            LeibnizError::External(err) => {
                let message = err.to_string();
                CliError {
                    kind: ErrorKind::Runtime,
                    message,
                    path: None,
                    source: Some(Arc::from(err)),
                }
            }
        }
    }
}

impl From<serde_json::Error> for CliError {
    fn from(err: serde_json::Error) -> Self {
        CliError::parse(err.to_string())
    }
}

/// Deserialize an operation spec while preserving the exact nested location
/// reported by serde as a JSON Pointer rooted at `/spec`.
pub(crate) fn deserialize_spec<T: DeserializeOwned>(spec: Value) -> Result<T, CliError> {
    serde_path_to_error::deserialize(spec.into_deserializer()).map_err(|error| {
        let mut pointer = String::from("/spec");
        let mut last_token = None;
        for segment in error.path().iter() {
            use serde_path_to_error::Segment;

            let token = match segment {
                Segment::Seq { index } => index.to_string(),
                Segment::Map { key } => escape_json_pointer_token(key),
                Segment::Enum { variant } => escape_json_pointer_token(variant),
                Segment::Unknown => continue,
            };
            pointer.push('/');
            pointer.push_str(&token);
            last_token = Some(token);
        }

        let message = error.inner().to_string();
        if let Some(field) = unknown_field_name(&message) {
            let field = escape_json_pointer_token(field);
            if last_token.as_deref() != Some(field.as_str()) {
                pointer.push('/');
                pointer.push_str(&field);
            }
        }

        if message.contains(crate::dto::RETAINED_DATA_LIMIT_ERROR) {
            CliError::validation(message).at(&pointer)
        } else {
            CliError::parse(message).at(&pointer)
        }
    })
}

fn escape_json_pointer_token(token: &str) -> String {
    token.replace('~', "~0").replace('/', "~1")
}

fn unknown_field_name(message: &str) -> Option<&str> {
    let rest = message.strip_prefix("unknown field `")?;
    rest.split_once('`').map(|(field, _)| field)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exit_codes_follow_policy() {
        assert_eq!(CliError::validation("x").exit_code(), 2);
        assert_eq!(CliError::parse("x").exit_code(), 2);
        assert_eq!(CliError::unsupported("x").exit_code(), 2);
        assert_eq!(CliError::config("x").exit_code(), 1);
        assert_eq!(CliError::runtime("x").exit_code(), 1);
    }

    #[test]
    fn leibniz_error_mapping() {
        assert_eq!(
            CliError::from(LeibnizError::Validation("v".into())).kind,
            ErrorKind::Validation
        );
        assert_eq!(
            CliError::from(LeibnizError::ValueError("v".into())).kind,
            ErrorKind::Validation
        );
        assert_eq!(
            CliError::from(LeibnizError::Config("c".into())).kind,
            ErrorKind::Config
        );
        assert_eq!(
            CliError::from(LeibnizError::Integration("i".into())).kind,
            ErrorKind::Runtime
        );
        assert_eq!(
            CliError::from(LeibnizError::Runtime("r".into())).kind,
            ErrorKind::Runtime
        );
    }

    #[test]
    fn external_error_preserves_source_chain() {
        use std::error::Error as _;

        let io = std::io::Error::other("disk gone");
        let leibniz = LeibnizError::External(Box::new(io));
        let cli = CliError::from(leibniz);
        assert_eq!(cli.kind, ErrorKind::Runtime);
        // The underlying cause survives on `source()` rather than being flattened.
        let source = cli.source().expect("external cause must survive");
        assert!(source.to_string().contains("disk gone"));
    }

    #[test]
    fn json_envelope_shape() {
        let e = CliError::validation("bad mass").at("/spec/mass_kg");
        let v = e.to_json();
        assert_eq!(v["ok"], serde_json::Value::Bool(false));
        assert_eq!(v["error"]["kind"], "validation");
        assert_eq!(v["error"]["message"], "bad mass");
        assert_eq!(v["error"]["path"], "/spec/mass_kg");
        assert_eq!(v["error"]["exit_code"], 2);
    }

    #[test]
    fn deserialize_spec_preserves_nested_sequence_path() {
        #[derive(Debug, serde::Deserialize)]
        struct Root {
            #[expect(
                dead_code,
                reason = "field exists only to exercise serde path tracking"
            )]
            entries: Vec<Entry>,
        }

        #[derive(Debug, serde::Deserialize)]
        struct Entry {
            #[expect(
                dead_code,
                reason = "field exists only to exercise serde path tracking"
            )]
            value: f64,
        }

        let error = deserialize_spec::<Root>(serde_json::json!({
            "entries": [{ "value": 1.0 }, { "value": "bad" }]
        }))
        .expect_err("nested type mismatch must fail");

        assert_eq!(error.path.as_deref(), Some("/spec/entries/1/value"));
    }

    #[test]
    fn deserialize_spec_appends_unknown_field_missing_from_serde_path() {
        #[derive(Debug, serde::Deserialize)]
        #[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
        enum Tagged {
            Item {
                #[expect(
                    dead_code,
                    reason = "field exists only to exercise serde path tracking"
                )]
                value: f64,
            },
        }

        #[derive(Debug, serde::Deserialize)]
        struct Root {
            #[expect(
                dead_code,
                reason = "field exists only to exercise serde path tracking"
            )]
            tagged: Tagged,
        }

        let error = deserialize_spec::<Root>(serde_json::json!({
            "tagged": { "type": "item", "value": 1.0, "bad/key~": true }
        }))
        .expect_err("unknown nested field must fail");

        assert_eq!(error.path.as_deref(), Some("/spec/tagged/bad~1key~0"));
    }

    #[test]
    fn retained_data_deserialization_limits_are_validation_errors_with_paths() {
        fn deserialize_two<'de, D>(deserializer: D) -> Result<Vec<u64>, D::Error>
        where
            D: serde::Deserializer<'de>,
        {
            crate::dto::deserialize_bounded_vec::<_, _, 2>(deserializer)
        }

        #[derive(Debug, serde::Deserialize)]
        struct Root {
            #[serde(deserialize_with = "deserialize_two")]
            #[expect(
                dead_code,
                reason = "field exists only to exercise retained-data error mapping"
            )]
            entries: Vec<u64>,
        }

        let error = deserialize_spec::<Root>(serde_json::json!({"entries": [1, 2, 3]}))
            .expect_err("oversized retained data must fail at deserialization");
        assert_eq!(error.kind, ErrorKind::Validation);
        assert_eq!(error.path.as_deref(), Some("/spec/entries"));
    }
}
