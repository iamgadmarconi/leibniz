//! Structured CLI error type with stable JSON serialization and exit-code mapping.
//!
//! The exit-code policy mirrors `native/bindings/src/support/py_errors.rs`:
//! validation / value errors map to a `PyValueError` (exit code 2 here), while
//! config / integration / runtime / external errors map to a `PyRuntimeError`
//! (exit code 1 here). Parse errors (malformed JSON) and unsupported operations
//! are treated as caller-fixable input problems and therefore use exit code 2.

use native_core::runtime::errors::LeibnizError;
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
#[derive(Debug, Clone)]
pub struct CliError {
    /// Coarse classification.
    pub kind: ErrorKind,
    /// Human-readable message.
    pub message: String,
    /// Optional JSON-pointer-ish path locating the offending input.
    pub path: Option<String>,
}

impl CliError {
    /// Construct an error of the given kind.
    pub fn new(kind: ErrorKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            message: message.into(),
            path: None,
        }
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

impl std::error::Error for CliError {}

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
            LeibnizError::Integration(msg) | LeibnizError::Runtime(msg) => CliError::runtime(msg),
            LeibnizError::External(err) => CliError::runtime(err.to_string()),
        }
    }
}

impl From<serde_json::Error> for CliError {
    fn from(err: serde_json::Error) -> Self {
        CliError::parse(err.to_string())
    }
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
    fn json_envelope_shape() {
        let e = CliError::validation("bad mass").at("/spec/mass_kg");
        let v = e.to_json();
        assert_eq!(v["ok"], serde_json::Value::Bool(false));
        assert_eq!(v["error"]["kind"], "validation");
        assert_eq!(v["error"]["message"], "bad mass");
        assert_eq!(v["error"]["path"], "/spec/mass_kg");
        assert_eq!(v["error"]["exit_code"], 2);
    }
}
