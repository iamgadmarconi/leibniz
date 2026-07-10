//! Typed error hierarchy for the NRLMSIS2.1 subsystem.
//!
//! Replaces the previous stringly-typed `Result<_, String>` API so callers get
//! a structured error with `source`-preserving I/O context, while still bridging
//! cleanly into the crate-wide [`LeibnizError`](crate::runtime::errors::LeibnizError).

use std::path::Path;

use crate::runtime::errors::LeibnizError;

/// Errors produced while initializing or evaluating the NRLMSIS2.1 model.
#[derive(Debug, thiserror::Error)]
pub enum Nrlmsis21Error {
    /// Model construction violated an invariant required by evaluation.
    #[error("invalid NRLMSIS2.1 configuration: {0}")]
    InvalidConfiguration(String),

    /// Space-weather construction or sampling violated its declared contract.
    #[error("invalid space weather: {0}")]
    InvalidSpaceWeather(String),

    /// A model evaluation input was not finite.
    #[error("invalid NRLMSIS2.1 input '{field}': {value}")]
    InvalidInput { field: &'static str, value: f64 },

    /// The MSIS parameter file could not be located.
    #[error("{0}")]
    ParameterFileNotFound(String),

    /// An I/O error occurred while reading the MSIS parameter file.
    ///
    /// The underlying [`std::io::Error`] is preserved as the error `source`.
    #[error("MSIS parameter I/O error: {context}")]
    Io {
        context: String,
        #[source]
        source: std::io::Error,
    },

    /// The MSIS parameter blob had an unexpected size (byte count or length).
    #[error("{0}")]
    ParameterSize(String),

    /// A parameter subset level index was out of range.
    #[error("{0}")]
    ParameterRange(String),

    /// A requested species is not implemented.
    #[error("Species {0} not implemented")]
    SpeciesNotImplemented(usize),

    /// A numeric evaluation failed (e.g. reference-height integrals unavailable).
    #[error("{0}")]
    Evaluation(String),
}

impl Nrlmsis21Error {
    /// Construct an I/O error variant with a human-readable context string.
    pub fn io(context: impl Into<String>, source: std::io::Error) -> Self {
        Self::Io {
            context: context.into(),
            source,
        }
    }
}

impl From<std::io::Error> for Nrlmsis21Error {
    fn from(source: std::io::Error) -> Self {
        Self::Io {
            context: "reading MSIS parameter data".to_string(),
            source,
        }
    }
}

impl From<Nrlmsis21Error> for LeibnizError {
    fn from(err: Nrlmsis21Error) -> Self {
        LeibnizError::External(Box::new(err))
    }
}

/// Helper for building a "parameter file not found" error from a path.
pub(crate) fn parameter_file_not_found(path: &Path) -> Nrlmsis21Error {
    Nrlmsis21Error::ParameterFileNotFound(format!(
        "MSIS parameter set '{}' not found",
        path.display()
    ))
}
