#[derive(Debug, thiserror::Error)]
pub enum LeibnizError {
    #[error("validation: {0}")]
    Validation(String),
    #[error("config: {0}")]
    Config(String),
    #[error("integration failed: {0}")]
    Integration(String),
    #[error("{0}")]
    Runtime(String),
    #[error("value: {0}")]
    ValueError(String),
    /// A dimension / length mismatch between two related quantities.
    ///
    /// Unlike the stringly-typed variants above, this carries structured
    /// context (`field`, `expected`, `actual`) so callers can react
    /// programmatically instead of parsing a free-form message.
    #[error("dimension mismatch for '{field}': expected {expected}, got {actual}")]
    DimensionMismatch {
        /// Name of the offending field / argument.
        field: String,
        /// Expected length or dimension.
        expected: usize,
        /// Actual length or dimension supplied.
        actual: usize,
    },
    /// Wraps an error from an external callback (e.g. a Python RHS or event function).
    #[error(transparent)]
    External(Box<dyn std::error::Error + Send + Sync>),
}

pub type LeibnizResult<T> = Result<T, LeibnizError>;

impl From<std::io::Error> for LeibnizError {
    fn from(err: std::io::Error) -> Self {
        LeibnizError::External(Box::new(err))
    }
}

impl LeibnizError {
    pub fn validation(msg: impl Into<String>) -> Self {
        Self::Validation(msg.into())
    }

    pub fn config(msg: impl Into<String>) -> Self {
        Self::Config(msg.into())
    }

    /// Alias for `config` — kept for call-site clarity in model setup code.
    pub fn model_config(msg: impl Into<String>) -> Self {
        Self::Config(msg.into())
    }

    /// Alias for `config` — kept for call-site clarity in provider setup code.
    pub fn provider_config(msg: impl Into<String>) -> Self {
        Self::Config(msg.into())
    }

    /// Alias for `config` — kept for call-site clarity in event setup code.
    pub fn event_config(msg: impl Into<String>) -> Self {
        Self::Config(msg.into())
    }

    pub fn integration(msg: impl Into<String>) -> Self {
        Self::Integration(msg.into())
    }

    pub fn runtime(msg: impl Into<String>) -> Self {
        Self::Runtime(msg.into())
    }

    pub fn value_error(msg: impl Into<String>) -> Self {
        Self::ValueError(msg.into())
    }

    /// Construct a structured [`LeibnizError::DimensionMismatch`].
    pub fn dimension_mismatch(field: impl Into<String>, expected: usize, actual: usize) -> Self {
        Self::DimensionMismatch {
            field: field.into(),
            expected,
            actual,
        }
    }
}
