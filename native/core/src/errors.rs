#[derive(Debug, thiserror::Error)]
pub enum LeibnizError {
    #[error("{0}")]
    Validation(String),
    #[error("{0}")]
    ModelConfig(String),
    #[error("{0}")]
    ProviderConfig(String),
    #[error("{0}")]
    EventConfig(String),
    #[error("{0}")]
    Integration(String),
    #[error("{0}")]
    Runtime(String),
    #[error("{0}")]
    ValueError(String),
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

    pub fn model_config(msg: impl Into<String>) -> Self {
        Self::ModelConfig(msg.into())
    }

    pub fn provider_config(msg: impl Into<String>) -> Self {
        Self::ProviderConfig(msg.into())
    }

    pub fn event_config(msg: impl Into<String>) -> Self {
        Self::EventConfig(msg.into())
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
}
