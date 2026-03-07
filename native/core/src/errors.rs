use std::fmt;

#[derive(Debug)]
pub enum LeibnizError {
    Validation(String),
    ModelConfig(String),
    ProviderConfig(String),
    EventConfig(String),
    Integration(String),
    Runtime(String),
    ValueError(String),
    /// Wraps an error from an external callback (e.g. a Python RHS or event function).
    External(Box<dyn std::error::Error + Send + Sync>),
}

pub type LeibnizResult<T> = Result<T, LeibnizError>;

impl fmt::Display for LeibnizError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LeibnizError::Validation(msg)
            | LeibnizError::ModelConfig(msg)
            | LeibnizError::ProviderConfig(msg)
            | LeibnizError::EventConfig(msg)
            | LeibnizError::Integration(msg)
            | LeibnizError::Runtime(msg) => write!(f, "{msg}"),
            LeibnizError::ValueError(msg) => write!(f, "{msg}"),
            LeibnizError::External(err) => write!(f, "{err}"),
        }
    }
}

impl std::error::Error for LeibnizError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            LeibnizError::External(err) => Some(err.as_ref()),
            _ => None,
        }
    }
}

impl From<std::io::Error> for LeibnizError {
    fn from(err: std::io::Error) -> Self {
        LeibnizError::External(Box::new(err))
    }
}

impl From<String> for LeibnizError {
    fn from(msg: String) -> Self {
        LeibnizError::Runtime(msg)
    }
}

impl From<&str> for LeibnizError {
    fn from(msg: &str) -> Self {
        LeibnizError::Runtime(msg.to_string())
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
}
