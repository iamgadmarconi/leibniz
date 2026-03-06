use std::fmt;

#[derive(Debug)]
pub enum LeibnizError {
    Runtime(String),
    ValueError(String),
    /// Wraps an error from an external callback (e.g. a Python RHS or event function).
    External(Box<dyn std::error::Error + Send + Sync>),
}

pub type LeibnizResult<T> = Result<T, LeibnizError>;

impl fmt::Display for LeibnizError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LeibnizError::Runtime(msg) => write!(f, "{msg}"),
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
