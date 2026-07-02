//! Structured error types for the JIT expression frontend.
//!
//! The parser and compiler previously used `Result<_, String>`, which made
//! every failure an opaque message with no error code or position. These
//! `thiserror` enums let callers distinguish failure modes programmatically and
//! integrate with the crate-wide [`LeibnizError`] via `From`.

use crate::runtime::errors::LeibnizError;

/// Failure while lexing/parsing a mathematical expression into an AST.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum JitParseError {
    /// An unexpected character was encountered by the lexer.
    #[error("unexpected character '{ch}' at position {pos}")]
    UnexpectedChar {
        /// The offending character.
        ch: char,
        /// Zero-based character index in the input.
        pos: usize,
    },
    /// A numeric literal failed to parse as `f64`.
    #[error("invalid number literal: '{text}'")]
    InvalidNumber {
        /// The literal text that failed to parse.
        text: String,
    },
    /// A required token was missing (e.g. a closing paren or bracket).
    #[error("expected {expected}")]
    ExpectedToken {
        /// Human-readable description of what was expected.
        expected: String,
    },
    /// A function was called with the wrong number of arguments.
    #[error("{name}() expects {expected} argument(s), got {actual}")]
    ArityMismatch {
        /// Name of the function as written in the source.
        name: String,
        /// Expected number of arguments.
        expected: usize,
        /// Actual number of arguments supplied.
        actual: usize,
    },
    /// Extra tokens remained after a complete expression was parsed.
    #[error("trailing tokens after expression: {detail}")]
    TrailingTokens {
        /// Debug rendering of the offending token(s).
        detail: String,
    },
}

/// Failure while compiling an AST into bytecode.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum JitCompileError {
    /// A named constant referenced by the expression was not provided.
    #[error("undefined constant: '{name}'")]
    UndefinedConstant {
        /// Name of the missing constant.
        name: String,
    },
}

/// Umbrella error for the JIT frontend, spanning parse and compile phases.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum JitError {
    /// A parse-phase failure.
    #[error(transparent)]
    Parse(#[from] JitParseError),
    /// A compile-phase failure.
    #[error(transparent)]
    Compile(#[from] JitCompileError),
}

impl From<JitParseError> for LeibnizError {
    fn from(err: JitParseError) -> Self {
        LeibnizError::External(Box::new(err))
    }
}

impl From<JitCompileError> for LeibnizError {
    fn from(err: JitCompileError) -> Self {
        LeibnizError::External(Box::new(err))
    }
}

impl From<JitError> for LeibnizError {
    fn from(err: JitError) -> Self {
        LeibnizError::External(Box::new(err))
    }
}
