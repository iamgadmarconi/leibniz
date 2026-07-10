use std::fmt;

use super::request::LambertRequest;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferPath {
    ShortWay,
    LongWay,
}

impl TransferPath {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ShortWay => "short",
            Self::LongWay => "long",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "short" | "shortway" | "short_way" => Some(Self::ShortWay),
            "long" | "longway" | "long_way" => Some(Self::LongWay),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MultiRevBranch {
    Right,
    Left,
}

impl MultiRevBranch {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Right => "right",
            Self::Left => "left",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "right" | "rightbranch" | "right_branch" => Some(Self::Right),
            "left" | "leftbranch" | "left_branch" => Some(Self::Left),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LambertSolverKind {
    Izzo,
    LancasterBlanchard,
}

impl LambertSolverKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Izzo => "izzo",
            Self::LancasterBlanchard => "lancaster_blanchard",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LambertSpec {
    pub r1: [f64; 3],
    pub r2: [f64; 3],
    pub tof_seconds: f64,
    pub revolutions: usize,
    pub mu: f64,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LambertSolution {
    v1: [f64; 3],
    v2: [f64; 3],
    extremal_distances: [f64; 2],
    solver: LambertSolverKind,
}

impl LambertSolution {
    pub(crate) fn try_new(
        v1: [f64; 3],
        v2: [f64; 3],
        extremal_distances: [f64; 2],
        solver: LambertSolverKind,
    ) -> Result<Self, LambertSolveError> {
        let solution = Self {
            v1,
            v2,
            extremal_distances,
            solver,
        };
        solution.validate()?;
        Ok(solution)
    }

    pub fn v1(&self) -> [f64; 3] {
        self.v1
    }

    pub fn v2(&self) -> [f64; 3] {
        self.v2
    }

    pub fn extremal_distances(&self) -> [f64; 2] {
        self.extremal_distances
    }

    pub fn solver(&self) -> LambertSolverKind {
        self.solver
    }

    pub(crate) fn validate(&self) -> Result<(), LambertSolveError> {
        if self
            .v1
            .iter()
            .chain(&self.v2)
            .any(|value| !value.is_finite())
        {
            return Err(LambertSolveError::numerical_failure(
                "Lambert solver produced a non-finite velocity",
            ));
        }
        if self
            .extremal_distances
            .iter()
            .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(LambertSolveError::numerical_failure(
                "Lambert solver produced a non-finite or negative extremal distance",
            ));
        }
        if self.extremal_distances[0] > self.extremal_distances[1] {
            return Err(LambertSolveError::numerical_failure(
                "Lambert solver produced unordered extremal distances",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum LambertSolveError {
    DegenerateGeometry(String),
    NoSolution(String),
    NumericalFailure(String),
}

impl LambertSolveError {
    pub(crate) fn degenerate_geometry(message: impl Into<String>) -> Self {
        Self::DegenerateGeometry(message.into())
    }

    pub(crate) fn no_solution(message: impl Into<String>) -> Self {
        Self::NoSolution(message.into())
    }

    pub(crate) fn numerical_failure(message: impl Into<String>) -> Self {
        Self::NumericalFailure(message.into())
    }
}

impl fmt::Display for LambertSolveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DegenerateGeometry(message)
            | Self::NoSolution(message)
            | Self::NumericalFailure(message) => write!(f, "{message}"),
        }
    }
}

impl std::error::Error for LambertSolveError {}

/// Strategy trait for Lambert problem solvers.
///
/// Each implementation encapsulates a different numerical algorithm.
/// `LambertService` dispatches through a chain of solvers with fallback.
pub(crate) trait LambertSolver: Send + Sync {
    fn solve(&self, request: &LambertRequest) -> Result<LambertSolution, LambertSolveError>;
}
