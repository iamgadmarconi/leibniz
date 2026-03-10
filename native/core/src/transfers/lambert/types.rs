use std::fmt;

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
    pub v1: [f64; 3],
    pub v2: [f64; 3],
    pub extremal_distances: [f64; 2],
    pub solver: LambertSolverKind,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LambertPorkchopSolution {
    pub c3_departure_grid: Vec<f64>,
    pub v_inf_arrival_grid: Vec<f64>,
    pub tof_days_grid: Vec<f64>,
    pub n_departures: usize,
    pub n_arrivals: usize,
    pub feasible_count: usize,
    pub best_departure_index: Option<usize>,
    pub best_arrival_index: Option<usize>,
    pub best_c3_departure: Option<f64>,
    pub best_v_inf_arrival: Option<f64>,
    pub best_tof_days: Option<f64>,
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
