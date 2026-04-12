/// Types for the general-purpose nonlinear optimizer.

/// Bounds on a single decision variable.
#[derive(Debug, Clone, Copy)]
pub struct Bounds {
    pub lower: f64,
    pub upper: f64,
}

impl Bounds {
    pub fn new(lower: f64, upper: f64) -> Self {
        Self { lower, upper }
    }

    pub fn unbounded() -> Self {
        Self {
            lower: f64::NEG_INFINITY,
            upper: f64::INFINITY,
        }
    }

    #[inline]
    pub fn clamp(&self, x: f64) -> f64 {
        x.clamp(self.lower, self.upper)
    }

    #[inline]
    pub fn is_bounded_below(&self) -> bool {
        self.lower.is_finite()
    }

    #[inline]
    pub fn is_bounded_above(&self) -> bool {
        self.upper.is_finite()
    }
}

/// Termination status of an optimization run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TerminationReason {
    Converged,
    MaxIterations,
    StepTooSmall,
    NumericalFailure,
    /// MBH: inner optimizer produced no improvement for `stop` consecutive hops.
    Stagnated,
}

/// Result of an optimization run.
#[derive(Debug, Clone)]
pub struct OptimizationResult {
    /// Optimal decision variables.
    pub x: Vec<f64>,
    /// Objective value at the optimum.
    pub f: f64,
    /// Constraint values at the optimum (equality first, then inequality).
    pub constraints: Vec<f64>,
    /// Number of iterations performed.
    pub iterations: usize,
    /// Total number of objective function evaluations.
    pub f_evals: usize,
    /// Termination reason.
    pub termination: TerminationReason,
}

/// SQP solver configuration.
#[derive(Debug, Clone)]
pub struct SqpOptions {
    /// Maximum number of outer SQP iterations.
    pub max_iterations: usize,
    /// Convergence tolerance on the KKT residual norm.
    pub kkt_tolerance: f64,
    /// Convergence tolerance on the step norm.
    pub step_tolerance: f64,
    /// Convergence tolerance on the objective change.
    pub f_tolerance: f64,
    /// Constraint violation tolerance.
    pub constraint_tolerance: f64,
    /// Finite-difference step size for gradient computation.
    pub finite_diff_step: f64,
    /// Initial penalty parameter for the L1 merit function.
    pub initial_penalty: f64,
    /// Maximum number of line search steps.
    pub max_line_search_steps: usize,
    /// Armijo sufficient decrease parameter (c1).
    pub armijo_c1: f64,
    /// BFGS damping threshold (skip update if curvature condition is too poor).
    pub bfgs_damping_threshold: f64,
}

impl Default for SqpOptions {
    fn default() -> Self {
        Self {
            max_iterations: 200,
            kkt_tolerance: 1.0e-6,
            step_tolerance: 1.0e-10,
            f_tolerance: 1.0e-10,
            constraint_tolerance: 1.0e-6,
            finite_diff_step: 1.0e-7,
            initial_penalty: 10.0,
            max_line_search_steps: 30,
            armijo_c1: 1.0e-4,
            bfgs_damping_threshold: 0.2,
        }
    }
}
