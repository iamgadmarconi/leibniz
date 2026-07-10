/// Types for the general-purpose nonlinear optimizer.
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Bounds on a single decision variable.
#[derive(Debug, Clone, Copy)]
pub struct Bounds {
    pub(crate) lower: f64,
    pub(crate) upper: f64,
}

impl Bounds {
    pub fn try_new(lower: f64, upper: f64) -> LeibnizResult<Self> {
        if lower.is_nan() || upper.is_nan() || lower > upper {
            return Err(LeibnizError::validation(format!(
                "optimization bounds must be ordered non-NaN values, got [{lower}, {upper}]"
            )));
        }
        Ok(Self { lower, upper })
    }

    pub(crate) fn new(lower: f64, upper: f64) -> Self {
        Self { lower, upper }
    }

    pub fn unbounded() -> Self {
        Self {
            lower: f64::NEG_INFINITY,
            upper: f64::INFINITY,
        }
    }

    pub const fn lower(self) -> f64 {
        self.lower
    }

    pub const fn upper(self) -> f64 {
        self.upper
    }

    pub(crate) fn validate(self, label: &str) -> LeibnizResult<()> {
        if self.lower.is_nan() || self.upper.is_nan() || self.lower > self.upper {
            return Err(LeibnizError::validation(format!(
                "{label} must be ordered non-NaN values, got [{}, {}]",
                self.lower, self.upper
            )));
        }
        Ok(())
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

/// Validate an optimizer result payload before a meta-algorithm or domain
/// orchestrator treats its decision vector as a best-known candidate.
///
/// Termination and convergence are deliberately not part of this structural
/// contract. A bounded solver may exhaust its iteration budget while still
/// returning a finite, in-bounds incumbent that callers can report without
/// claiming convergence.
pub(crate) fn validate_result_payload(
    result: &OptimizationResult,
    dimension: usize,
    equality_constraints: usize,
    inequality_constraints: usize,
    bounds: &[Bounds],
    label: &str,
) -> LeibnizResult<()> {
    if result.x.len() != dimension {
        return Err(LeibnizError::dimension_mismatch(
            format!("{label} decision vector"),
            dimension,
            result.x.len(),
        ));
    }
    let expected_constraints = equality_constraints
        .checked_add(inequality_constraints)
        .ok_or_else(|| LeibnizError::runtime(format!("{label} constraint count overflows")))?;
    if result.constraints.len() != expected_constraints {
        return Err(LeibnizError::dimension_mismatch(
            format!("{label} constraint vector"),
            expected_constraints,
            result.constraints.len(),
        ));
    }
    if !result.f.is_finite()
        || result.x.iter().any(|value| !value.is_finite())
        || result.constraints.iter().any(|value| !value.is_finite())
    {
        return Err(LeibnizError::runtime(format!(
            "{label} returned non-finite decisions, objective, or constraints"
        )));
    }
    if bounds.len() != dimension {
        return Err(LeibnizError::dimension_mismatch(
            format!("{label} bounds"),
            dimension,
            bounds.len(),
        ));
    }
    if let Some((index, bound)) = bounds.iter().copied().enumerate().find(|(_, bound)| {
        !bound.lower.is_finite() || !bound.upper.is_finite() || bound.lower > bound.upper
    }) {
        return Err(LeibnizError::runtime(format!(
            "{label} has invalid bound {index}=[{}, {}]",
            bound.lower, bound.upper
        )));
    }
    if let Some((index, value)) = result
        .x
        .iter()
        .copied()
        .enumerate()
        .find(|(index, value)| *value < bounds[*index].lower || *value > bounds[*index].upper)
    {
        return Err(LeibnizError::runtime(format!(
            "{label} returned decision {index}={value} outside [{}, {}]",
            bounds[index].lower, bounds[index].upper
        )));
    }
    Ok(())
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

impl SqpOptions {
    pub(crate) fn validate_for_problem(
        &self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<()> {
        self.work_for_problem(variables, equality_constraints, inequality_constraints)
            .map(|_| ())
    }

    pub(crate) fn work_for_problem(
        &self,
        variables: usize,
        equality_constraints: usize,
        inequality_constraints: usize,
    ) -> LeibnizResult<crate::math::optimization::budget::OptimizationWork> {
        let work = crate::math::optimization::budget::OptimizationWorkBudget.sqp_work(
            variables,
            equality_constraints,
            inequality_constraints,
            self.max_iterations,
            self.max_line_search_steps,
        )?;
        for (label, value) in [
            ("KKT tolerance", self.kkt_tolerance),
            ("step tolerance", self.step_tolerance),
            ("objective tolerance", self.f_tolerance),
            ("constraint tolerance", self.constraint_tolerance),
        ] {
            if !value.is_finite() || value < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "SQP {label} must be finite and nonnegative, got {value}"
                )));
            }
        }
        if !self.finite_diff_step.is_finite() || self.finite_diff_step <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "SQP finite-difference step must be finite and positive, got {}",
                self.finite_diff_step
            )));
        }
        if !self.initial_penalty.is_finite() || self.initial_penalty <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "SQP initial penalty must be finite and positive, got {}",
                self.initial_penalty
            )));
        }
        if !self.armijo_c1.is_finite() || self.armijo_c1 <= 0.0 || self.armijo_c1 >= 1.0 {
            return Err(LeibnizError::validation(format!(
                "SQP Armijo parameter must be finite and in (0, 1), got {}",
                self.armijo_c1
            )));
        }
        if !self.bfgs_damping_threshold.is_finite()
            || self.bfgs_damping_threshold <= 0.0
            || self.bfgs_damping_threshold >= 1.0
        {
            return Err(LeibnizError::validation(format!(
                "SQP BFGS damping threshold must be finite and in (0, 1), got {}",
                self.bfgs_damping_threshold
            )));
        }
        Ok(work)
    }
}
