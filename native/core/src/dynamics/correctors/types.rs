pub use crate::dynamics::cr3bp::families::Cr3bpPeriodicOrbitFamily;
use crate::{dynamics::dynamics::StmPropagationOptions, dynamics::poincare::singlehit::SingleHitSearchSpec};

/// Armijo sufficient decrease parameter (c1) for backtracking line search.
/// A value of 0.1 requires at least 10% of the predicted descent at each step.
pub const ARMIJO_C1: f64 = 0.1;

/// Step-length shrink factor for Armijo backtracking line search.
/// Each rejected step multiplies alpha by this factor.
pub const ARMIJO_SHRINK: f64 = 0.5;

#[derive(Debug, Clone, Copy)]
pub struct ConvergenceOptions {
    pub max_attempts: usize,
    pub tol: f64,
    pub max_delta: Option<f64>,
    pub fd_step: f64,
}

impl Default for ConvergenceOptions {
    fn default() -> Self {
        Self {
            max_attempts: 50,
            tol: 1.0e-12,
            max_delta: Some(1.0e-2),
            fd_step: 1.0e-8,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct LineSearchOptions {
    pub enabled: bool,
    pub alpha_reduction: f64,
    pub min_alpha: f64,
    pub armijo_c: f64,
}

impl Default for LineSearchOptions {
    fn default() -> Self {
        Self {
            enabled: true,
            alpha_reduction: ARMIJO_SHRINK,
            min_alpha: 1.0e-4,
            armijo_c: ARMIJO_C1,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Cr3bpPeriodicOrbitCorrectionSpec {
    pub mu: f64,
    pub initial_state: [f64; 6],
    pub family: Cr3bpPeriodicOrbitFamily,
    pub target_jacobi: Option<f64>,
    pub half_period_guess: Option<f64>,
    pub half_period_window: Option<f64>,
    pub event_search: SingleHitSearchSpec,
    pub stm_options: StmPropagationOptions,
    pub convergence: ConvergenceOptions,
    pub line_search: LineSearchOptions,
}

impl Cr3bpPeriodicOrbitCorrectionSpec {
    pub fn halo(mu: f64, initial_state: [f64; 6]) -> Self {
        Self {
            mu,
            initial_state,
            family: Cr3bpPeriodicOrbitFamily::Halo,
            target_jacobi: None,
            half_period_guess: None,
            half_period_window: None,
            event_search: SingleHitSearchSpec::default(),
            stm_options: StmPropagationOptions::default(),
            convergence: ConvergenceOptions::default(),
            line_search: LineSearchOptions::default(),
        }
    }

    pub fn lyapunov(mu: f64, initial_state: [f64; 6]) -> Self {
        Self {
            family: Cr3bpPeriodicOrbitFamily::Lyapunov,
            ..Self::halo(mu, initial_state)
        }
    }

    pub fn vertical(mu: f64, initial_state: [f64; 6]) -> Self {
        Self {
            family: Cr3bpPeriodicOrbitFamily::Vertical,
            ..Self::halo(mu, initial_state)
        }
    }
}

#[derive(Debug, Clone)]
pub enum CorrectionSpec {
    Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitCorrectionSpec),
}

#[derive(Debug, Clone)]
pub struct CorrectionResult {
    pub corrected_state: Vec<f64>,
    pub event_state: Vec<f64>,
    pub event_time: f64,
    pub half_period: f64,
    pub iterations: usize,
    pub residual_norm: f64,
    pub residual: Vec<f64>,
}
