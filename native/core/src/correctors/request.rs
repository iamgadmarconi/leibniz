use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::fixed_step::FixedStepMethod;
use crate::propagation::validate_event_tolerances;

use super::types::{CorrectionSpec, Cr3bpPeriodicOrbitCorrectionSpec, LineSearchOptions};

pub const MAX_CORRECTION_ATTEMPTS: usize = 256;
pub const MAX_STM_STEPS: usize = 200_000;

#[derive(Debug, Clone)]
pub enum CorrectionRequest {
    Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitCorrectionRequest),
}

#[derive(Debug, Clone)]
pub struct Cr3bpPeriodicOrbitCorrectionRequest {
    pub spec: Cr3bpPeriodicOrbitCorrectionSpec,
}

impl CorrectionRequest {
    pub fn from_spec(spec: CorrectionSpec) -> LeibnizResult<Self> {
        let request = match spec {
            CorrectionSpec::Cr3bpPeriodicOrbit(spec) => {
                Self::Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitCorrectionRequest { spec })
            }
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Cr3bpPeriodicOrbit(request) => request.validate(),
        }
    }
}

impl Cr3bpPeriodicOrbitCorrectionRequest {
    pub fn validate(&self) -> LeibnizResult<()> {
        let spec = &self.spec;

        if !spec.mu.is_finite() || spec.mu <= 0.0 || spec.mu >= 1.0 {
            return Err(LeibnizError::validation(
                "cr3bp correction requires mu in the open interval (0, 1)",
            ));
        }
        if spec.initial_state.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "initial_state must contain only finite values",
            ));
        }
        validate_event_tolerances(spec.event_search.xtol, spec.event_search.gtol)?;
        if !spec.event_search.rtol.is_finite() || spec.event_search.rtol <= 0.0 {
            return Err(LeibnizError::validation(
                "event_search.rtol must be finite and > 0",
            ));
        }
        if !spec.event_search.atol.is_finite() || spec.event_search.atol <= 0.0 {
            return Err(LeibnizError::validation(
                "event_search.atol must be finite and > 0",
            ));
        }
        if !spec.event_search.max_step.is_finite() && !spec.event_search.max_step.is_infinite() {
            return Err(LeibnizError::validation(
                "event_search.max_step must be finite or +inf",
            ));
        }
        if spec.event_search.max_step <= 0.0 {
            return Err(LeibnizError::validation(
                "event_search.max_step must be > 0",
            ));
        }
        if !spec.event_search.min_step.is_finite() || spec.event_search.min_step <= 0.0 {
            return Err(LeibnizError::validation(
                "event_search.min_step must be finite and > 0",
            ));
        }
        if spec.event_search.max_step < spec.event_search.min_step {
            return Err(LeibnizError::validation(
                "event_search.max_step must be >= event_search.min_step",
            ));
        }
        if spec.event_search.max_steps == 0 {
            return Err(LeibnizError::validation(
                "event_search.max_steps must be > 0",
            ));
        }
        if spec.convergence.max_attempts == 0
            || spec.convergence.max_attempts > MAX_CORRECTION_ATTEMPTS
        {
            return Err(LeibnizError::validation(format!(
                "convergence.max_attempts must be in 1..={MAX_CORRECTION_ATTEMPTS}"
            )));
        }
        if !spec.convergence.tol.is_finite() || spec.convergence.tol <= 0.0 {
            return Err(LeibnizError::validation(
                "convergence.tol must be finite and > 0",
            ));
        }
        if !spec.convergence.fd_step.is_finite() || spec.convergence.fd_step <= 0.0 {
            return Err(LeibnizError::validation(
                "convergence.fd_step must be finite and > 0",
            ));
        }
        if let Some(max_delta) = spec.convergence.max_delta
            && (!max_delta.is_finite() || max_delta <= 0.0)
        {
            return Err(LeibnizError::validation(
                "convergence.max_delta must be finite and > 0 when provided",
            ));
        }
        validate_line_search(spec.line_search)?;
        if spec.stm_options.steps == 0 || spec.stm_options.steps > MAX_STM_STEPS {
            return Err(LeibnizError::validation(format!(
                "stm_options.steps must be in 1..={MAX_STM_STEPS}"
            )));
        }
        if !matches!(
            spec.stm_options.method,
            FixedStepMethod::Rk4 | FixedStepMethod::Rk6 | FixedStepMethod::Rk8
        ) {
            return Err(LeibnizError::validation(
                "stm_options.method must be a fixed-step Runge-Kutta method",
            ));
        }
        if let Some(guess) = spec.half_period_guess
            && (!guess.is_finite() || guess <= 0.0)
        {
            return Err(LeibnizError::validation(
                "half_period_guess must be finite and > 0 when provided",
            ));
        }
        if let Some(window) = spec.half_period_window
            && (!window.is_finite() || window <= 0.0)
        {
            return Err(LeibnizError::validation(
                "half_period_window must be finite and > 0 when provided",
            ));
        }
        if let Some(target_jacobi) = spec.target_jacobi
            && !target_jacobi.is_finite()
        {
            return Err(LeibnizError::validation(
                "target_jacobi must be finite when provided",
            ));
        }

        Ok(())
    }
}

fn validate_line_search(options: LineSearchOptions) -> LeibnizResult<()> {
    if !options.enabled {
        return Ok(());
    }
    if !options.alpha_reduction.is_finite()
        || options.alpha_reduction <= 0.0
        || options.alpha_reduction >= 1.0
    {
        return Err(LeibnizError::validation(
            "line_search.alpha_reduction must be finite and in (0, 1)",
        ));
    }
    if !options.min_alpha.is_finite() || options.min_alpha <= 0.0 || options.min_alpha > 1.0 {
        return Err(LeibnizError::validation(
            "line_search.min_alpha must be finite and in (0, 1]",
        ));
    }
    if !options.armijo_c.is_finite() || options.armijo_c <= 0.0 || options.armijo_c >= 1.0 {
        return Err(LeibnizError::validation(
            "line_search.armijo_c must be finite and in (0, 1)",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::correctors::types::{CorrectionSpec, Cr3bpPeriodicOrbitCorrectionSpec};

    #[test]
    fn rejects_invalid_mu() {
        let spec = Cr3bpPeriodicOrbitCorrectionSpec::halo(1.5, [0.85, 0.0, 0.01, 0.0, 0.0, 0.0]);
        let err = CorrectionRequest::from_spec(CorrectionSpec::Cr3bpPeriodicOrbit(spec))
            .expect_err("expected invalid mu to fail validation");
        assert!(err.to_string().contains("mu"));
    }
}
