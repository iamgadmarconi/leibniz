use super::types::{CorrectionSpec, Cr3bpPeriodicOrbitCorrectionSpec, LineSearchOptions};
use crate::{
    dynamics::{integrators::fixed_step::FixedStepMethod, propagation::validate_event_tolerances},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            require_all_finite, require_in_open_interval, require_optional_finite,
            require_optional_positive_finite, require_positive_finite,
        },
    },
};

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

        require_in_open_interval(spec.mu, 0.0, 1.0, "cr3bp correction mu")?;
        require_all_finite(&spec.initial_state, "initial_state")?;
        validate_event_tolerances(spec.event_search.xtol, spec.event_search.gtol)?;
        require_positive_finite(spec.event_search.rtol, "event_search.rtol")?;
        require_positive_finite(spec.event_search.atol, "event_search.atol")?;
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
        require_positive_finite(spec.event_search.min_step, "event_search.min_step")?;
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
        require_positive_finite(spec.convergence.tol, "convergence.tol")?;
        require_positive_finite(spec.convergence.fd_step, "convergence.fd_step")?;
        require_optional_positive_finite(spec.convergence.max_delta, "convergence.max_delta")?;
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
        require_optional_positive_finite(spec.half_period_guess, "half_period_guess")?;
        require_optional_positive_finite(spec.half_period_window, "half_period_window")?;
        require_optional_finite(spec.target_jacobi, "target_jacobi")?;

        Ok(())
    }
}

fn validate_line_search(options: LineSearchOptions) -> LeibnizResult<()> {
    if !options.enabled {
        return Ok(());
    }
    require_in_open_interval(
        options.alpha_reduction,
        0.0,
        1.0,
        "line_search.alpha_reduction",
    )?;
    if !options.min_alpha.is_finite() || options.min_alpha <= 0.0 || options.min_alpha > 1.0 {
        return Err(LeibnizError::validation(
            "line_search.min_alpha must be finite and in (0, 1]",
        ));
    }
    require_in_open_interval(options.armijo_c, 0.0, 1.0, "line_search.armijo_c")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::correctors::types::{CorrectionSpec, Cr3bpPeriodicOrbitCorrectionSpec};

    #[test]
    fn rejects_invalid_mu() {
        let spec = Cr3bpPeriodicOrbitCorrectionSpec::halo(1.5, [0.85, 0.0, 0.01, 0.0, 0.0, 0.0]);
        let err = CorrectionRequest::from_spec(CorrectionSpec::Cr3bpPeriodicOrbit(spec))
            .expect_err("expected invalid mu to fail validation");
        assert!(err.to_string().contains("mu"));
    }
}
