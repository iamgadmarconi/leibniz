use crate::{
    dynamics::integrators::IntegrationResult,
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub const DEFAULT_ACCEL_DIAGNOSTIC_POINTS: usize = 4_000;
pub const MAX_ACCEL_DIAGNOSTIC_POINTS: usize = 50_000;
pub const MAX_DIAGNOSTIC_STATE_VALUES: usize = 12_000_000;

#[derive(Debug, Clone, Copy)]
pub struct DiagnosticsOptions {
    pub return_accel_diagnostics: bool,
    pub max_points: usize,
}

impl Default for DiagnosticsOptions {
    fn default() -> Self {
        Self {
            return_accel_diagnostics: false,
            max_points: DEFAULT_ACCEL_DIAGNOSTIC_POINTS,
        }
    }
}

impl DiagnosticsOptions {
    pub fn validate(self) -> LeibnizResult<Self> {
        if self.max_points == 0 {
            return Err(LeibnizError::validation(
                "diagnostics max_points must be greater than zero",
            ));
        }
        if self.max_points > MAX_ACCEL_DIAGNOSTIC_POINTS {
            return Err(LeibnizError::validation(format!(
                "diagnostics max_points ({}) exceeds the supported limit of {}",
                self.max_points, MAX_ACCEL_DIAGNOSTIC_POINTS
            )));
        }
        Ok(self)
    }
}

pub fn validate_history_budget(
    diagnostics: DiagnosticsOptions,
    max_steps: usize,
    model_dim: usize,
) -> LeibnizResult<()> {
    if diagnostics.return_accel_diagnostics
        && max_steps.saturating_mul(model_dim) > MAX_DIAGNOSTIC_STATE_VALUES
    {
        return Err(LeibnizError::validation(format!(
            "diagnostic history budget exceeded: max_steps ({max_steps}) * model_dim ({model_dim}) exceeds {}",
            MAX_DIAGNOSTIC_STATE_VALUES
        )));
    }
    Ok(())
}

pub(crate) fn collect_requested_accel_diagnostics(
    diagnostics: DiagnosticsOptions,
    result: &IntegrationResult,
    model: &dyn crate::dynamics::dynamics::PropagationDynamics,
) -> Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics> {
    if !diagnostics.return_accel_diagnostics {
        return None;
    }
    let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
    let sample_states = result
        .internal_states_flat
        .as_ref()
        .unwrap_or(&result.states_flat);
    Some(
        crate::dynamics::dynamics::perturbations::collect_accel_diagnostics(
            model,
            sample_times,
            sample_states,
            result.dim,
            diagnostics.max_points.max(1),
        ),
    )
}

#[cfg(test)]
mod tests {
    use super::{
        DiagnosticsOptions, MAX_ACCEL_DIAGNOSTIC_POINTS, MAX_DIAGNOSTIC_STATE_VALUES,
        validate_history_budget,
    };

    #[test]
    fn diagnostics_reject_zero_max_points() {
        let err = DiagnosticsOptions {
            return_accel_diagnostics: true,
            max_points: 0,
        }
        .validate()
        .expect_err("zero diagnostics max_points should fail");
        assert!(err.to_string().contains("greater than zero"));
    }

    #[test]
    fn diagnostics_reject_points_above_supported_limit() {
        let err = DiagnosticsOptions {
            return_accel_diagnostics: true,
            max_points: MAX_ACCEL_DIAGNOSTIC_POINTS + 1,
        }
        .validate()
        .expect_err("oversized diagnostics max_points should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn history_budget_rejects_excessive_state_volume() {
        let max_steps = MAX_DIAGNOSTIC_STATE_VALUES / 6 + 1;
        let err = validate_history_budget(
            DiagnosticsOptions {
                return_accel_diagnostics: true,
                max_points: 100,
            },
            max_steps,
            6,
        )
        .expect_err("excessive diagnostic history budget should fail");
        assert!(
            err.to_string()
                .contains("diagnostic history budget exceeded")
        );
    }
}
