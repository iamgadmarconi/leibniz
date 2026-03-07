use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::IntegrationResult;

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

pub fn collect_requested_accel_diagnostics(
    diagnostics: DiagnosticsOptions,
    result: &IntegrationResult,
    model: &dyn crate::dynamics::PropagationDynamics,
) -> Option<crate::dynamics::perturbations::AccelDiagnostics> {
    if !diagnostics.return_accel_diagnostics {
        return None;
    }
    let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
    let sample_states = result
        .internal_states_flat
        .as_ref()
        .unwrap_or(&result.states_flat);
    Some(crate::dynamics::perturbations::collect_accel_diagnostics(
        model,
        sample_times,
        sample_states,
        result.dim,
        diagnostics.max_points.max(1),
    ))
}
