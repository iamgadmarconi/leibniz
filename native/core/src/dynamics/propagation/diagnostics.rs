use crate::{
    dynamics::integrators::IntegrationResult,
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub const DEFAULT_ACCEL_DIAGNOSTIC_POINTS: usize = 4_000;
pub const MAX_DIAGNOSTIC_POINTS: usize = 50_000;
pub const MAX_DIAGNOSTIC_STATE_VALUES: usize = 12_000_000;

#[derive(Debug, Clone, Copy)]
pub struct DiagnosticsOptions {
    pub return_accel_diagnostics: bool,
    pub return_torque_diagnostics: bool,
    pub max_points: usize,
}

impl Default for DiagnosticsOptions {
    fn default() -> Self {
        Self {
            return_accel_diagnostics: false,
            return_torque_diagnostics: false,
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
        if self.max_points > MAX_DIAGNOSTIC_POINTS {
            return Err(LeibnizError::validation(format!(
                "diagnostics max_points ({}) exceeds the supported limit of {}",
                self.max_points, MAX_DIAGNOSTIC_POINTS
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
    if (diagnostics.return_accel_diagnostics || diagnostics.return_torque_diagnostics)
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
) -> LeibnizResult<Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>> {
    if !diagnostics.return_accel_diagnostics {
        return Ok(None);
    }
    let (sample_times, sample_states) = diagnostic_history(result, model.dim(), "acceleration")?;
    crate::dynamics::dynamics::perturbations::collect_accel_diagnostics(
        model,
        sample_times,
        sample_states,
        result.dim,
        diagnostics.max_points,
    )
    .map(Some)
}

pub(crate) fn collect_requested_torque_diagnostics(
    diagnostics: DiagnosticsOptions,
    result: &IntegrationResult,
    model: &dyn crate::dynamics::dynamics::PropagationDynamics,
) -> LeibnizResult<Option<crate::dynamics::attitude::torques::TorqueDiagnostics>> {
    if !diagnostics.return_torque_diagnostics {
        return Ok(None);
    }
    let rigid_body = model
        .as_any()
        .downcast_ref::<crate::dynamics::attitude::RigidBodyDynamics>()
        .ok_or_else(|| {
            LeibnizError::validation(
                "rigid-body torque diagnostics require prepared rigid-body dynamics",
            )
        })?;
    let (sample_times, sample_states) = diagnostic_history(result, model.dim(), "torque")?;
    crate::dynamics::attitude::torques::collect_torque_diagnostics(
        rigid_body,
        sample_times,
        sample_states,
        result.dim,
        diagnostics.max_points,
    )
    .map(Some)
}

fn diagnostic_history<'a>(
    result: &'a IntegrationResult,
    model_dim: usize,
    channel: &str,
) -> LeibnizResult<(&'a [f64], &'a [f64])> {
    if result.dim != model_dim {
        return Err(LeibnizError::dimension_mismatch(
            format!("{channel} diagnostic model dimension"),
            model_dim,
            result.dim,
        ));
    }
    let (sample_times, sample_states) = match (
        result.internal_times.as_ref(),
        result.internal_states_flat.as_ref(),
    ) {
        (Some(times), Some(states)) => (times, states),
        (None, None) => (&result.times, &result.states_flat),
        _ => {
            return Err(LeibnizError::validation(format!(
                "{channel} diagnostics require internal times and states to be present together"
            )));
        }
    };
    Ok((sample_times, sample_states))
}

#[cfg(test)]
mod tests {
    use super::{
        DiagnosticsOptions, MAX_DIAGNOSTIC_POINTS, MAX_DIAGNOSTIC_STATE_VALUES,
        collect_requested_accel_diagnostics, validate_history_budget,
    };
    use crate::{
        dynamics::{
            dynamics::{
                AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
                perturbations::AccelTermSample,
            },
            integrators::IntegrationResult,
        },
        runtime::errors::{LeibnizError, LeibnizResult},
    };

    struct FailingDiagnosticsModel;

    impl DynamicsModel for FailingDiagnosticsModel {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }

        fn name(&self) -> &'static str {
            "failing_diagnostics"
        }

        fn dim(&self) -> usize {
            6
        }

        fn rhs(&self, _t: f64, _y: &[f64], _dy: &mut [f64]) -> LeibnizResult<()> {
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext::inertial_translational(crate::environment::frames::InertialAxes::J2000)
        }
    }

    impl AccelDiagnosticsProvider for FailingDiagnosticsModel {
        fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok(vec!["base.fail".into()])
        }

        fn accel_terms(&self, t: f64, _y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
            Err(LeibnizError::runtime(format!(
                "acceleration diagnostic term 'base.fail' failed at time {t}"
            )))
        }
    }

    #[test]
    fn diagnostics_reject_zero_max_points() {
        let err = DiagnosticsOptions {
            return_accel_diagnostics: true,
            return_torque_diagnostics: false,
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
            return_torque_diagnostics: false,
            max_points: MAX_DIAGNOSTIC_POINTS + 1,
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
                return_torque_diagnostics: false,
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

    #[test]
    fn requested_accel_diagnostic_provider_failure_is_response_error() {
        let result = IntegrationResult {
            dim: 6,
            times: vec![12.5],
            states_flat: vec![0.0; 6],
            derivatives_flat: vec![0.0; 6],
            internal_times: None,
            internal_states_flat: None,
            accepted_steps: 0,
            rejected_steps: 0,
            event: None,
        };
        let error = collect_requested_accel_diagnostics(
            DiagnosticsOptions {
                return_accel_diagnostics: true,
                return_torque_diagnostics: false,
                max_points: 1,
            },
            &result,
            &FailingDiagnosticsModel,
        )
        .expect_err("requested provider failure must abort response construction");
        let message = error.to_string();
        assert!(message.contains("sample index 0"), "{message}");
        assert!(message.contains("time 12.5"), "{message}");
        assert!(message.contains("base.fail"), "{message}");
    }
}
