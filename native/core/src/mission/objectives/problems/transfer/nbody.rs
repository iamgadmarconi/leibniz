//! N-body model factory and coast helpers.

use crate::{
    dynamics::{
        dynamics::{DynamicsModel, n_body::NBody},
        integrators::{self, IntegrationResult, IntegratorConfig},
        propagation::EventOptions,
        transfers::kepler::{ic2par_true_anomaly, propagate_kep, signed_time_to_periapsis},
    },
    math::numerics::math::{dot3, join_state},
    mission::objectives::types::{DynamicsMode, PreparedPlanningContext},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const TRANSLATIONAL_STATE_DIM: usize = 6;

/// Build the selected N-body model or reject the objective before solving.
///
/// An N-body planning request is a physics contract, not a best-effort hint.
/// Missing prepared ephemerides therefore cannot be converted into a
/// successful two-body result.
pub(crate) fn require_nbody_model(
    ctx: &PreparedPlanningContext,
    start_epoch: f64,
    end_epoch: f64,
    operation: &str,
) -> LeibnizResult<NBody> {
    validate_nbody_model_coverage(ctx, start_epoch, end_epoch, operation)?;
    ctx.build_nbody_model(start_epoch, end_epoch)?
        .ok_or_else(|| LeibnizError::runtime(format!("{operation} lost prepared n-body access")))
}

pub(crate) fn validate_nbody_model_coverage(
    ctx: &PreparedPlanningContext,
    start_epoch: f64,
    end_epoch: f64,
    operation: &str,
) -> LeibnizResult<()> {
    if !matches!(
        ctx.model_spec(),
        crate::dynamics::dynamics::ModelSpec::NBody { .. }
    ) {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a prepared n-body runtime with canonical n-body model identity"
        )));
    }
    let ephemeris = ctx.environment().nbody_ephemeris().ok_or_else(|| {
        LeibnizError::validation(format!(
            "{operation} requires a prepared n-body runtime with ephemeris access"
        ))
    })?;
    let requested_start = start_epoch - ctx.time_origin_epoch();
    let requested_end = end_epoch - ctx.time_origin_epoch();
    let available_start = ephemeris.sample_times_rel.first().copied().ok_or_else(|| {
        LeibnizError::runtime("prepared n-body runtime is missing its first ephemeris sample")
    })?;
    let available_end = ephemeris.sample_times_rel.last().copied().ok_or_else(|| {
        LeibnizError::runtime("prepared n-body runtime is missing its final ephemeris sample")
    })?;
    if requested_start < available_start || requested_end > available_end {
        return Err(LeibnizError::validation(format!(
            "{operation} requires n-body ephemeris coverage for the entire requested interval [{requested_start}, {requested_end}], but prepared coverage is [{available_start}, {available_end}]"
        )));
    }
    Ok(())
}

fn translational_state(state: &[f64], operation: &str) -> LeibnizResult<([f64; 3], [f64; 3])> {
    let state = state.get(..TRANSLATIONAL_STATE_DIM).ok_or_else(|| {
        LeibnizError::runtime(format!(
            "{operation} returned a state shorter than {TRANSLATIONAL_STATE_DIM} elements"
        ))
    })?;
    if state.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(format!(
            "{operation} returned a non-finite translational state"
        )));
    }
    Ok((
        [state[0], state[1], state[2]],
        [state[3], state[4], state[5]],
    ))
}

/// Extract the final six-state from a numerical propagation without trusting
/// integration metadata to be self-consistent.
pub(super) fn final_translational_state(
    result: &IntegrationResult,
    operation: &str,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    if result.dim < TRANSLATIONAL_STATE_DIM {
        return Err(LeibnizError::dimension_mismatch(
            format!("{operation} state dimension"),
            TRANSLATIONAL_STATE_DIM,
            result.dim,
        ));
    }
    let final_row = result.times.len().checked_sub(1).ok_or_else(|| {
        LeibnizError::runtime(format!("{operation} returned no integration steps"))
    })?;
    let start = final_row.checked_mul(result.dim).ok_or_else(|| {
        LeibnizError::runtime(format!("{operation} state-buffer offset overflowed"))
    })?;
    let end = start
        .checked_add(TRANSLATIONAL_STATE_DIM)
        .ok_or_else(|| LeibnizError::runtime(format!("{operation} state range overflowed")))?;
    let state = result.states_flat.get(start..end).ok_or_else(|| {
        LeibnizError::runtime(format!(
            "{operation} state buffer is shorter than the reported step count"
        ))
    })?;
    translational_state(state, operation)
}

fn event_translational_state(
    result: &IntegrationResult,
    event_name: &str,
    max_dt: f64,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    let Some(event) = result.event() else {
        return Err(LeibnizError::validation(format!(
            "no {event_name} found within {max_dt:.0} s search window"
        )));
    };
    let event_time = event.epoch();
    if !event_time.is_finite() || event_time < 0.0 || event_time > max_dt {
        return Err(LeibnizError::runtime(format!(
            "n-body {event_name} propagation returned invalid event time {event_time}"
        )));
    }
    let (position, velocity) =
        translational_state(event.state(), &format!("n-body {event_name} propagation"))?;
    Ok((position, velocity, event_time))
}

fn propagate_to_radial_turning_point_nbody(
    r: [f64; 3],
    v: [f64; 3],
    model: &dyn DynamicsModel,
    integrator: IntegratorConfig,
    max_dt: f64,
    direction: i32,
    event_name: &str,
    accept_initial_event: bool,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    if !max_dt.is_finite() || max_dt <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "n-body {event_name} search window must be finite and positive"
        )));
    }
    if model.dim() < TRANSLATIONAL_STATE_DIM {
        return Err(LeibnizError::dimension_mismatch(
            format!("n-body {event_name} model dimension"),
            TRANSLATIONAL_STATE_DIM,
            model.dim(),
        ));
    }

    let rdot_initial = dot3(r, v);
    if direction > 0 && rdot_initial > 0.0 {
        return Err(LeibnizError::validation(
            "outbound state (r·v > 0): n-body periapsis finder requires inbound trajectory",
        ));
    }
    if direction < 0 && rdot_initial < 0.0 {
        return Err(LeibnizError::validation(
            "inbound state (r·v < 0): n-body apoapsis finder requires outbound trajectory",
        ));
    }

    let y0 = join_state(r, v);
    let t_eval = [0.0, max_dt];
    let gtol = 1.0e-12;

    // An apoapsis search often begins exactly at periapsis. Do not let the
    // integrator report that initial, opposite-kind root as the requested
    // terminal event.
    let mut rdot = |t: f64, y: &[f64]| -> LeibnizResult<f64> {
        let value = y[0] * y[3] + y[1] * y[4] + y[2] * y[5];
        if !accept_initial_event && t == 0.0 && value.abs() <= gtol {
            Ok(if direction < 0 {
                2.0 * gtol
            } else {
                -2.0 * gtol
            })
        } else {
            Ok(value)
        }
    };
    let mut event_fn = integrators::EventFn::Custom(&mut rdot);

    let event_options = EventOptions {
        direction,
        terminal: true,
        xtol: 1.0e-10,
        gtol,
    };

    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        integrator,
        &mut rhs,
        &y0,
        &t_eval,
        false,
        Some(&mut event_fn),
        &event_options,
    )?;

    event_translational_state(&result, event_name, max_dt)
}

/// Propagate to periapsis under arbitrary dynamics via event detection.
///
/// Detects the next ascending zero-crossing of `r · v` (negative → positive,
/// i.e. inbound-to-outbound transition at periapsis). **Requires an inbound
/// state** (`r · v ≤ 0`); outbound states are rejected immediately.
pub(super) fn propagate_to_periapsis_nbody(
    r: [f64; 3],
    v: [f64; 3],
    model: &dyn DynamicsModel,
    integrator: IntegratorConfig,
    max_dt: f64,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    propagate_to_radial_turning_point_nbody(r, v, model, integrator, max_dt, 1, "periapsis", true)
}

/// Propagate to the next apoapsis under N-body dynamics.
pub(super) fn propagate_to_apoapsis_nbody(
    r: [f64; 3],
    v: [f64; 3],
    model: &dyn DynamicsModel,
    integrator: IntegratorConfig,
    max_dt: f64,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    propagate_to_radial_turning_point_nbody(r, v, model, integrator, max_dt, -1, "apoapsis", false)
}

// ---------------------------------------------------------------------------
// Helpers: dynamics-aware coast propagation
// ---------------------------------------------------------------------------

/// Propagate a coast arc using the appropriate dynamics for the context.
///
/// Two-body/CR3BP mode: analytical Kepler propagation (exact, fast).
/// N-body mode: numerical integration via the context's integrator config.
pub(super) fn propagate_coast(
    r: [f64; 3],
    v: [f64; 3],
    dt: f64,
    ctx: &PreparedPlanningContext,
    epoch: f64,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    match ctx.dynamics_mode() {
        DynamicsMode::NBody => {
            let model = require_nbody_model(ctx, epoch, epoch + dt, "n-body coast")?;

            let y0 = join_state(r, v);
            let t_eval = [0.0, dt];
            let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);

            let result = integrators::dispatch(
                ctx.integrator,
                &mut rhs,
                &y0,
                &t_eval,
                false,
                None,
                &EventOptions::default(),
            )?;

            final_translational_state(&result, "n-body coast propagation")
        }
        _ => propagate_kep(r, v, dt, ctx.mu()),
    }
}

// ---------------------------------------------------------------------------
// Helpers: dynamics-aware periapsis coast
// ---------------------------------------------------------------------------

/// Coast to periapsis using the explicitly selected dynamics.
pub(super) fn coast_to_periapsis(
    r: [f64; 3],
    v: [f64; 3],
    ctx: &PreparedPlanningContext,
) -> LeibnizResult<([f64; 3], [f64; 3], f64)> {
    let el = ic2par_true_anomaly(r, v, ctx.mu())?;
    let dt_kepler = signed_time_to_periapsis(el, ctx.mu())?;

    match ctx.dynamics_mode() {
        DynamicsMode::NBody => {
            let max_dt = dt_kepler.abs() * 1.5 + 3600.0;
            let model =
                require_nbody_model(ctx, ctx.epoch, ctx.epoch + max_dt, "n-body periapsis coast")?;
            propagate_to_periapsis_nbody(r, v, &model, ctx.integrator, max_dt)
        }
        _ => {
            let (rp, vp) = propagate_kep(r, v, dt_kepler, ctx.mu())?;
            Ok((rp, vp, dt_kepler))
        }
    }
}

#[cfg(test)]
mod tests {
    use std::any::Any;

    use super::*;
    use crate::{
        dynamics::{
            dynamics::DynamicsContext,
            events::EventEdge,
            integrators::{IntegratorMethod, RefinedEventHit},
        },
        environment::frames::InertialAxes,
    };

    fn test_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Rk4,
            order: 4,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: 10.0,
            min_step: 1.0e-6,
            max_steps: 1_000,
        }
    }

    #[test]
    fn objective_nbody_models_are_built_only_from_prepared_environment_authority() {
        let source = include_str!("nbody.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("build_nbody_from_ephemerides")
                && !production_source.contains("MAX_COMMON_SAMPLES"),
            "the orphan table-regridding factory must not coexist with PreparedPlanningContext authority"
        );
        assert!(
            production_source.contains("ctx.build_nbody_model(start_epoch, end_epoch)"),
            "prepared PreparedPlanningContext must remain the sole N-body model factory"
        );
    }

    fn integration_result() -> IntegrationResult {
        IntegrationResult {
            dim: TRANSLATIONAL_STATE_DIM,
            times: vec![0.0, 1.0],
            states_flat: vec![0.0; 2 * TRANSLATIONAL_STATE_DIM],
            derivatives_flat: vec![0.0; 2 * TRANSLATIONAL_STATE_DIM],
            internal_times: None,
            internal_states_flat: None,
            accepted_steps: 1,
            rejected_steps: 0,
            event: None,
        }
    }

    struct FailingDynamics;

    impl DynamicsModel for FailingDynamics {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "failing_nbody_test_model"
        }

        fn dim(&self) -> usize {
            TRANSLATIONAL_STATE_DIM
        }

        fn rhs(&self, _t: f64, _y: &[f64], _dy: &mut [f64]) -> LeibnizResult<()> {
            Err(LeibnizError::runtime("forced n-body RHS failure"))
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext::inertial_translational(InertialAxes::J2000)
        }
    }

    #[test]
    fn final_translational_state_rejects_malformed_result_buffer() {
        let mut result = integration_result();
        result.states_flat.truncate(TRANSLATIONAL_STATE_DIM);

        let error = final_translational_state(&result, "test coast")
            .expect_err("short integration buffer must be rejected");

        assert!(
            error
                .to_string()
                .contains("shorter than the reported step count")
        );
    }

    #[test]
    fn event_translational_state_rejects_missing_event_metadata() {
        let error = RefinedEventHit::new(
            TRANSLATIONAL_STATE_DIM,
            f64::NAN,
            vec![0.0; TRANSLATIONAL_STATE_DIM],
            EventEdge::AtSurface,
            0.0,
        )
        .expect_err("event without a finite time must be rejected");

        assert!(error.to_string().contains("epoch must be finite"));
    }

    #[test]
    fn event_translational_state_rejects_short_event_state() {
        let error = RefinedEventHit::new(
            TRANSLATIONAL_STATE_DIM,
            1.0,
            vec![0.0; TRANSLATIONAL_STATE_DIM - 1],
            EventEdge::AtSurface,
            0.0,
        )
        .expect_err("short event state must be rejected");

        assert!(error.to_string().contains("expected 6, got 5"));
    }

    #[test]
    fn periapsis_propagation_propagates_integrator_rhs_failure() {
        let error = propagate_to_periapsis_nbody(
            [7_000.0, 0.0, 0.0],
            [-1.0, 7.5, 0.0],
            &FailingDynamics,
            test_integrator(),
            100.0,
        )
        .expect_err("integrator failure must abort n-body periapsis search");

        assert!(error.to_string().contains("forced n-body RHS failure"));
    }

    #[test]
    fn periapsis_propagation_rejects_outbound_state_without_substitution() {
        let error = propagate_to_periapsis_nbody(
            [7_000.0, 0.0, 0.0],
            [1.0, 7.5, 0.0],
            &FailingDynamics,
            test_integrator(),
            100.0,
        )
        .expect_err("outbound n-body state must not switch to Kepler propagation");

        assert!(error.to_string().contains("requires inbound trajectory"));
    }
}
