//! Finite burn execution logic extracted from the monolithic propagation service.
//!
//! `FiniteBurnExecutor` encapsulates thrust guidance, fuel tracking, burn
//! duration management, and depletion detection for finite-burn maneuvers.

use super::{events::EventOptions, options::OutputSampling};
use crate::{
    dynamics::{
        dynamics::PreparedDynamics,
        integrators::{self, EventFn, IntegrationResult, IntegratorConfig},
        maneuvers::{
            event_conditions::{PreparedEventCondition, PreparedFrameResolver, build_event_fn},
            guidance::{GuidanceCommand, GuidanceLaw, SharedGuidanceLaw},
            segment::{SegmentResult, propagate_segment},
            types::{FrameReference, MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT},
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ── Types that belong to the finite burn subsystem ──────────────────────────

#[derive(Clone)]
pub(crate) enum PreparedFiniteBurnDuration {
    FixedSeconds(f64),
    UntilEvent(PreparedEventCondition),
    UntilDepletion,
}

pub(crate) struct PreparedFiniteRuntime {
    pub(crate) command_index: usize,
    pub(crate) trigger: super::service::PreparedBurnTrigger,
    pub(crate) duration: PreparedFiniteBurnDuration,
    pub(crate) dynamics: PreparedDynamics<'static>,
    pub(crate) dry_mass_kg: f64,
    pub(crate) effective_exhaust_velocity_mps: f64,
}

impl PreparedFiniteRuntime {
    pub(crate) fn propulsion_accounting(
        effective_exhaust_velocity_mps: f64,
        initial_state: &[f64],
        final_state: &[f64],
    ) -> LeibnizResult<(f64, f64)> {
        if initial_state.len() != 7 {
            return Err(LeibnizError::dimension_mismatch(
                "finite burn initial mass state",
                7,
                initial_state.len(),
            ));
        }
        if final_state.len() != 7 {
            return Err(LeibnizError::dimension_mismatch(
                "finite burn final mass state",
                7,
                final_state.len(),
            ));
        }
        if !effective_exhaust_velocity_mps.is_finite() || effective_exhaust_velocity_mps < 0.0 {
            return Err(LeibnizError::runtime(
                "finite burn effective exhaust velocity must be finite and non-negative",
            ));
        }

        let initial_mass_kg = initial_state[6];
        let final_mass_kg = final_state[6];
        if !initial_mass_kg.is_finite()
            || initial_mass_kg <= 0.0
            || !final_mass_kg.is_finite()
            || final_mass_kg <= 0.0
        {
            return Err(LeibnizError::integration(
                "finite burn mass history must remain finite and positive",
            ));
        }
        if final_mass_kg > initial_mass_kg {
            return Err(LeibnizError::integration(
                "finite burn propulsion increased spacecraft mass",
            ));
        }

        let fuel_consumed_kg = initial_mass_kg - final_mass_kg;
        let executed_delta_v_mps =
            effective_exhaust_velocity_mps * (initial_mass_kg / final_mass_kg).ln();
        if !fuel_consumed_kg.is_finite() || fuel_consumed_kg < 0.0 {
            return Err(LeibnizError::integration(format!(
                "finite burn fuel consumption must be finite and non-negative, got {fuel_consumed_kg}"
            )));
        }
        if !executed_delta_v_mps.is_finite() || executed_delta_v_mps < 0.0 {
            return Err(LeibnizError::integration(format!(
                "finite burn propulsion delta-v must be finite and non-negative, got {executed_delta_v_mps}"
            )));
        }

        Ok((fuel_consumed_kg, executed_delta_v_mps))
    }
}

#[derive(Clone)]
pub(crate) struct PreparedFiniteGuidance {
    pub(crate) frame: FrameReference,
    pub(crate) frame_resolver: PreparedFrameResolver,
    pub(crate) guidance: SharedGuidanceLaw,
}

impl PreparedFiniteGuidance {
    pub(crate) fn new(
        frame: FrameReference,
        frame_resolver: PreparedFrameResolver,
        guidance: SharedGuidanceLaw,
    ) -> Self {
        Self {
            frame,
            frame_resolver,
            guidance,
        }
    }
}

impl std::fmt::Debug for PreparedFiniteGuidance {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedFiniteGuidance")
            .field("frame", &self.frame)
            .field("guidance", &self.guidance)
            .finish_non_exhaustive()
    }
}

impl GuidanceLaw for PreparedFiniteGuidance {
    fn validate(&self) -> LeibnizResult<()> {
        self.guidance.validate()
    }

    fn evaluate(&self, t: f64, state: &[f64]) -> LeibnizResult<GuidanceCommand> {
        if state.len() < 6 {
            return Err(crate::runtime::errors::LeibnizError::dimension_mismatch(
                "prepared finite guidance state",
                6,
                state.len(),
            ));
        }
        let command = self.guidance.evaluate(t, state)?;
        let frame_origin = self.frame_resolver.state_at(state, t)?;
        let direction = crate::dynamics::maneuvers::segment::resolve_dv(
            state,
            &command.direction(),
            &self.frame,
            &frame_origin,
        )?;
        GuidanceCommand::new(direction, command.throttle())
    }
}

// ── Finite burn execution result ────────────────────────────────────────────

#[derive(Debug, Clone)]
pub(crate) struct FiniteBurnSegment {
    pub(crate) result: IntegrationResult,
    pub(crate) fuel_consumed_kg: f64,
    pub(crate) executed_delta_v_mps: f64,
    pub(crate) completed: bool,
    pub(crate) start_epoch: f64,
    pub(crate) end_epoch: f64,
}

impl PartialEq for FiniteBurnSegment {
    fn eq(&self, other: &Self) -> bool {
        self.result.dim == other.result.dim
            && self.result.times == other.result.times
            && self.result.states_flat == other.result.states_flat
            && self.result.derivatives_flat == other.result.derivatives_flat
            && self.result.accepted_steps == other.result.accepted_steps
            && self.result.rejected_steps == other.result.rejected_steps
            && self.result.event == other.result.event
            && self.fuel_consumed_kg == other.fuel_consumed_kg
            && self.executed_delta_v_mps == other.executed_delta_v_mps
            && self.completed == other.completed
            && self.start_epoch == other.start_epoch
            && self.end_epoch == other.end_epoch
    }
}

// ── Executor ────────────────────────────────────────────────────────────────

/// Executes a single finite burn maneuver segment.
///
/// Architecture decision: extracted from PropagationService to isolate
/// thrust guidance, fuel tracking, and depletion detection into a focused,
/// independently-testable unit.
///
/// The dynamics model is passed per-call (not stored on the executor). One
/// execution produces the immutable burn-wide solution used for scheduler
/// playback; guidance remains owned by the prepared command and its thrust
/// dynamics.
pub(crate) struct FiniteBurnExecutor<'a> {
    command: &'a PreparedFiniteRuntime,
    integrator: &'a IntegratorConfig,
    output_sampling: OutputSampling,
}

impl<'a> FiniteBurnExecutor<'a> {
    pub(crate) fn new(
        command: &'a PreparedFiniteRuntime,
        integrator: &'a IntegratorConfig,
        output_sampling: OutputSampling,
    ) -> Self {
        Self {
            command,
            integrator,
            output_sampling,
        }
    }

    /// Execute a finite burn segment without advancing beyond `deadline`.
    ///
    /// Per target spec: dynamics is passed per-call (not stored on the
    /// executor) because the dynamics model may be recomposed between burn
    /// segments when thrust perturbations change the force model.
    /// No event parameters -- the executor is not responsible for user
    /// event detection.
    pub(crate) fn execute(
        &self,
        state: &[f64],
        burn_start: f64,
        execution_end: f64,
        dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    ) -> LeibnizResult<FiniteBurnSegment> {
        Self::validate_execution_interval(burn_start, execution_end)?;
        Self::validate_mass_state(state)?;
        let command = self.command;
        let (leg, completed) = match &command.duration {
            PreparedFiniteBurnDuration::FixedSeconds(seconds) => {
                if !seconds.is_finite() || *seconds <= 0.0 {
                    return Err(LeibnizError::validation(
                        "finite burn duration must be finite and positive",
                    ));
                }
                let natural_end = burn_start + seconds;
                if !natural_end.is_finite() {
                    return Err(LeibnizError::validation(
                        "finite burn natural end epoch must be finite",
                    ));
                }
                let finite_end = natural_end.min(execution_end);
                let t_eval = self.burn_wide_grid(burn_start, finite_end)?;
                (
                    self.integrate_grid(state, &t_eval, dynamics, None, &EventOptions::default())?,
                    natural_end <= execution_end,
                )
            }
            PreparedFiniteBurnDuration::UntilEvent(condition) => {
                let mut built = build_event_fn(condition);
                let options = EventOptions {
                    direction: built.direction.as_i32(),
                    terminal: true,
                    xtol: 1.0e-12,
                    gtol: 1.0e-12,
                };
                let mut event = EventFn::Custom(&mut *built.func);
                let t_eval = self.burn_wide_grid(burn_start, execution_end)?;
                let leg =
                    self.integrate_grid(state, &t_eval, dynamics, Some(&mut event), &options)?;
                let completed = leg.event.is_some();
                (leg, completed)
            }
            PreparedFiniteBurnDuration::UntilDepletion => {
                Self::validate_depletion_state(state, command.dry_mass_kg)?;
                let depletion_mass_kg = command.dry_mass_kg;
                let mut depletion = |_: f64, state: &[f64]| {
                    let mass_kg = state.get(6).copied().ok_or_else(|| {
                        LeibnizError::dimension_mismatch(
                            "finite burn depletion event state",
                            7,
                            state.len(),
                        )
                    })?;
                    if !mass_kg.is_finite() {
                        return Err(LeibnizError::integration(
                            "finite burn depletion event observed non-finite mass",
                        ));
                    }
                    Ok(mass_kg - depletion_mass_kg)
                };
                let mut event = EventFn::Custom(&mut depletion);
                let options = EventOptions {
                    direction: -1,
                    terminal: true,
                    xtol: 1.0e-12,
                    gtol: 1.0e-12,
                };
                let t_eval = self.burn_wide_grid(burn_start, execution_end)?;
                let leg =
                    self.integrate_grid(state, &t_eval, dynamics, Some(&mut event), &options)?;
                let completed = leg.event.is_some();
                (leg, completed)
            }
        };
        let finite_end = leg.times.last().copied().ok_or_else(|| {
            LeibnizError::integration("finite burn integration produced no time samples")
        })?;
        if !finite_end.is_finite() || finite_end < burn_start || finite_end > execution_end {
            return Err(LeibnizError::integration(format!(
                "finite burn end epoch {finite_end} lies outside request interval [{burn_start}, {execution_end}]"
            )));
        }

        let expected_values = leg
            .times
            .len()
            .checked_mul(dynamics.dim())
            .ok_or_else(|| LeibnizError::integration("finite burn history size overflow"))?;
        if leg.times.is_empty()
            || leg.states_flat.len() != expected_values
            || leg.derivatives_flat.len() != expected_values
        {
            return Err(LeibnizError::integration(format!(
                "finite burn history has inconsistent cardinality: {} times, {} states, {} derivatives, dimension {}",
                leg.times.len(),
                leg.states_flat.len(),
                leg.derivatives_flat.len(),
                dynamics.dim()
            )));
        }
        if let Some((index, time)) = leg
            .times
            .iter()
            .copied()
            .enumerate()
            .find(|(_, time)| !time.is_finite() || *time < burn_start || *time > execution_end)
        {
            return Err(LeibnizError::integration(format!(
                "finite burn sample {index} at epoch {time} lies outside request interval [{burn_start}, {execution_end}]"
            )));
        }
        if let Some((index, value)) = leg
            .states_flat
            .iter()
            .chain(&leg.derivatives_flat)
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::integration(format!(
                "finite burn state or derivative component {index} must be finite, got {value}"
            )));
        }
        let (fuel_consumed_kg, executed_delta_v_mps) =
            PreparedFiniteRuntime::propulsion_accounting(
                command.effective_exhaust_velocity_mps,
                state,
                &leg.final_state,
            )?;

        Ok(FiniteBurnSegment {
            result: IntegrationResult {
                dim: leg.final_state.len(),
                times: leg.times,
                states_flat: leg.states_flat,
                derivatives_flat: leg.derivatives_flat,
                internal_times: None,
                internal_states_flat: None,
                accepted_steps: leg.accepted_steps,
                rejected_steps: leg.rejected_steps,
                event: leg.event,
            },
            fuel_consumed_kg,
            executed_delta_v_mps,
            completed,
            start_epoch: burn_start,
            end_epoch: finite_end,
        })
    }

    fn validate_depletion_state(state: &[f64], depletion_mass_kg: f64) -> LeibnizResult<()> {
        Self::validate_mass_state(state)?;
        if !depletion_mass_kg.is_finite() || depletion_mass_kg < 0.0 {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "finite burn depletion mass threshold must be finite and non-negative",
            ));
        }
        Ok(())
    }

    fn validate_mass_state(state: &[f64]) -> LeibnizResult<()> {
        if state.len() != 7 {
            return Err(crate::runtime::errors::LeibnizError::dimension_mismatch(
                "finite burn mass state",
                7,
                state.len(),
            ));
        }
        if !state[6].is_finite() || state[6] <= 0.0 {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "finite burn initial mass must be finite and positive",
            ));
        }
        Ok(())
    }

    fn integrate_grid(
        &self,
        state: &[f64],
        t_eval: &[f64],
        dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
        event: Option<&mut EventFn<'_>>,
        event_options: &EventOptions,
    ) -> LeibnizResult<SegmentResult> {
        propagate_segment(
            dynamics,
            state,
            t_eval,
            *self.integrator,
            event,
            event_options,
            self.output_sampling,
        )
    }

    fn default_steps(&self) -> usize {
        self.integrator
            .max_steps
            .min(MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT)
            .max(2)
    }

    /// Build the immutable burn-wide sample lattice.
    ///
    /// Adaptive methods treat this grid as output sampling only; their step
    /// control remains `max_step` / tolerances. Fixed-step methods take one
    /// RK step per lattice interval, so the lattice must also honor
    /// `integrator.max_step` across the full burn rather than the legacy
    /// per-chunk 64-row dense floor.
    fn burn_wide_grid(&self, burn_start: f64, burn_end: f64) -> LeibnizResult<Vec<f64>> {
        let duration = burn_end - burn_start;
        let mut total_intervals = self.default_steps().saturating_sub(1).max(1);
        if self.integrator.method.is_fixed_step() {
            let max_step = self.integrator.max_step;
            if max_step.is_finite() && max_step > 0.0 {
                let needed = (duration / max_step).ceil();
                if !needed.is_finite() || needed > usize::MAX as f64 {
                    return Err(LeibnizError::validation(
                        "finite burn fixed-step lattice size is not finite and representable",
                    ));
                }
                let needed = (needed as usize).max(1);
                if needed > self.integrator.max_steps {
                    return Err(LeibnizError::validation(format!(
                        "finite burn duration {duration} s at max_step {max_step} s requires \
                         {needed} fixed steps, exceeding integrator max_steps {}",
                        self.integrator.max_steps
                    )));
                }
                total_intervals = total_intervals.max(needed);
            }
        }
        let sample_count = total_intervals.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("finite burn lattice sample count overflowed")
        })?;
        if sample_count > integrators::budget::MAX_INTEGRATION_OUTPUT_POINTS {
            return Err(LeibnizError::validation(format!(
                "finite burn lattice has {sample_count} points, exceeding ceiling {}",
                integrators::budget::MAX_INTEGRATION_OUTPUT_POINTS
            )));
        }
        let step = duration / total_intervals as f64;
        let mut grid = Vec::with_capacity(sample_count);
        grid.push(burn_start);
        for index in 1..total_intervals {
            grid.push(burn_start + index as f64 * step);
        }
        grid.push(burn_end);
        Ok(grid)
    }

    fn validate_execution_interval(t_start: f64, deadline: f64) -> LeibnizResult<()> {
        if !t_start.is_finite() || !deadline.is_finite() {
            return Err(LeibnizError::validation(format!(
                "finite burn execution interval must be finite, got [{t_start}, {deadline}]"
            )));
        }
        if deadline <= t_start {
            return Err(LeibnizError::validation(format!(
                "finite burn deadline {deadline} must be after start epoch {t_start}"
            )));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::{
        any::Any,
        sync::{
            Arc,
            atomic::{AtomicBool, AtomicUsize, Ordering},
        },
    };

    use super::*;
    use crate::dynamics::{
        dynamics::{
            AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, PreparedDynamics,
            context::StateLayout,
        },
        integrators::IntegratorMethod,
        maneuvers::{
            event_conditions::{
                PreparedEventCondition, PreparedEventConditionData, PreparedFrameResolver,
                PreparedOrbitalEventFrame,
            },
            guidance::FixedGuidance,
            types::{BurnFrame, FrameReference},
        },
    };

    struct ConstantBurnModel;

    struct ConstantMassModel;

    struct IncreasingMassModel;

    struct RejectSpanRestartModel {
        progressed: Arc<AtomicBool>,
        rhs_calls: Arc<AtomicUsize>,
        initial_epoch_calls: Arc<AtomicUsize>,
    }

    impl DynamicsModel for ConstantBurnModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "constant_burn"
        }

        fn dim(&self) -> usize {
            7
        }

        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = y[3];
            dy[3] = 0.5;
            dy[6] = -1.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext {
                state_layout: StateLayout::TranslationalMass7,
                ..DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                )
            }
        }
    }

    impl AccelDiagnosticsProvider for ConstantBurnModel {}

    impl DynamicsModel for ConstantMassModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "constant_mass"
        }

        fn dim(&self) -> usize {
            7
        }

        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = y[3];
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext {
                state_layout: StateLayout::TranslationalMass7,
                ..DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                )
            }
        }
    }

    impl AccelDiagnosticsProvider for ConstantMassModel {}

    impl DynamicsModel for IncreasingMassModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "increasing_mass"
        }

        fn dim(&self) -> usize {
            7
        }

        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = y[3];
            dy[6] = 1.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext {
                state_layout: StateLayout::TranslationalMass7,
                ..DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                )
            }
        }
    }

    impl AccelDiagnosticsProvider for IncreasingMassModel {}

    impl DynamicsModel for RejectSpanRestartModel {
        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn name(&self) -> &'static str {
            "reject_span_restart"
        }

        fn dim(&self) -> usize {
            7
        }

        fn rhs(&self, t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            self.rhs_calls.fetch_add(1, Ordering::Relaxed);
            if t.abs() <= 1.0e-14 {
                let prior_calls = self.initial_epoch_calls.fetch_add(1, Ordering::Relaxed);
                if prior_calls > 0 || self.progressed.load(Ordering::Relaxed) {
                    return Err(LeibnizError::integration(
                        "finite-burn span was integrated more than once",
                    ));
                }
            }
            if t > 1.0e-10 {
                self.progressed.store(true, Ordering::Relaxed);
            }
            dy.fill(0.0);
            dy[0] = 1.0;
            dy[6] = -1.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext {
                state_layout: StateLayout::TranslationalMass7,
                ..DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                )
            }
        }
    }

    impl AccelDiagnosticsProvider for RejectSpanRestartModel {}

    fn test_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 0,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: f64::INFINITY,
            min_step: 1.0e-15,
            max_steps: 100_000,
        }
    }

    fn runtime(duration: PreparedFiniteBurnDuration) -> PreparedFiniteRuntime {
        PreparedFiniteRuntime {
            command_index: 0,
            trigger: super::super::service::PreparedBurnTrigger::Epoch(0.0),
            duration,
            dynamics: PreparedDynamics {
                model: Box::new(ConstantBurnModel),
            },
            dry_mass_kg: 5.0,
            effective_exhaust_velocity_mps: 1_000.0,
        }
    }

    #[test]
    fn execute_fixed_duration_tracks_fuel_and_delta_v() {
        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(2.0));
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let executed = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                10.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("finite burn should execute");

        assert!(executed.completed);
        assert!((executed.end_epoch - 2.0).abs() < 1.0e-9);
        assert!((executed.fuel_consumed_kg - 2.0).abs() < 1.0e-6);
        assert!((executed.executed_delta_v_mps - 1_000.0 * (10.0_f64 / 8.0).ln()).abs() < 1.0e-6);
    }

    #[test]
    fn execute_until_depletion_resolves_against_dry_mass() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let segment = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                10.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("depletion burn should succeed");

        assert!(segment.completed);
        assert!((segment.end_epoch - 5.0).abs() < 1.0e-6);
        assert!((segment.executed_delta_v_mps - 1_000.0 * (10.0_f64 / 5.0).ln()).abs() < 1.0e-6);
    }

    #[test]
    fn finite_burn_event_history_honors_output_sampling() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = IntegratorConfig {
            max_step: 0.01,
            ..test_integrator()
        };
        let requested_executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);
        let runtime_executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RuntimeAcceptedSteps);
        let initial_state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0];

        let requested = requested_executor
            .execute(&initial_state, 0.0, 10.0, runtime.dynamics.model.as_ref())
            .expect("requested-grid depletion burn should execute");
        let accepted = runtime_executor
            .execute(&initial_state, 0.0, 10.0, runtime.dynamics.model.as_ref())
            .expect("accepted-step depletion burn should execute");

        assert!(requested.result.times.len() <= MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT);
        assert!(accepted.result.times.len() > requested.result.times.len());
        assert_eq!(
            accepted.result.accepted_steps,
            requested.result.accepted_steps
        );
        assert_eq!(
            accepted.result.rejected_steps,
            requested.result.rejected_steps
        );
    }

    #[test]
    fn execute_until_depletion_accepts_initial_dry_mass_surface() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let segment = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0],
                0.0,
                10.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("an already depleted burn should complete at its initial surface");

        assert!(segment.completed);
        assert_eq!(segment.end_epoch, 0.0);
        assert_eq!(segment.result.times, vec![0.0]);
    }

    #[test]
    fn fixed_step_burn_wide_lattice_honors_max_step_across_long_burns() {
        let runtime = PreparedFiniteRuntime {
            command_index: 0,
            trigger: super::super::service::PreparedBurnTrigger::Epoch(0.0),
            duration: PreparedFiniteBurnDuration::FixedSeconds(200.0),
            dynamics: PreparedDynamics {
                model: Box::new(ConstantMassModel),
            },
            dry_mass_kg: 5.0,
            effective_exhaust_velocity_mps: 1_000.0,
        };
        let integrator = IntegratorConfig {
            method: IntegratorMethod::Fixed,
            order: 4,
            rtol: 1.0e-9,
            atol: 1.0e-12,
            max_step: 1.0,
            min_step: 1.0e-12,
            max_steps: 1_000,
        };
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let segment = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                200.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("long fixed-step burn should build a max_step lattice");

        assert_eq!(segment.result.times.len(), 201);
        assert!((segment.result.times[1] - segment.result.times[0] - 1.0).abs() < 1.0e-12);
        assert!(
            segment.result.times.len() > MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT,
            "fixed-step burns must not inherit the adaptive output-floor cap as their RK lattice"
        );
    }

    #[test]
    fn fixed_step_burn_wide_lattice_rejects_max_steps_starvation() {
        let runtime = PreparedFiniteRuntime {
            command_index: 0,
            trigger: super::super::service::PreparedBurnTrigger::Epoch(0.0),
            duration: PreparedFiniteBurnDuration::FixedSeconds(200.0),
            dynamics: PreparedDynamics {
                model: Box::new(ConstantMassModel),
            },
            dry_mass_kg: 5.0,
            effective_exhaust_velocity_mps: 1_000.0,
        };
        let integrator = IntegratorConfig {
            method: IntegratorMethod::Fixed,
            order: 4,
            rtol: 1.0e-9,
            atol: 1.0e-12,
            max_step: 1.0,
            min_step: 1.0e-12,
            max_steps: 64,
        };
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let error = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                200.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect_err("max_step lattices that exceed max_steps must fail closed");

        assert!(error.to_string().contains("max_steps"));
    }

    #[test]
    fn until_event_burn_integrates_each_span_once() {
        let condition = PreparedEventCondition::new(PreparedEventConditionData::Radius {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], 398_600.4418),
            radius_km: 2.0,
            direction: crate::dynamics::events::CrossingDirection::Ascending,
        });
        let runtime = runtime(PreparedFiniteBurnDuration::UntilEvent(condition));
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);
        let progressed = Arc::new(AtomicBool::new(false));
        let rhs_calls = Arc::new(AtomicUsize::new(0));
        let initial_epoch_calls = Arc::new(AtomicUsize::new(0));
        let dynamics = RejectSpanRestartModel {
            progressed: Arc::clone(&progressed),
            rhs_calls: Arc::clone(&rhs_calls),
            initial_epoch_calls: Arc::clone(&initial_epoch_calls),
        };

        let segment = executor
            .execute(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0], 0.0, 4.0, &dynamics)
            .expect("the event-limited burn must not restart its integrated span");

        assert!(segment.completed);
        assert!((segment.end_epoch - 1.0).abs() < 1.0e-6);
        assert!(rhs_calls.load(Ordering::Relaxed) > 0);
        assert_eq!(initial_epoch_calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn until_depletion_burn_integrates_each_span_once() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);
        let progressed = Arc::new(AtomicBool::new(false));
        let rhs_calls = Arc::new(AtomicUsize::new(0));
        let initial_epoch_calls = Arc::new(AtomicUsize::new(0));
        let dynamics = RejectSpanRestartModel {
            progressed: Arc::clone(&progressed),
            rhs_calls: Arc::clone(&rhs_calls),
            initial_epoch_calls: Arc::clone(&initial_epoch_calls),
        };

        let segment = executor
            .execute(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0], 0.0, 10.0, &dynamics)
            .expect("the depletion-limited burn must not restart its integrated span");

        assert!(segment.completed);
        assert!((segment.end_epoch - 5.0).abs() < 1.0e-6);
        assert!(rhs_calls.load(Ordering::Relaxed) > 0);
        assert_eq!(initial_epoch_calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn finite_burn_never_advances_past_requested_propagation_end() {
        let deadline = 3.0;
        let integrator = test_integrator();
        let initial_state = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0];

        let fixed_runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(100.0));
        let fixed_executor =
            FiniteBurnExecutor::new(&fixed_runtime, &integrator, OutputSampling::RequestedGrid);
        let fixed = fixed_executor
            .execute(
                &initial_state,
                0.0,
                deadline,
                fixed_runtime.dynamics.model.as_ref(),
            )
            .expect("fixed burn should truncate at the request deadline");

        let condition = PreparedEventCondition::new(PreparedEventConditionData::Radius {
            frame: PreparedOrbitalEventFrame::fixed_for_test([0.0; 6], 398_600.4418),
            radius_km: 1.0e300,
            direction: crate::dynamics::events::CrossingDirection::Ascending,
        });
        let event_runtime = runtime(PreparedFiniteBurnDuration::UntilEvent(condition));
        let event_executor =
            FiniteBurnExecutor::new(&event_runtime, &integrator, OutputSampling::RequestedGrid);
        let absent_event = event_executor
            .execute(
                &initial_state,
                0.0,
                deadline,
                event_runtime.dynamics.model.as_ref(),
            )
            .expect("absent event should produce a deadline-bounded partial burn");

        let depletion_runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let depletion_executor = FiniteBurnExecutor::new(
            &depletion_runtime,
            &integrator,
            OutputSampling::RequestedGrid,
        );
        let late_depletion = depletion_executor
            .execute(
                &initial_state,
                0.0,
                deadline,
                depletion_runtime.dynamics.model.as_ref(),
            )
            .expect("depletion after the deadline should produce a partial burn");

        for segment in [&fixed, &absent_event, &late_depletion] {
            assert_eq!(segment.end_epoch, deadline);
            assert!(!segment.completed);
            assert!(segment.result.times.iter().all(|time| *time <= deadline));
            assert!(
                segment
                    .result
                    .states_flat
                    .iter()
                    .chain(&segment.result.derivatives_flat)
                    .all(|value| value.is_finite())
            );
            assert!(
                (segment.executed_delta_v_mps - 1_000.0 * (10.0_f64 / 7.0).ln()).abs() < 1.0e-6
            );
        }
    }

    #[test]
    fn until_depletion_without_crossing_is_not_a_successful_one_year_burn() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);
        let deadline = 12.0;

        let partial = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                deadline,
                &ConstantMassModel,
            )
            .expect("constant mass should remain a valid partial burn to the deadline");

        assert_eq!(partial.end_epoch, deadline);
        assert!(!partial.completed);
        assert_eq!(partial.fuel_consumed_kg, 0.0);
        assert_eq!(partial.executed_delta_v_mps, 0.0);
    }

    #[test]
    fn prepared_guidance_rejects_short_state_before_frame_resolution() {
        let guidance = PreparedFiniteGuidance::new(
            FrameReference::integration_origin(BurnFrame::Vnb),
            PreparedFrameResolver::Fixed([0.0; 6]),
            Arc::new(
                FixedGuidance::new([1.0, 0.0, 0.0], 1.0).expect("fixed guidance should build"),
            ),
        );

        let error = guidance
            .evaluate(0.0, &[0.0; 5])
            .expect_err("short state must fail before VNB indexing");

        assert!(matches!(
            error,
            crate::runtime::errors::LeibnizError::DimensionMismatch {
                expected: 6,
                actual: 5,
                ..
            }
        ));
    }

    #[test]
    fn execute_rejects_propulsion_that_increases_mass() {
        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(2.0));
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let error = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                10.0,
                &IncreasingMassModel,
            )
            .expect_err("positive mass derivative must not be clamped to zero fuel use");

        assert!(error.to_string().contains("increased spacecraft mass"));
    }

    #[test]
    fn depletion_search_rejects_malformed_short_state() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let error = executor
            .execute(&[0.0; 5], 0.0, 10.0, runtime.dynamics.model.as_ref())
            .expect_err("short depletion state must not fabricate a threshold event");

        assert!(matches!(
            error,
            crate::runtime::errors::LeibnizError::DimensionMismatch {
                expected: 7,
                actual: 5,
                ..
            }
        ));
    }

    #[test]
    fn every_finite_burn_rejects_a_missing_mass_state_before_integration() {
        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(2.0));
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let error = executor
            .execute(&[0.0; 6], 0.0, 10.0, runtime.dynamics.model.as_ref())
            .expect_err("finite-burn accounting must not infer propulsion delta-v without mass");

        assert!(matches!(
            error,
            crate::runtime::errors::LeibnizError::DimensionMismatch {
                expected: 7,
                actual: 6,
                ..
            }
        ));
    }

    #[test]
    fn new_constructor_uses_the_prepared_command_authority() {
        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(2.0));
        let integrator = test_integrator();

        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);

        let executed = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                10.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("finite burn should execute via new() constructor");

        assert!(executed.completed);
        assert!((executed.end_epoch - 2.0).abs() < 1.0e-9);
    }

    #[test]
    fn deadline_truncated_public_report_is_incomplete_with_partial_execution() {
        use super::super::{
            response::build_maneuver_report,
            service::{
                ManeuverOutcomeStatus, PreparedCommandOutcome, PreparedExecutionPlan,
                PreparedRuntimeCommand,
            },
        };

        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(100.0));
        let integrator = test_integrator();
        let executor =
            FiniteBurnExecutor::new(&runtime, &integrator, OutputSampling::RequestedGrid);
        let segment = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                3.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("fixed burn should truncate at the deadline");
        drop(executor);
        let plan = PreparedExecutionPlan::new(vec![PreparedRuntimeCommand::Finite(runtime)]);
        let report = build_maneuver_report(&plan, &[PreparedCommandOutcome::FiniteBurn(segment)]);
        let outcome = &report.outcomes[0];

        assert_eq!(outcome.status, ManeuverOutcomeStatus::Incomplete);
        assert_eq!(outcome.executed_epoch_et, Some(0.0));
        assert_eq!(outcome.completed_epoch_et, None);
        assert!((outcome.mass_delta_kg.unwrap_or_default() + 3.0).abs() < 1.0e-6);
        assert!((report.executed_delta_v_mps - 1_000.0 * (10.0_f64 / 7.0).ln()).abs() < 1.0e-6);
        assert_eq!(report.unresolved_command_count, 0);
        assert!(
            outcome
                .message
                .as_deref()
                .is_some_and(|msg| msg.contains("deadline"))
        );
        assert!(outcome.is_executed());
        assert!(!outcome.is_completed());
    }

    #[test]
    fn finite_burn_module_does_not_depend_on_response_runtime_helpers() {
        let source = include_str!("finite_burn.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("response::segment_output_grid"),
            "finite burn execution should not depend on response assembly helpers"
        );
    }

    #[test]
    fn finite_burn_event_context_removed() {
        let source = include_str!("finite_burn.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("struct FiniteBurnEventContext"),
            "FiniteBurnEventContext should be removed per spec"
        );
    }

    #[test]
    fn executor_has_no_duplicate_guidance_field() {
        let source = include_str!("finite_burn.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);
        let duplicate_guidance_field = ["guidance: &'a ", "PreparedFiniteGuidance"].concat();

        assert!(
            !production_source.contains(&duplicate_guidance_field),
            "FiniteBurnExecutor must use the guidance already compiled into prepared thrust dynamics"
        );
    }

    #[test]
    fn legacy_methods_removed() {
        let source = include_str!("finite_burn.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("fn from_runtime("),
            "from_runtime shim should be removed per spec"
        );
        assert!(
            !production_source.contains("fn execute_core("),
            "execute_core internal method should be removed per spec"
        );
        assert!(
            !production_source.contains("fn execute_without_events("),
            "execute_without_events should be renamed to execute per spec"
        );
        assert!(
            !production_source.contains("user_event: Option<&mut EventFn"),
            "execute should not accept event parameters per spec"
        );
    }
}
