//! Finite burn execution logic extracted from the monolithic propagation service.
//!
//! `FiniteBurnExecutor` encapsulates thrust guidance, fuel tracking, burn
//! duration management, and depletion detection for finite-burn maneuvers.

use super::{events::EventOptions, response::segment_output_grid};
use crate::{
    dynamics::{
        dynamics::PreparedDynamics,
        integrators::{EventFn, IntegratorConfig},
        maneuvers::{
            event_conditions::{PreparedEventCondition, PreparedFrameResolver},
            event_search::find_nth_event,
            guidance::{GuidanceLaw, SharedGuidanceLaw},
            segment::{SegmentResult, propagate_segment},
            types::FrameReference,
        },
    },
    runtime::errors::LeibnizResult,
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
}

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
    fn direction(&self, t: f64, state: &[f64]) -> [f64; 3] {
        let direction = self.guidance.direction(t, state);
        let frame_origin = self.frame_resolver.state_at(state, t);
        crate::dynamics::maneuvers::segment::resolve_dv(
            state,
            &direction,
            &self.frame,
            &frame_origin,
        )
    }

    fn throttle(&self, t: f64, state: &[f64]) -> f64 {
        self.guidance.throttle(t, state)
    }
}

// ── Finite burn execution result ────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct FiniteBurnExecution {
    pub(crate) command_index: usize,
    pub(crate) start_time: f64,
    pub(crate) end_time: f64,
    pub(crate) actual_duration_s: f64,
    pub(crate) fuel_consumed_kg: f64,
    pub(crate) achieved_delta_v: f64,
}

pub(crate) struct ExecutedFiniteBurn {
    pub(crate) segment: SegmentResult,
    pub(crate) metadata: FiniteBurnExecution,
}

// ── Executor ────────────────────────────────────────────────────────────────

/// Executes a single finite burn maneuver segment.
///
/// Architecture decision: extracted from PropagationService to isolate
/// thrust guidance, fuel tracking, and depletion detection into a
/// focused, independently-testable unit.
pub(crate) struct FiniteBurnExecutor;

impl FiniteBurnExecutor {
    /// Execute a finite burn from the given state and time.
    pub(crate) fn execute(
        finite: &PreparedFiniteRuntime,
        requested_t_eval: &[f64],
        integrator: IntegratorConfig,
        steps: usize,
        user_event: Option<&mut EventFn<'_>>,
        user_event_options: &EventOptions,
        start_time: f64,
        t_end: f64,
        start_state: &[f64],
    ) -> LeibnizResult<ExecutedFiniteBurn> {
        let finite_end = match &finite.duration {
            PreparedFiniteBurnDuration::FixedSeconds(seconds) => (start_time + seconds).min(t_end),
            PreparedFiniteBurnDuration::UntilEvent(condition) => find_nth_event(
                finite.dynamics.model.as_ref(),
                start_state,
                start_time,
                t_end,
                condition,
                1,
                integrator,
                steps,
            )?
            .map(|(time, _)| time)
            .unwrap_or(t_end),
            PreparedFiniteBurnDuration::UntilDepletion => Self::find_depletion_time(
                finite,
                start_state,
                start_time,
                t_end,
                integrator,
                steps,
            )?
            .unwrap_or(t_end),
        };

        let segment_t_eval = segment_output_grid(requested_t_eval, start_time, finite_end, steps);
        let leg = propagate_segment(
            finite.dynamics.model.as_ref(),
            start_state,
            &segment_t_eval,
            integrator,
            user_event,
            user_event_options,
        )?;
        let actual_end = if leg.event_hit && user_event_options.terminal {
            leg.event_time.unwrap_or(finite_end)
        } else {
            finite_end
        };
        let end_state = leg.final_state.clone();
        let fuel_consumed_kg = if start_state.len() >= 7 && end_state.len() >= 7 {
            (start_state[6] - end_state[6]).max(0.0)
        } else {
            0.0
        };
        let achieved_delta_v = if start_state.len() >= 6 && end_state.len() >= 6 {
            crate::math::numerics::math::norm3([
                end_state[3] - start_state[3],
                end_state[4] - start_state[4],
                end_state[5] - start_state[5],
            ])
        } else {
            0.0
        };

        Ok(ExecutedFiniteBurn {
            segment: leg,
            metadata: FiniteBurnExecution {
                command_index: finite.command_index,
                start_time,
                end_time: actual_end,
                actual_duration_s: (actual_end - start_time).max(0.0),
                fuel_consumed_kg,
                achieved_delta_v,
            },
        })
    }

    /// Find the time at which fuel is depleted during this burn.
    pub(crate) fn find_depletion_time(
        finite: &PreparedFiniteRuntime,
        start_state: &[f64],
        start_time: f64,
        t_end: f64,
        integrator: IntegratorConfig,
        steps: usize,
    ) -> LeibnizResult<Option<f64>> {
        if start_state.len() < 7 {
            return Ok(None);
        }

        let mut depletion = |_: f64, state: &[f64]| {
            Ok(state.get(6).copied().unwrap_or(finite.dry_mass_kg) - finite.dry_mass_kg)
        };
        let mut depletion_event = EventFn::Custom(&mut depletion);
        let depletion_options = EventOptions {
            direction: -1,
            terminal: true,
            xtol: 1.0e-12,
            gtol: 1.0e-12,
        };
        let depletion_t_eval =
            crate::dynamics::maneuvers::segment::linspace(start_time, t_end, steps);
        let leg = propagate_segment(
            finite.dynamics.model.as_ref(),
            start_state,
            &depletion_t_eval,
            integrator,
            Some(&mut depletion_event),
            &depletion_options,
        )?;
        Ok(leg.event_time)
    }
}
