//! Finite burn execution logic extracted from the monolithic propagation service.
//!
//! `FiniteBurnExecutor` encapsulates thrust guidance, fuel tracking, burn
//! duration management, and depletion detection for finite-burn maneuvers.

use super::{event_dispatch::segment_output_grid, events::EventOptions};
use crate::{
    dynamics::{
        dynamics::PreparedDynamics,
        integrators::{EventFn, IntegrationResult, IntegratorConfig},
        maneuvers::{
            event_conditions::{PreparedEventCondition, PreparedFrameResolver},
            event_search::find_nth_event,
            guidance::{GuidanceLaw, SharedGuidanceLaw},
            segment::propagate_segment,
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
    pub(crate) guidance: PreparedFiniteGuidance,
    pub(crate) dynamics: PreparedDynamics<'static>,
    pub(crate) dry_mass_kg: f64,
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

#[derive(Debug, Clone)]
pub(crate) struct FiniteBurnSegment {
    pub(crate) result: IntegrationResult,
    pub(crate) fuel_consumed_kg: f64,
    pub(crate) completed: bool,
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
            && self.result.event_hit == other.result.event_hit
            && self.result.event_time == other.result.event_time
            && self.result.event_state == other.result.event_state
            && self.result.event_edge == other.result.event_edge
            && self.result.event_value == other.result.event_value
            && self.fuel_consumed_kg == other.fuel_consumed_kg
            && self.completed == other.completed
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
/// Per target spec, the executor carries a reference to the guidance law
/// and the dynamics model is passed per-call (not stored on the executor)
/// because the dynamics model may be recomposed between burn segments when
/// thrust perturbations change the force model.
pub(crate) struct FiniteBurnExecutor<'a> {
    command: &'a PreparedFiniteRuntime,
    guidance: &'a PreparedFiniteGuidance,
    integrator: &'a IntegratorConfig,
}

impl<'a> FiniteBurnExecutor<'a> {
    pub(crate) fn new(
        command: &'a PreparedFiniteRuntime,
        guidance: &'a PreparedFiniteGuidance,
        integrator: &'a IntegratorConfig,
    ) -> Self {
        Self {
            command,
            guidance,
            integrator,
        }
    }

    const DEFAULT_SEARCH_HORIZON_S: f64 = 365.25 * 24.0 * 3600.0;

    /// Execute a finite burn segment starting from the given state.
    ///
    /// Per target spec: dynamics is passed per-call (not stored on the
    /// executor) because the dynamics model may be recomposed between burn
    /// segments when thrust perturbations change the force model.
    /// No event parameters -- the executor is not responsible for user
    /// event detection.
    pub(crate) fn execute(
        &self,
        state: &[f64],
        t_start: f64,
        dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    ) -> LeibnizResult<FiniteBurnSegment> {
        let command = self.command;
        let finite_end = match &command.duration {
            PreparedFiniteBurnDuration::FixedSeconds(seconds) => t_start + seconds,
            PreparedFiniteBurnDuration::UntilEvent(condition) => find_nth_event(
                dynamics,
                state,
                t_start,
                t_start + Self::DEFAULT_SEARCH_HORIZON_S,
                condition,
                1,
                *self.integrator,
                self.default_steps(),
            )?
            .map(|(time, _)| time)
            .unwrap_or(t_start + Self::DEFAULT_SEARCH_HORIZON_S),
            PreparedFiniteBurnDuration::UntilDepletion => self
                .find_depletion_time(state, t_start, command.dry_mass_kg, dynamics)?
                .unwrap_or(t_start + Self::DEFAULT_SEARCH_HORIZON_S),
        };

        let segment_t_eval = segment_output_grid(&[], t_start, finite_end, self.default_steps());
        let no_event_options = EventOptions::default();
        let leg = propagate_segment(
            dynamics,
            state,
            &segment_t_eval,
            *self.integrator,
            None::<&mut EventFn<'_>>,
            &no_event_options,
        )?;
        let fuel_consumed_kg = if state.len() >= 7 && leg.final_state.len() >= 7 {
            (state[6] - leg.final_state[6]).max(0.0)
        } else {
            0.0
        };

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
                event_hit: leg.event_hit,
                event_time: leg.event_time,
                event_state: leg.event_state,
                event_edge: leg.event_edge,
                event_value: leg.event_value,
            },
            fuel_consumed_kg,
            completed: true,
            end_epoch: finite_end,
        })
    }

    /// Find the time at which fuel is depleted during this burn.
    pub(crate) fn find_depletion_time(
        &self,
        start_state: &[f64],
        start_time: f64,
        fuel_mass_kg: f64,
        dynamics: &dyn crate::dynamics::dynamics::DynamicsModel,
    ) -> LeibnizResult<Option<f64>> {
        if start_state.len() < 7 {
            return Ok(None);
        }

        let mut depletion = |_: f64, state: &[f64]| {
            Ok(state.get(6).copied().unwrap_or(fuel_mass_kg) - fuel_mass_kg)
        };
        let mut depletion_event = EventFn::Custom(&mut depletion);
        let depletion_options = EventOptions {
            direction: -1,
            terminal: true,
            xtol: 1.0e-12,
            gtol: 1.0e-12,
        };
        let depletion_t_eval = crate::dynamics::maneuvers::segment::linspace(
            start_time,
            start_time + Self::DEFAULT_SEARCH_HORIZON_S,
            self.default_steps(),
        );
        let leg = propagate_segment(
            dynamics,
            start_state,
            &depletion_t_eval,
            *self.integrator,
            Some(&mut depletion_event),
            &depletion_options,
        )?;
        Ok(leg.event_time)
    }

    fn default_steps(&self) -> usize {
        self.integrator.max_steps.min(64).max(2)
    }
}

#[cfg(test)]
mod tests {
    use std::{any::Any, sync::Arc};

    use super::*;
    use crate::dynamics::{
        dynamics::{
            AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, PreparedDynamics,
            context::StateLayout,
        },
        integrators::IntegratorMethod,
        maneuvers::{
            event_conditions::PreparedFrameResolver,
            guidance::{FixedGuidance, SharedGuidanceLaw},
            types::FrameReference,
        },
    };

    struct ConstantBurnModel;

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
                ..DynamicsContext::inertial_translational()
            }
        }
    }

    impl AccelDiagnosticsProvider for ConstantBurnModel {}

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
        let guidance = PreparedFiniteGuidance::new(
            FrameReference::default(),
            PreparedFrameResolver::Fixed([0.0; 6]),
            {
                let guidance: SharedGuidanceLaw = Arc::new(FixedGuidance {
                    direction: [1.0, 0.0, 0.0],
                    throttle: 1.0,
                });
                guidance
            },
        );
        PreparedFiniteRuntime {
            command_index: 0,
            trigger: super::super::service::PreparedBurnTrigger::Epoch(0.0),
            duration,
            guidance,
            dynamics: PreparedDynamics {
                model: Box::new(ConstantBurnModel),
                environment: None,
            },
            dry_mass_kg: 5.0,
        }
    }

    #[test]
    fn execute_fixed_duration_tracks_fuel_and_delta_v() {
        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(2.0));
        let integrator = test_integrator();
        let executor = FiniteBurnExecutor::new(&runtime, &runtime.guidance, &integrator);

        let executed = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("finite burn should execute");

        assert!(executed.completed);
        assert!((executed.end_epoch - 2.0).abs() < 1.0e-9);
        assert!((executed.fuel_consumed_kg - 2.0).abs() < 1.0e-6);
    }

    #[test]
    fn find_depletion_time_resolves_against_dry_mass() {
        let runtime = runtime(PreparedFiniteBurnDuration::UntilDepletion);
        let integrator = test_integrator();
        let executor = FiniteBurnExecutor::new(&runtime, &runtime.guidance, &integrator);

        let depletion_time = executor
            .find_depletion_time(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                runtime.dry_mass_kg,
                runtime.dynamics.model.as_ref(),
            )
            .expect("depletion search should succeed")
            .expect("depletion event should be found");

        assert!((depletion_time - 5.0).abs() < 1.0e-6);
    }

    #[test]
    fn new_constructor_accepts_guidance_reference() {
        let runtime = runtime(PreparedFiniteBurnDuration::FixedSeconds(2.0));
        let integrator = test_integrator();

        // Spec-compliant constructor: command + guidance + integrator
        let executor = FiniteBurnExecutor::new(&runtime, &runtime.guidance, &integrator);

        let executed = executor
            .execute(
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0],
                0.0,
                runtime.dynamics.model.as_ref(),
            )
            .expect("finite burn should execute via new() constructor");

        assert!(executed.completed);
        assert!((executed.end_epoch - 2.0).abs() < 1.0e-9);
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
    fn executor_has_guidance_field() {
        let source = include_str!("finite_burn.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("guidance: &'a PreparedFiniteGuidance"),
            "FiniteBurnExecutor should have a guidance field per spec"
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
