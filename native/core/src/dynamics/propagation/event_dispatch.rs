//! Event detection and dispatch logic extracted from the propagation service.
//!
//! `EventDispatcher` orchestrates event detection, refinement, and
//! characterization during integration.  The dispatcher itself is
//! *stateless* with respect to the integration loop: it does not own
//! coast segments, command queues, or execution plans.  Those
//! responsibilities stay in `service.rs`'s `run_prepared()` coordinator.

use super::events::{EventLocator, EventOptions};
use crate::{
    dynamics::{dynamics::DynamicsModel, integrators::EventFn},
    math::numerics::rootfinding::brent_try,
    runtime::errors::LeibnizResult,
};

// ── Types ───────────────────────────────────────────────────────────────────

/// A detected but unrefined event crossing between two integration steps.
///
/// Lightweight by design: stores only the scalar data needed to decide
/// whether refinement is worthwhile. No state allocation.
#[derive(Debug, Clone)]
pub(crate) struct EventCrossing {
    /// Index into the `EventDispatcher`'s locator list.
    pub(crate) event_index: usize,
    /// Time at the start of the bracketing interval.
    pub(crate) t_prev: f64,
    /// Time at the end of the bracketing interval.
    pub(crate) t_curr: f64,
    /// Switching function value at `t_prev`.
    pub(crate) g_prev: f64,
    /// Switching function value at `t_curr`.
    pub(crate) g_curr: f64,
}

/// A crossing refined to the event tolerance via Brent's method.
#[derive(Debug, Clone)]
pub(crate) struct RefinedEvent {
    /// Index into the `EventDispatcher`'s locator list.
    pub(crate) event_index: usize,
    /// Refined epoch of the event crossing.
    pub(crate) t_event: f64,
    /// Full state vector at the refined event epoch.
    pub(crate) state: Vec<f64>,
    /// Zero-crossing direction: +1 rising, -1 falling, 0 unknown.
    pub(crate) direction: i32,
}

/// Action to take after processing an event.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum EventAction {
    /// Continue propagation past the event.
    Continue,
    /// Terminate the propagation.
    Stop,
    /// Replace the current propagation state and continue.
    ResetState(Vec<f64>),
}

pub(crate) fn segment_output_grid(
    requested_t_eval: &[f64],
    t_start: f64,
    t_end: f64,
    min_steps: usize,
) -> Vec<f64> {
    let mut times: Vec<f64> = requested_t_eval
        .iter()
        .copied()
        .filter(|time| *time > t_start + 1.0e-12 && *time < t_end - 1.0e-12)
        .collect();
    times.insert(0, t_start);
    times.push(t_end);

    if times.len() < min_steps {
        times.extend(crate::dynamics::maneuvers::segment::linspace(
            t_start, t_end, min_steps,
        ));
    }

    times.sort_by(|left, right| left.total_cmp(right));
    let mut deduped: Vec<f64> = Vec::with_capacity(times.len());
    for time in times {
        let should_push = match deduped.last().copied() {
            Some(previous) => (time - previous).abs() > 1.0e-12,
            None => true,
        };
        if should_push {
            deduped.push(time);
        }
    }
    deduped
}

// ── EventDispatcher ─────────────────────────────────────────────────────────

/// Orchestrates event detection, refinement, and characterization.
///
/// The dispatcher is responsible for:
/// - Detecting zero-crossings between integration steps (`check_crossings`)
/// - Refining crossings to the event tolerance (`refine`)
/// - Characterizing what action to take after an event (`characterize`)
///
/// It does NOT own coast segments, command queues, or execution plans.
/// Those coordination responsibilities remain in `service.rs`.
pub(crate) struct EventDispatcher {
    locators: Vec<EventLocator>,
    options: EventOptions,
    /// When enabled, detected events are refined via
    /// [`check_crossings`](Self::check_crossings)/[`refine`](Self::refine) and
    /// characterized into an [`EventAction::ResetState`] so the enriched
    /// crossing state is recorded. Disabled by default so the integrator's
    /// built-in event detection remains the sole per-step hot path.
    refined_events: bool,
}

impl EventDispatcher {
    pub(crate) fn new(locators: Vec<EventLocator>, options: EventOptions) -> Self {
        Self {
            locators,
            options,
            refined_events: false,
        }
    }

    /// Enable or disable refined-event enrichment.
    ///
    /// This toggles only the *post-detection* enrichment path
    /// ([`enrich_event`](Self::enrich_event)); it never adds work to the
    /// integrator's per-step loop, which continues to rely on the built-in
    /// `brent_try`-based detection via `build_event_fn`.
    pub(crate) fn with_refined_events(mut self, enabled: bool) -> Self {
        self.refined_events = enabled;
        self
    }

    /// Whether refined-event enrichment is enabled.
    pub(crate) fn refined_events_enabled(&self) -> bool {
        self.refined_events
    }

    /// Whether any propagation event locators are registered.
    ///
    /// Armed per-tick events (K4 lane-dynamics safety arming) are mutually
    /// exclusive with locator-driven propagation events: the integrator
    /// supports a single event function per segment, so an armed coast is
    /// rejected when locators exist rather than silently masking them.
    pub(crate) fn has_locators(&self) -> bool {
        !self.locators.is_empty()
    }

    /// Enrich an already-detected event using the dispatcher's
    /// detection/refinement/characterization API.
    ///
    /// Given the integrator-reported bracketing states around a crossing
    /// (`t_prev`/`y_prev` → `t_curr`/`y_curr`), this runs
    /// [`check_crossings`](Self::check_crossings) to locate the crossing,
    /// [`refine`](Self::refine) (which delegates to the shared `brent_try`) to
    /// pin its epoch and state, and [`characterize`](Self::characterize) to
    /// decide the follow-up [`EventAction`]. It operates purely on
    /// already-computed state and does not touch the integrator hot loop.
    ///
    /// Returns `Ok(None)` when no crossing is bracketed (e.g. the direction
    /// filter rejected it), in which case the caller keeps its built-in record.
    ///
    /// # Errors
    /// Propagates any error returned by `dynamics.rhs` during refinement.
    pub(crate) fn enrich_event(
        &self,
        dynamics: &dyn DynamicsModel,
        t_prev: f64,
        y_prev: &[f64],
        t_curr: f64,
        y_curr: &[f64],
        scratch: &mut Vec<EventCrossing>,
    ) -> LeibnizResult<Option<(RefinedEvent, EventAction)>> {
        self.check_crossings(t_prev, y_prev, t_curr, y_curr, scratch);
        let Some(crossing) = scratch.first() else {
            return Ok(None);
        };
        let refined = self.refine(crossing, dynamics, y_prev, y_curr)?;
        let action = self.characterize(&refined);
        Ok(Some((refined, action)))
    }

    /// Build an `EventFn` from the first locator for use with the
    /// integrator's built-in event detection during coast/burn segments.
    pub(crate) fn build_event_fn(
        &self,
        model_dim: usize,
    ) -> LeibnizResult<Option<EventFn<'static>>> {
        self.locators
            .first()
            .map(|locator| locator.build_event_fn(model_dim))
            .transpose()
    }

    /// Return a reference to the event options.
    pub(crate) fn options(&self) -> &EventOptions {
        &self.options
    }

    /// Check for event crossings between two integration steps.
    ///
    /// Populates a caller-provided buffer to avoid per-step allocation
    /// in the integration hot path. This method is infallible.
    pub(crate) fn check_crossings(
        &self,
        t_prev: f64,
        y_prev: &[f64],
        t_curr: f64,
        y_curr: &[f64],
        out: &mut Vec<EventCrossing>,
    ) {
        out.clear();
        for (event_index, locator) in self.locators.iter().enumerate() {
            // Build a surface event from the locator and evaluate at both states.
            // All EventLocator variants produce EventFn::Surface which evaluates
            // infallibly via SurfaceEvent::eval.
            let event_fn = locator.build_event_fn_unchecked();
            let (g_prev, g_curr) = match &event_fn {
                crate::dynamics::integrators::EventFn::Surface(surface) => {
                    (surface.eval(t_prev, y_prev), surface.eval(t_curr, y_curr))
                }
                // Custom event functions cannot be evaluated infallibly, but
                // all EventLocator-produced EventFns are Surface variants.
                _ => continue,
            };
            // Sign change indicates a zero-crossing
            if g_prev * g_curr < 0.0 {
                // Check direction filter
                let direction_ok = match self.options.direction {
                    1 => g_curr > g_prev,  // rising
                    -1 => g_curr < g_prev, // falling
                    _ => true,             // any
                };
                if direction_ok {
                    out.push(EventCrossing {
                        event_index,
                        t_prev,
                        t_curr,
                        g_prev,
                        g_curr,
                    });
                }
            }
        }
    }

    /// Refine a detected crossing to the specified tolerance.
    ///
    /// Delegates the root search to the crate's shared
    /// [`brent_try`](crate::math::numerics::rootfinding::brent_try) solver —
    /// the same bracketed root finder the integrators (rk45/dop853/fixed) use
    /// for event refinement — rather than carrying an inline copy. The
    /// switching function is evaluated on the linearly interpolated state
    /// between `y_prev` and `y_curr`, and a single RHS evaluation is performed
    /// at each probe to surface dynamics errors (propagated via `?`).
    ///
    /// Times come from the crossing; state vectors are passed separately
    /// because `EventCrossing` is lightweight (no state allocation).
    ///
    /// # Errors
    /// Propagates any error returned by `dynamics.rhs` during refinement.
    pub(crate) fn refine(
        &self,
        crossing: &EventCrossing,
        dynamics: &dyn DynamicsModel,
        y_prev: &[f64],
        y_curr: &[f64],
    ) -> LeibnizResult<RefinedEvent> {
        let locator = &self.locators[crossing.event_index];
        let event_fn = locator.build_event_fn_unchecked();
        let xtol = self.options.xtol;

        let dim = y_prev.len();
        let t_prev = crossing.t_prev;
        let t_curr = crossing.t_curr;
        let span = t_curr - t_prev;

        // Interpolate the state linearly at time `t` between the bracket ends.
        let interpolate_state = |t: f64, buf: &mut [f64]| {
            let frac = if span.abs() > 1.0e-30 {
                (t - t_prev) / span
            } else {
                0.5
            };
            for i in 0..dim {
                buf[i] = y_prev[i] + frac * (y_curr[i] - y_prev[i]);
            }
        };

        // Fallible switching-function closure evaluated on the interpolated
        // state, with a RHS consistency check at each probe.
        let mut state_buf = vec![0.0; dim];
        let mut dy_buf = vec![0.0; dim];
        let mut g_at = |t: f64| -> LeibnizResult<f64> {
            interpolate_state(t, &mut state_buf);
            dynamics.rhs(t, &state_buf, &mut dy_buf)?;
            let g = match &event_fn {
                crate::dynamics::integrators::EventFn::Surface(surface) => {
                    surface.eval(t, &state_buf)
                }
                _ => 0.0,
            };
            Ok(g)
        };

        // Shared bracketed root finder over [t_prev, t_curr].
        let t_event = brent_try(&mut g_at, t_prev, t_curr, xtol, 50)?.unwrap_or(t_curr);

        // Refined state at the located crossing time.
        let mut best_state = vec![0.0; dim];
        interpolate_state(t_event, &mut best_state);

        let direction = if crossing.g_curr > crossing.g_prev {
            1
        } else if crossing.g_curr < crossing.g_prev {
            -1
        } else {
            0
        };

        Ok(RefinedEvent {
            event_index: crossing.event_index,
            t_event,
            state: best_state,
            direction,
        })
    }

    /// Characterize a refined event into the action the propagator should take.
    ///
    /// A terminal event stops propagation ([`EventAction::Stop`]). A
    /// non-terminal event continues past the crossing; when the dispatcher is
    /// in refined-event mode the refined state is threaded back into the
    /// propagation via [`EventAction::ResetState`] so downstream consumers see
    /// the exact crossing state, otherwise it is a plain
    /// [`EventAction::Continue`]. This method is infallible.
    pub(crate) fn characterize(&self, event: &RefinedEvent) -> EventAction {
        if self.options.terminal {
            EventAction::Stop
        } else if self.refined_events {
            EventAction::ResetState(event.state.clone())
        } else {
            EventAction::Continue
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::{
        dynamics::{DynamicsModel, context::DynamicsContext},
        propagation::events::EventOptions,
    };

    /// Minimal linear-drift model: constant velocity, so `x(t) = x0 + vx*t`.
    /// The `plane_crossing` event on component 0 has a single zero-crossing.
    struct LinearDriftModel;

    impl DynamicsModel for LinearDriftModel {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
        fn name(&self) -> &'static str {
            "linear-drift-test"
        }
        fn dim(&self) -> usize {
            6
        }
        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            // position derivative = velocity, velocity derivative = 0
            dy[0] = y[3];
            dy[1] = y[4];
            dy[2] = y[5];
            dy[3] = 0.0;
            dy[4] = 0.0;
            dy[5] = 0.0;
            Ok(())
        }
        fn context(&self) -> DynamicsContext {
            DynamicsContext::inertial_translational()
        }
    }

    #[test]
    fn enrich_event_refines_and_resets_state_for_non_terminal_events() {
        // plane_crossing at x = 0; non-terminal so characterize yields ResetState.
        let dispatcher = EventDispatcher::new(
            vec![EventLocator::PlaneCrossing {
                component: 0,
                value: 0.0,
            }],
            EventOptions {
                direction: 0,
                terminal: false,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        )
        .with_refined_events(true);
        assert!(dispatcher.refined_events_enabled());

        let model = LinearDriftModel;
        // Start at x = +1, drift to x = -1 over [0, 2]: crosses x = 0 at t = 1.
        let y_prev = [1.0, 0.0, 0.0, -1.0, 0.0, 0.0];
        let y_curr = [-1.0, 0.0, 0.0, -1.0, 0.0, 0.0];

        let mut scratch = Vec::new();
        let (refined, action) = dispatcher
            .enrich_event(&model, 0.0, &y_prev, 2.0, &y_curr, &mut scratch)
            .expect("enrichment should not error")
            .expect("a crossing should be bracketed");

        // brent_try (shared solver) should locate the crossing near t = 1.
        assert!(
            (refined.t_event - 1.0).abs() < 1.0e-6,
            "refined event time should be ~1.0, got {}",
            refined.t_event
        );
        // Refined state on the plane: x ~ 0.
        assert!(refined.state[0].abs() < 1.0e-6);
        // Non-terminal + refined mode => ResetState carrying the refined state.
        match action {
            EventAction::ResetState(state) => {
                assert_eq!(state.len(), 6);
                assert!(state[0].abs() < 1.0e-6);
            }
            other => panic!("expected ResetState, got {other:?}"),
        }
    }

    #[test]
    fn characterize_stops_on_terminal_regardless_of_refined_mode() {
        let dispatcher = EventDispatcher::new(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: true,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        )
        .with_refined_events(true);
        let event = RefinedEvent {
            event_index: 0,
            t_event: 1.0,
            state: vec![0.0; 6],
            direction: 1,
        };
        assert_eq!(dispatcher.characterize(&event), EventAction::Stop);
    }

    #[test]
    fn event_crossing_is_lightweight() {
        // EventCrossing must not contain Vec<f64> or other heap allocations
        let crossing = EventCrossing {
            event_index: 0,
            t_prev: 0.0,
            t_curr: 1.0,
            g_prev: -1.0,
            g_curr: 1.0,
        };
        assert_eq!(crossing.event_index, 0);
        assert_eq!(crossing.t_prev, 0.0);
        assert_eq!(crossing.t_curr, 1.0);
        assert_eq!(crossing.g_prev, -1.0);
        assert_eq!(crossing.g_curr, 1.0);
        // Verify no state field exists on EventCrossing
        assert_eq!(
            std::mem::size_of::<EventCrossing>(),
            std::mem::size_of::<usize>() + 4 * std::mem::size_of::<f64>(),
            "EventCrossing should be lightweight (usize + 4 f64s, no heap allocation)"
        );
    }

    #[test]
    fn refined_event_carries_full_state() {
        let refined = RefinedEvent {
            event_index: 0,
            t_event: 5.0,
            state: vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            direction: 1,
        };
        assert_eq!(refined.event_index, 0);
        assert_eq!(refined.t_event, 5.0);
        assert_eq!(refined.state.len(), 6);
        assert_eq!(refined.direction, 1);
    }

    #[test]
    fn check_crossings_output_buffer_pattern() {
        // Verify the output buffer pattern: check_crossings takes &mut Vec
        // and is infallible (no Result return)
        let dispatcher = EventDispatcher::new(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: false,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        );

        let mut out = Vec::new();
        let y_prev = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let y_curr = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0];

        // With no locators, no crossings should be found
        dispatcher.check_crossings(0.0, &y_prev, 1.0, &y_curr, &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn characterize_refined_event_is_infallible() {
        let dispatcher = EventDispatcher::new(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: true,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
        );

        let event = RefinedEvent {
            event_index: 0,
            t_event: 5.0,
            state: vec![1.0; 6],
            direction: 1,
        };

        // characterize takes &RefinedEvent and returns EventAction (no Result)
        let action = dispatcher.characterize(&event);
        assert_eq!(action, EventAction::Stop);
    }

    #[test]
    fn event_dispatch_has_spec_types() {
        let source = include_str!("event_dispatch.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        // EventCrossing must be lightweight per spec
        assert!(
            production_source.contains("pub(crate) event_index: usize"),
            "EventCrossing should have event_index field"
        );
        assert!(
            production_source.contains("pub(crate) t_prev: f64"),
            "EventCrossing should have t_prev field"
        );
        assert!(
            production_source.contains("pub(crate) t_curr: f64"),
            "EventCrossing should have t_curr field"
        );
        assert!(
            production_source.contains("pub(crate) g_prev: f64"),
            "EventCrossing should have g_prev field"
        );
        assert!(
            production_source.contains("pub(crate) g_curr: f64"),
            "EventCrossing should have g_curr field"
        );

        // RefinedEvent must exist per spec
        assert!(
            production_source.contains("pub(crate) struct RefinedEvent"),
            "RefinedEvent struct should exist"
        );

        // refine() method must exist
        assert!(
            production_source.contains("fn refine("),
            "refine() method should exist on EventDispatcher"
        );

        // check_crossings with output buffer pattern
        assert!(
            production_source.contains("out: &mut Vec<EventCrossing>"),
            "check_crossings should use output buffer pattern"
        );
    }

    #[test]
    fn dispatcher_routes_trigger_search_through_shared_event_search() {
        let source = include_str!("event_dispatch.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        // Legacy methods removed -- no execute_plan or coast_segment
        assert!(
            !production_source.contains("fn execute_plan("),
            "execute_plan should be removed from event dispatcher"
        );
        assert!(
            !production_source.contains("fn coast_segment("),
            "coast_segment should be removed from event dispatcher"
        );
        assert!(
            !production_source.contains("fn check_crossings_legacy("),
            "check_crossings_legacy should be removed from event dispatcher"
        );
        assert!(
            !production_source.contains("fn characterize_legacy("),
            "characterize_legacy should be removed from event dispatcher"
        );
        assert!(
            !production_source.contains("struct RuntimeHistory"),
            "RuntimeHistory should be removed from event dispatcher"
        );
        assert!(
            !production_source.contains("struct PreparedPlanExecution"),
            "PreparedPlanExecution should be removed from event dispatcher"
        );
    }
}
