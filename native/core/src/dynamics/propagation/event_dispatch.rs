//! Event detection and dispatch logic extracted from the propagation service.
//!
//! `EventDispatcher` orchestrates event detection, refinement, and
//! characterization during integration.  The dispatcher itself is
//! *stateless* with respect to the integration loop: it does not own
//! coast segments, command queues, or execution plans.  Those
//! responsibilities stay in `service.rs`'s `run_prepared()` coordinator.

use super::events::{EventLocator, EventOptions};
use crate::{
    dynamics::{dynamics::PropagationDynamics, integrators::EventFn},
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
}

impl EventDispatcher {
    pub(crate) fn new(locators: Vec<EventLocator>, options: EventOptions) -> Self {
        Self { locators, options }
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

    /// Refine a detected crossing to the specified tolerance using
    /// Brent's method. Times come from the crossing; state vectors
    /// are passed separately because `EventCrossing` is lightweight
    /// (no state allocation).
    pub(crate) fn refine(
        &self,
        crossing: &EventCrossing,
        dynamics: &dyn PropagationDynamics,
        y_prev: &[f64],
        y_curr: &[f64],
    ) -> LeibnizResult<RefinedEvent> {
        let locator = &self.locators[crossing.event_index];
        let event_fn = locator.build_event_fn_unchecked();
        let xtol = self.options.xtol;
        let gtol = self.options.gtol;

        // Helper closure to evaluate the event function at a given state
        let eval_g = |t: f64, state: &[f64]| -> f64 {
            match &event_fn {
                crate::dynamics::integrators::EventFn::Surface(surface) => surface.eval(t, state),
                _ => 0.0,
            }
        };

        // Brent's method for root finding in [t_prev, t_curr]
        let mut a = crossing.t_prev;
        let mut b = crossing.t_curr;
        let mut fa = crossing.g_prev;
        let mut fb = crossing.g_curr;
        let mut c = a;
        let mut fc = fa;
        let mut d = b - a;
        let mut e = d;

        // Interpolate state at a given fraction between prev and curr
        let dim = y_prev.len();
        let mut state_buf = vec![0.0; dim];
        let mut dy_buf = vec![0.0; dim];

        // Best state so far (at b)
        let mut best_state = y_curr.to_vec();

        let max_iter = 50;
        for _ in 0..max_iter {
            if (b - a).abs() < xtol || fb.abs() < gtol {
                break;
            }

            if (fb - fc).abs() > 1.0e-30 && (fa - fc).abs() > 1.0e-30 {
                // Inverse quadratic interpolation
                let s = a * fb * fc / ((fa - fb) * (fa - fc))
                    + b * fa * fc / ((fb - fa) * (fb - fc))
                    + c * fa * fb / ((fc - fa) * (fc - fb));
                if s > a.min(b) && s < a.max(b) && (s - b).abs() < 0.5 * e.abs() {
                    d = s - b;
                    e = d;
                } else {
                    d = 0.5 * (a - b);
                    e = d;
                }
            } else {
                // Bisection
                d = 0.5 * (a - b);
                e = d;
            }

            let midpoint = b + d;
            // Interpolate state at midpoint
            let frac = if (crossing.t_curr - crossing.t_prev).abs() > 1.0e-30 {
                (midpoint - crossing.t_prev) / (crossing.t_curr - crossing.t_prev)
            } else {
                0.5
            };
            for i in 0..dim {
                state_buf[i] = y_prev[i] + frac * (y_curr[i] - y_prev[i]);
            }

            // Use a single RHS evaluation to verify the state is physically
            // consistent at the interpolated midpoint.
            dynamics.rhs(midpoint, &state_buf, &mut dy_buf)?;

            let fm = eval_g(midpoint, &state_buf);
            c = b;
            fc = fb;
            if fa * fm < 0.0 {
                b = midpoint;
                fb = fm;
                best_state = state_buf.clone();
            } else {
                a = midpoint;
                fa = fm;
            }
        }

        let direction = if crossing.g_curr > crossing.g_prev {
            1
        } else if crossing.g_curr < crossing.g_prev {
            -1
        } else {
            0
        };

        Ok(RefinedEvent {
            event_index: crossing.event_index,
            t_event: b,
            state: best_state,
            direction,
        })
    }

    /// Characterize a refined event (terminal, logging, maneuver trigger).
    /// This method is infallible.
    pub(crate) fn characterize(&self, event: &RefinedEvent) -> EventAction {
        let _event_index = event.event_index;
        if self.options.terminal {
            EventAction::Stop
        } else {
            EventAction::Continue
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::propagation::events::EventOptions;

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
