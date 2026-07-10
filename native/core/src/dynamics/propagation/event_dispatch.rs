//! Event detection and dispatch logic extracted from the propagation service.
//!
//! `EventDispatcher` orchestrates event detection, refinement, and
//! characterization during integration.  The dispatcher itself is
//! *stateless* with respect to the integration loop: it does not own
//! coast segments, command queues, or execution plans.  Those
//! responsibilities stay in `service.rs`'s `run_prepared()` coordinator.

use super::events::{EventOptions, PreparedEventOptions};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        events::SurfaceEvent,
        integrators::{EventFn, RefinedEventHit},
    },
    math::numerics::rootfinding::brent_try,
    runtime::errors::{LeibnizError, LeibnizResult},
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
    hit: RefinedEventHit,
}

impl RefinedEvent {
    pub(crate) fn epoch(&self) -> f64 {
        self.hit.epoch()
    }

    #[cfg(test)]
    pub(crate) fn state(&self) -> &[f64] {
        self.hit.state()
    }

    pub(crate) fn direction(&self) -> i32 {
        match self.hit.edge() {
            crate::dynamics::events::EventEdge::Rising => 1,
            crate::dynamics::events::EventEdge::Falling => -1,
            crate::dynamics::events::EventEdge::AtSurface => 0,
        }
    }
}

/// Action to take after processing an event.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum EventAction {
    /// Continue propagation past the event.
    Continue,
    /// Terminate the propagation.
    Stop,
}

/// Bounded dense-output floor for a sub-span of one validated propagation
/// request.
///
/// The requested grid remains authoritative: every requested epoch inside a
/// segment is always retained. This value object controls only the number of
/// additional evenly-spaced rows generated when a segment contains too few
/// requested epochs. Scaling that floor by the segment's share of the full
/// request prevents incremental tick coasts from each inheriting the full-run
/// grid length.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SegmentOutputSizing {
    full_span_s: f64,
    full_grid_rows: usize,
}

impl SegmentOutputSizing {
    pub(crate) fn from_requested_grid(requested_t_eval: &[f64]) -> Self {
        let full_span_s = requested_t_eval
            .first()
            .zip(requested_t_eval.last())
            .map_or(0.0, |(start, end)| end - start);
        Self {
            full_span_s,
            full_grid_rows: requested_t_eval.len().max(2),
        }
    }

    /// Minimum output-row count for a segment, bounded to `[2, full_grid]`.
    pub(crate) fn minimum_rows_for_span(self, start_time_s: f64, end_time_s: f64) -> usize {
        if self.full_span_s > 0.0 {
            ((((end_time_s - start_time_s) / self.full_span_s) * self.full_grid_rows as f64).ceil()
                as usize)
                .clamp(2, self.full_grid_rows)
        } else {
            self.full_grid_rows
        }
    }
}

pub(crate) fn segment_output_grid(
    requested_t_eval: &[f64],
    t_start: f64,
    t_end: f64,
    minimum_rows: usize,
) -> Vec<f64> {
    let mut times: Vec<f64> = requested_t_eval
        .iter()
        .copied()
        .filter(|time| *time > t_start + 1.0e-12 && *time < t_end - 1.0e-12)
        .collect();
    times.insert(0, t_start);
    times.push(t_end);

    if times.len() < minimum_rows {
        times.extend(crate::dynamics::maneuvers::segment::linspace(
            t_start,
            t_end,
            minimum_rows,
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
    surfaces: Vec<SurfaceEvent>,
    options: PreparedEventOptions,
    /// When enabled, detected events are refined via
    /// [`check_crossings`](Self::check_crossings)/[`refine`](Self::refine) and
    /// characterized so the enriched crossing metadata is recorded. Disabled
    /// by default so the integrator's
    /// built-in event detection remains the sole per-step hot path.
    refined_events: bool,
}

impl EventDispatcher {
    pub(crate) fn new(surfaces: Vec<SurfaceEvent>, options: PreparedEventOptions) -> Self {
        Self {
            surfaces,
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
        !self.surfaces.is_empty()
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
    /// # Errors
    /// Returns an error when the supplied interval does not contain a valid
    /// crossing or when dynamics/root refinement fails.
    pub(crate) fn enrich_event(
        &self,
        dynamics: &dyn DynamicsModel,
        t_prev: f64,
        y_prev: &[f64],
        t_curr: f64,
        y_curr: &[f64],
        scratch: &mut Vec<EventCrossing>,
    ) -> LeibnizResult<(RefinedEvent, EventAction)> {
        self.check_crossings(t_prev, y_prev, t_curr, y_curr, scratch)?;
        let Some(crossing) = scratch.first() else {
            return Err(LeibnizError::integration(format!(
                "event enrichment found no crossing in bracket [{t_prev}, {t_curr}] for {} locator(s)",
                self.surfaces.len()
            )));
        };
        let refined = self.refine(crossing, dynamics, y_prev, y_curr)?;
        let action = self.characterize(&refined);
        Ok((refined, action))
    }

    /// Build an `EventFn` from the first locator for use with the
    /// integrator's built-in event detection during coast/burn segments.
    pub(crate) fn build_event_fn(
        &self,
        model_dim: usize,
    ) -> LeibnizResult<Option<EventFn<'static>>> {
        self.surfaces
            .first()
            .map(|surface| {
                if surface.expected_dim() != model_dim {
                    return Err(LeibnizError::dimension_mismatch(
                        "prepared propagation event surface",
                        surface.expected_dim(),
                        model_dim,
                    ));
                }
                Ok(EventFn::Surface(surface.clone()))
            })
            .transpose()
    }

    /// Return a reference to the event options.
    pub(crate) fn options(&self) -> &EventOptions {
        self.options.raw()
    }

    /// Check for event crossings between two integration steps.
    ///
    /// Populates a caller-provided buffer to avoid per-step allocation.
    pub(crate) fn check_crossings(
        &self,
        t_prev: f64,
        y_prev: &[f64],
        t_curr: f64,
        y_curr: &[f64],
        out: &mut Vec<EventCrossing>,
    ) -> LeibnizResult<()> {
        out.clear();
        if !t_prev.is_finite() || !t_curr.is_finite() || t_curr <= t_prev {
            return Err(LeibnizError::integration(format!(
                "event crossing bracket must have finite increasing epochs, got [{t_prev}, {t_curr}]"
            )));
        }
        if y_prev.is_empty() {
            return Err(LeibnizError::integration(
                "event crossing bracket states must be non-empty",
            ));
        }
        if y_prev.len() != y_curr.len() {
            return Err(LeibnizError::dimension_mismatch(
                "event crossing bracket states",
                y_prev.len(),
                y_curr.len(),
            ));
        }
        if y_prev
            .iter()
            .chain(y_curr)
            .any(|component| !component.is_finite())
        {
            return Err(LeibnizError::integration(
                "event crossing bracket states must be finite",
            ));
        }
        for (event_index, surface) in self.surfaces.iter().enumerate() {
            let (g_prev, g_curr) = (surface.eval(t_prev, y_prev)?, surface.eval(t_curr, y_curr)?);
            if !g_prev.is_finite() || !g_curr.is_finite() {
                return Err(LeibnizError::integration(format!(
                    "event locator {event_index} produced non-finite bracket values in [{t_prev}, {t_curr}]"
                )));
            }
            // Sign change indicates a zero-crossing
            if g_prev * g_curr < 0.0 {
                let direction_ok = self.options.direction().crossed(g_prev, g_curr);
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
        Ok(())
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
        let surface = self.surfaces.get(crossing.event_index).ok_or_else(|| {
            LeibnizError::integration(format!(
                "event refinement references missing locator {}",
                crossing.event_index
            ))
        })?;
        if !crossing.t_prev.is_finite()
            || !crossing.t_curr.is_finite()
            || crossing.t_curr <= crossing.t_prev
            || !crossing.g_prev.is_finite()
            || !crossing.g_curr.is_finite()
        {
            return Err(LeibnizError::integration(format!(
                "event locator {} has invalid bracket [{}, {}] with values [{}, {}]",
                crossing.event_index,
                crossing.t_prev,
                crossing.t_curr,
                crossing.g_prev,
                crossing.g_curr
            )));
        }
        let dim = dynamics.dim();
        if dim == 0 {
            return Err(LeibnizError::integration(
                "event refinement dynamics dimension must be positive",
            ));
        }
        if y_prev.len() != dim {
            return Err(LeibnizError::dimension_mismatch(
                "event refinement lower state",
                dim,
                y_prev.len(),
            ));
        }
        if y_curr.len() != dim {
            return Err(LeibnizError::dimension_mismatch(
                "event refinement upper state",
                dim,
                y_curr.len(),
            ));
        }
        if y_prev
            .iter()
            .chain(y_curr)
            .any(|component| !component.is_finite())
        {
            return Err(LeibnizError::integration(format!(
                "event locator {} bracket states must be finite",
                crossing.event_index
            )));
        }
        if surface.expected_dim() != dim {
            return Err(LeibnizError::dimension_mismatch(
                "prepared event-refinement surface",
                surface.expected_dim(),
                dim,
            ));
        }
        let xtol = self.options.xtol();
        if !xtol.is_finite() || xtol <= 0.0 {
            return Err(LeibnizError::integration(format!(
                "event locator {} requires a positive finite refinement tolerance",
                crossing.event_index
            )));
        }

        let t_prev = crossing.t_prev;
        let t_curr = crossing.t_curr;
        let span = t_curr - t_prev;

        // Interpolate the state linearly at time `t` between the bracket ends.
        let interpolate_state = |t: f64, buf: &mut [f64]| {
            let frac = (t - t_prev) / span;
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
            if dy_buf.iter().any(|component| !component.is_finite()) {
                return Err(LeibnizError::integration(format!(
                    "event locator {} dynamics returned a non-finite derivative at {t}",
                    crossing.event_index
                )));
            }
            let g = surface.eval(t, &state_buf)?;
            if !g.is_finite() {
                return Err(LeibnizError::integration(format!(
                    "event locator {} produced non-finite value at {t}",
                    crossing.event_index
                )));
            }
            Ok(g)
        };

        // Shared bracketed root finder over [t_prev, t_curr].
        let t_event = brent_try(&mut g_at, t_prev, t_curr, xtol, 50)?.ok_or_else(|| {
            LeibnizError::integration(format!(
                "event locator {} refinement failed inside bracket [{t_prev}, {t_curr}]",
                crossing.event_index
            ))
        })?;

        // Refined state at the located crossing time.
        let mut best_state = vec![0.0; dim];
        interpolate_state(t_event, &mut best_state);
        let value = surface.eval(t_event, &best_state)?;
        let edge = if crossing.g_curr > crossing.g_prev {
            crate::dynamics::events::EventEdge::Rising
        } else if crossing.g_curr < crossing.g_prev {
            crate::dynamics::events::EventEdge::Falling
        } else {
            crate::dynamics::events::EventEdge::AtSurface
        };
        let hit = RefinedEventHit::new(dim, t_event, best_state, edge, value)?;

        Ok(RefinedEvent {
            event_index: crossing.event_index,
            hit,
        })
    }

    /// Characterize a refined event into the action the propagator should take.
    ///
    /// A terminal event stops propagation ([`EventAction::Stop`]). A
    /// non-terminal event continues past the crossing. Refinement enriches
    /// event metadata only; it does not claim a state reset after the
    /// integrator has already advanced past the crossing. This method is
    /// infallible.
    pub(crate) fn characterize(&self, _event: &RefinedEvent) -> EventAction {
        if self.options.terminal() {
            EventAction::Stop
        } else {
            EventAction::Continue
        }
    }
}

#[cfg(test)]
impl EventDispatcher {
    pub(crate) fn from_locators(
        locators: Vec<super::events::EventLocator>,
        options: EventOptions,
        model_dim: usize,
    ) -> LeibnizResult<Self> {
        let surfaces = locators
            .iter()
            .map(|locator| locator.build_surface(model_dim))
            .collect::<LeibnizResult<Vec<_>>>()?;
        Ok(Self::new(surfaces, options.prepare()?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::{
        dynamics::{DynamicsModel, context::DynamicsContext},
        propagation::events::{EventLocator, EventOptions},
    };

    /// Minimal linear-drift model: constant velocity, so `x(t) = x0 + vx*t`.
    /// The `plane_crossing` event on component 0 has a single zero-crossing.
    struct LinearDriftModel;

    #[test]
    fn segment_output_sizing_scales_one_grid_interval_to_two_rows() {
        let requested_t_eval: Vec<f64> = (0..=1_000).map(|index| index as f64).collect();
        let sizing = SegmentOutputSizing::from_requested_grid(&requested_t_eval);

        assert_eq!(sizing.minimum_rows_for_span(499.0, 500.0), 2);
    }

    #[test]
    fn segment_output_sizing_keeps_the_full_grid_as_its_upper_bound() {
        let requested_t_eval: Vec<f64> = (0..=1_000).map(|index| index as f64).collect();
        let sizing = SegmentOutputSizing::from_requested_grid(&requested_t_eval);

        assert_eq!(sizing.minimum_rows_for_span(0.0, 1_000.0), 1_001);
    }

    #[test]
    fn segment_output_grid_preserves_requested_rows_and_exact_segment_endpoints() {
        let requested_t_eval = [0.0, 1.0, 2.0, 3.0, 4.0];
        let output = segment_output_grid(&requested_t_eval, 0.5, 3.5, 2);

        assert_eq!(output, vec![0.5, 1.0, 2.0, 3.0, 3.5]);
    }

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
            DynamicsContext::inertial_translational(crate::environment::frames::InertialAxes::J2000)
        }
    }

    #[test]
    fn enrich_event_refines_metadata_without_claiming_a_state_reset() {
        // Plane crossing at x = 0; a non-terminal observation continues.
        let dispatcher = EventDispatcher::from_locators(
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
            6,
        )
        .unwrap()
        .with_refined_events(true);
        assert!(dispatcher.refined_events_enabled());

        let model = LinearDriftModel;
        // Start at x = +1, drift to x = -1 over [0, 2]: crosses x = 0 at t = 1.
        let y_prev = [1.0, 0.0, 0.0, -1.0, 0.0, 0.0];
        let y_curr = [-1.0, 0.0, 0.0, -1.0, 0.0, 0.0];

        let mut scratch = Vec::new();
        let (refined, action) = dispatcher
            .enrich_event(&model, 0.0, &y_prev, 2.0, &y_curr, &mut scratch)
            .expect("a crossing should be refined");

        // brent_try (shared solver) should locate the crossing near t = 1.
        assert!(
            (refined.epoch() - 1.0).abs() < 1.0e-6,
            "refined event time should be ~1.0, got {}",
            refined.epoch()
        );
        // Refined state on the plane: x ~ 0.
        assert!(refined.state()[0].abs() < 1.0e-6);
        assert_eq!(action, EventAction::Continue);
    }

    #[test]
    fn event_refinement_failure_never_uses_bracket_endpoint() {
        let dispatcher = EventDispatcher::from_locators(
            vec![EventLocator::PlaneCrossing {
                component: 0,
                value: 0.0,
            }],
            EventOptions {
                direction: 0,
                terminal: true,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
            6,
        )
        .unwrap();
        let claimed_crossing = EventCrossing {
            event_index: 0,
            t_prev: 0.0,
            t_curr: 2.0,
            g_prev: -1.0,
            g_curr: 1.0,
        };
        let state_before = [1.0, 0.0, 0.0, -1.0, 0.0, 0.0];
        let state_after = [2.0, 0.0, 0.0, -1.0, 0.0, 0.0];

        let error = dispatcher
            .refine(
                &claimed_crossing,
                &LinearDriftModel,
                &state_before,
                &state_after,
            )
            .expect_err("an invalid actual bracket must not select its upper endpoint");

        assert!(
            error
                .to_string()
                .contains("refinement failed inside bracket")
        );
    }

    #[test]
    fn characterize_stops_on_terminal_regardless_of_refined_mode() {
        let dispatcher = EventDispatcher::from_locators(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: true,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
            6,
        )
        .unwrap()
        .with_refined_events(true);
        let event = RefinedEvent {
            event_index: 0,
            hit: RefinedEventHit::new(
                6,
                1.0,
                vec![0.0; 6],
                crate::dynamics::events::EventEdge::Rising,
                0.0,
            )
            .unwrap(),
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
            hit: RefinedEventHit::new(
                6,
                5.0,
                vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                crate::dynamics::events::EventEdge::Rising,
                0.0,
            )
            .unwrap(),
        };
        assert_eq!(refined.event_index, 0);
        assert_eq!(refined.epoch(), 5.0);
        assert_eq!(refined.state().len(), 6);
        assert_eq!(refined.direction(), 1);
    }

    #[test]
    fn check_crossings_output_buffer_pattern() {
        // Verify the output buffer pattern: check_crossings takes &mut Vec
        // and validates its bracket before filling it.
        let dispatcher = EventDispatcher::from_locators(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: false,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
            6,
        )
        .unwrap();

        let mut out = Vec::new();
        let y_prev = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let y_curr = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0];

        // With no locators, no crossings should be found
        dispatcher
            .check_crossings(0.0, &y_prev, 1.0, &y_curr, &mut out)
            .unwrap();
        assert!(out.is_empty());
    }

    #[test]
    fn characterize_refined_event_is_infallible() {
        let dispatcher = EventDispatcher::from_locators(
            Vec::new(),
            EventOptions {
                direction: 0,
                terminal: true,
                xtol: 1.0e-12,
                gtol: 1.0e-12,
            },
            6,
        )
        .unwrap();

        let event = RefinedEvent {
            event_index: 0,
            hit: RefinedEventHit::new(
                6,
                5.0,
                vec![1.0; 6],
                crate::dynamics::events::EventEdge::Rising,
                0.0,
            )
            .unwrap(),
        };

        // characterize takes &RefinedEvent and returns EventAction (no Result)
        let action = dispatcher.characterize(&event);
        assert_eq!(action, EventAction::Stop);
    }

    #[test]
    fn event_dispatch_has_spec_types() {
        let source = include_str!("event_dispatch.rs");
        let production_source = source
            .split("\n#[cfg(test)]\nmod tests")
            .next()
            .unwrap_or(source);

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
        let production_source = source
            .split("\n#[cfg(test)]\nmod tests")
            .next()
            .unwrap_or(source);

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
