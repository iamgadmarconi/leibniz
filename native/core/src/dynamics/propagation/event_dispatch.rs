//! Event detection and dispatch logic extracted from the propagation service.
//!
//! `EventDispatcher` wraps event-related bookkeeping during the integration
//! loop: tracking whether a terminal event was hit, accumulating event state,
//! and updating segment results with event data.

use crate::dynamics::maneuvers::segment::SegmentResult;

// ── Types ───────────────────────────────────────────────────────────────────

/// Accumulated event state tracked during the integration loop.
///
/// Architecture decision: extracted to encapsulate the scattered event
/// tracking variables (hit_event, hit_event_time, hit_event_state, etc.)
/// that were previously individual locals in execute_prepared_runtime.
#[derive(Debug, Clone)]
pub(crate) struct EventState {
    pub(crate) hit: bool,
    pub(crate) time: Option<f64>,
    pub(crate) state: Option<Vec<f64>>,
    pub(crate) edge: Option<crate::dynamics::events::EventEdge>,
    pub(crate) value: Option<f64>,
}

impl EventState {
    pub(crate) fn new() -> Self {
        Self {
            hit: false,
            time: None,
            state: None,
            edge: None,
            value: None,
        }
    }

    /// Update this event state from a completed segment result.
    /// Only records the event if the segment actually detected one.
    pub(crate) fn record_from_segment(&mut self, leg: &SegmentResult) {
        if leg.event_hit {
            self.hit = true;
            self.time = leg.event_time;
            self.state = leg.event_state.clone();
            self.edge = leg.event_edge;
            self.value = leg.event_value;
        }
    }

    /// Whether the propagation should stop (terminal event was hit).
    pub(crate) fn should_terminate(&self, terminal: bool) -> bool {
        self.hit && terminal
    }
}
