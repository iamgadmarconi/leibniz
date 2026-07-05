//! Shared request/response plumbing of the network sim services (N1
//! `sim.rs`, N2 `isl.rs`, N3/N4 `service.rs` — application layer):
//! the ONE home of the previously verbatim-triplicated service blocks
//! — the shared grid + throughput scalars ([`SharedScalars`]), the C6
//! schedule-interval rule (g) ([`validate_schedule_intervals`]), the
//! ONE-shared-sim-grid equality checks
//! ([`validate_shared_grid_scalars`]), the overhead-efficiency rule
//! (e) ([`validate_overhead_efficiency`]), the explicit-march-step
//! rule (d) with its `MAX_DATA_FLOW_SAMPLES` cap
//! ([`validate_sim_step`]), the defensive engine-series grid check
//! ([`check_series_grid`]), and the six-channel flow-series length
//! re-validation ([`check_flow_series_lengths`]).
//!
//! Every helper takes the calling service's error prefix/labels so the
//! emitted messages keep naming the exact request field of THAT
//! service — the rule bodies are single-homed, the diagnostics stay
//! per-service. Request/response types stay per-service by design.

use crate::{
    comms::{
        link::service::sample_count,
        network::{channel::ChannelGrid, flow::DirectedFlowSeries},
        simulation::flow::MAX_DATA_FLOW_SAMPLES,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The shared sim grid + throughput scalars of one service run
/// (derived ONCE at step 1 of each service's `simulate` and handed to
/// every per-direction/per-edge lowering). The default-grid flag is
/// NOT stored: THE single definition is
/// [`ChannelGrid::is_default_grid`] (exact step equality).
#[derive(Clone, Copy)]
pub(crate) struct SharedScalars {
    /// The shared channel grid (start, march step, single-home sample
    /// count, engine-source step).
    pub grid: ChannelGrid,
    /// Framing/protocol overhead efficiency applied to every
    /// direction's/edge's rate series.
    pub overhead_efficiency: f64,
}

/// The C6 schedule rule (g), single-homed: every interval has finite
/// endpoints with `start` strictly before `end`; an EMPTY vec is VALID
/// (zero scheduled contact time — the drain gate is never open); a
/// `None` schedule is ungated. Sorting/disjointness is NOT required —
/// the single-home interval math coalesces defensively downstream.
/// Rejections name `{label}.schedule[{index}]`.
pub(crate) fn validate_schedule_intervals(
    schedule: Option<&[(f64, f64)]>,
    label: &str,
) -> LeibnizResult<()> {
    if let Some(intervals) = schedule {
        for (index, &(start_et, end_et)) in intervals.iter().enumerate() {
            if !start_et.is_finite() || !end_et.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "{label}.schedule[{index}] endpoints must be finite, got \
                     ({start_et}, {end_et})"
                )));
            }
            if start_et >= end_et {
                return Err(LeibnizError::validation(format!(
                    "{label}.schedule[{index}] start must be strictly before end, got \
                     ({start_et}, {end_et})"
                )));
            }
        }
    }
    Ok(())
}

/// The ONE-shared-sim-grid rule, single-homed: two embedded engine
/// requests must carry an identical `time_span` AND an identical
/// `sample_step_s` (EXACT f64 equality — the grids must be the SAME
/// single-home construction). `a`/`b` are `((start, end), step)`
/// scalar pairs; `a_label`/`b_label` name the two requests in the
/// rejection (e.g. `"downlink"`/`"uplink"`, `"a_to_b"`/`"b_to_a"`,
/// `"edges[0]"`/`"edges[3]"`).
pub(crate) fn validate_shared_grid_scalars(
    prefix: &str,
    a_label: &str,
    b_label: &str,
    a: ((f64, f64), f64),
    b: ((f64, f64), f64),
) -> LeibnizResult<()> {
    let ((a_span, a_step), (b_span, b_step)) = (a, b);
    if b_span != a_span {
        return Err(LeibnizError::validation(format!(
            "{prefix} {b_label} must share an identical time_span with {a_label} \
             (one shared sim grid), got {b_label} ({}, {}) vs {a_label} ({}, {})",
            b_span.0, b_span.1, a_span.0, a_span.1
        )));
    }
    if b_step != a_step {
        return Err(LeibnizError::validation(format!(
            "{prefix} {b_label} must share an identical sample_step_s with {a_label} \
             (one shared sim grid), got {b_label} {b_step} vs {a_label} {a_step}"
        )));
    }
    Ok(())
}

/// The C6 overhead rule (e), single-homed: a single framing/protocol
/// efficiency factor, finite and in `(0.0, 1.0]`.
pub(crate) fn validate_overhead_efficiency(
    prefix: &str,
    overhead_efficiency: f64,
) -> LeibnizResult<()> {
    if !overhead_efficiency.is_finite() || overhead_efficiency <= 0.0 || overhead_efficiency > 1.0 {
        return Err(LeibnizError::validation(format!(
            "{prefix} overhead_efficiency must be finite, > 0, and <= 1, got \
             {overhead_efficiency}"
        )));
    }
    Ok(())
}

/// The C6 explicit-march-step rule (d), single-homed: `sim_step_s`,
/// when `Some(dt)`, must be finite and strictly positive, and the
/// derived sim sample count over the shared span (single-home
/// grid-snap [`sample_count`]) at most [`MAX_DATA_FLOW_SAMPLES`]. The
/// `None` default needs no cap check (the engines' own grids are
/// already capped by their request validation, and the marches
/// re-guard the cap defensively); `shared_span` is `None` only for
/// callers whose reference request may be absent.
pub(crate) fn validate_sim_step(
    prefix: &str,
    sim_step_s: Option<f64>,
    shared_span: Option<(f64, f64)>,
) -> LeibnizResult<()> {
    if let Some(dt) = sim_step_s {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "{prefix} sim_step_s must be finite and > 0, got {dt}"
            )));
        }
        if let Some((start, end)) = shared_span {
            let count = sample_count(start, end, dt);
            if count > MAX_DATA_FLOW_SAMPLES as f64 {
                return Err(LeibnizError::validation(format!(
                    "{prefix} sim_step_s = {dt} yields {count} samples over the shared \
                     time span ({start}, {end}), exceeding the supported limit \
                     MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
                )));
            }
        }
    }
    Ok(())
}

/// Defensive engine-series grid check (the C6 step-4 contract,
/// single-homed): an empty engine series is always a violation, and on
/// the default grid ([`ChannelGrid::is_default_grid`]) the source
/// series length equals the derived grid count by construction
/// (identical single-home formula). `service` is the observed
/// operation prefix (e.g. `"comms isl simulation"`), `slot` the
/// request slot (e.g. `"downlink"`, `"edges[2]"`), `engine` the engine
/// family (`"contact"` / `"crosslink"`).
pub(crate) fn check_series_grid(
    service: &str,
    slot: &str,
    engine: &str,
    series_len: usize,
    grid: ChannelGrid,
) -> LeibnizResult<()> {
    if series_len == 0 {
        return Err(LeibnizError::runtime(format!(
            "{service}: the {slot} {engine} engine returned an empty series; the \
             deterministic sample grid contract was violated"
        )));
    }
    if grid.is_default_grid() && series_len != grid.sample_count {
        return Err(LeibnizError::runtime(format!(
            "{service}: {slot} source series length {series_len} differs from the \
             derived grid count {}; the shared deterministic sample grid contract was \
             violated",
            grid.sample_count
        )));
    }
    Ok(())
}

/// Defensive re-validation of one direction's marched flow series
/// (single-homed): every one of the six channels parallel to the
/// shared grid (the march guarantees it; the callers' LAST-entry reads
/// must never panic).
pub(crate) fn check_flow_series_lengths(
    service: &str,
    slot: &str,
    series: &DirectedFlowSeries,
    sample_count: usize,
) -> LeibnizResult<()> {
    for (name, len) in [
        ("source_fill_bits", series.source_fill_bits.len()),
        ("destination_fill_bits", series.destination_fill_bits.len()),
        ("transferred_bits_step", series.transferred_bits_step.len()),
        (
            "cumulative_generated_bits",
            series.cumulative_generated_bits.len(),
        ),
        (
            "cumulative_delivered_bits",
            series.cumulative_delivered_bits.len(),
        ),
        (
            "cumulative_dropped_bits",
            series.cumulative_dropped_bits.len(),
        ),
    ] {
        if len != sample_count {
            return Err(LeibnizError::runtime(format!(
                "{service}: {slot} flow series channel {name} length {len} differs \
                 from the shared grid sample count {sample_count}; the march grid \
                 contract was violated"
            )));
        }
    }
    Ok(())
}
