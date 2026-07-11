//! P5 comms-transmit load source: a per-transmitter constant load (W)
//! applied over half-open transmit intervals.
//!
//! Layering: comms data enters ONLY via the analysis contract
//! [`CommsTelemetry`] (`crate::analysis::comms`) or an explicit
//! schedule — `power/` NEVER imports `comms/` itself. The transmit
//! load value comes from the mission `LoadSpec` single home
//! (`crate::mission::power`), never re-derived.
//!
//! Units: power W, time TDB `et` seconds past J2000. Intervals follow
//! the frozen half-open start-inclusive end-exclusive convention.
//! Fully deterministic — no RNG, bit-identical replay.

use super::interval::{
    MarchGrid, TimeInterval, interval_flags, uniform_grid_step, validate_disjoint_sorted,
};
// `CommsTelemetry` is imported via its `analysis`-root re-export: the
// frozen P0 layering audit forbids the bare `comms` path token in
// `power/` code, and the analysis contract is the ONLY legal comms seam.
use crate::analysis::{CommsTelemetry, LeibnizError, LeibnizResult};
use crate::mission::power::LoadSpec;

/// Resolves the transmitter's load (W) from the mission [`LoadSpec`]
/// single home — the ONLY source of per-transmitter wattage (never
/// re-derived). A transmitter with no entry is a validation error
/// (mirror of the comms power gate f4 rule).
fn resolve_transmit_load_w(loads: &LoadSpec, transmitter: &str) -> LeibnizResult<f64> {
    loads.transmit_load_w(transmitter).ok_or_else(|| {
        LeibnizError::validation(format!(
            "comms transmit load source: transmitter '{transmitter}' has no load entry in \
             LoadSpec — a matching transmit_loads_w entry is required (the comms power \
             gate f4 rule)"
        ))
    })
}

/// Comms-transmit load source: named transmitter, its load in W (from
/// the mission `LoadSpec`), and the half-open transmit intervals.
#[derive(Debug, Clone, PartialEq)]
pub struct CommsTransmitSource {
    transmitter: String,
    load_w: f64,
    intervals: Vec<TimeInterval>,
}

impl CommsTransmitSource {
    /// Builds the source from an explicit transmit schedule, resolving
    /// the transmitter's load (W) in `loads`.
    pub fn from_schedule(
        loads: &LoadSpec,
        transmitter: &str,
        schedule: Vec<TimeInterval>,
    ) -> LeibnizResult<Self> {
        let load_w = resolve_transmit_load_w(loads, transmitter)?;
        validate_disjoint_sorted(&schedule, "comms transmit schedule")?;
        Ok(Self {
            transmitter: transmitter.to_string(),
            load_w,
            intervals: schedule,
        })
    }

    /// Builds the source from comms telemetry (the analysis contract),
    /// resolving the transmitter's load (W) in `loads`. The telemetry
    /// is validated first; the transmit intervals are derived via
    /// [`transmit_intervals_from_telemetry`].
    pub fn from_telemetry(
        loads: &LoadSpec,
        transmitter: &str,
        telemetry: &CommsTelemetry,
    ) -> LeibnizResult<Self> {
        let load_w = resolve_transmit_load_w(loads, transmitter)?;
        telemetry.validate()?;
        let intervals = transmit_intervals_from_telemetry(telemetry)?;
        Ok(Self {
            transmitter: transmitter.to_string(),
            load_w,
            intervals,
        })
    }

    pub fn transmitter(&self) -> &str {
        &self.transmitter
    }

    /// Transmit load in W.
    pub fn load_w(&self) -> f64 {
        self.load_w
    }

    /// Half-open transmit intervals, TDB et seconds past J2000.
    pub fn intervals(&self) -> &[TimeInterval] {
        &self.intervals
    }

    /// Evaluates the per-sample transmit load (W) on `grid` (ZOH,
    /// decisions at step START, half-open intervals).
    pub fn evaluate(&self, grid: &MarchGrid) -> LeibnizResult<Vec<f64>> {
        let flags = interval_flags(grid, &self.intervals);
        Ok(flags
            .iter()
            .map(|&active| if active { self.load_w } else { 0.0 })
            .collect())
    }
}

/// Extracts the half-open transmit intervals from comms telemetry (the
/// analysis contract — never the `comms/` domain).
///
/// Derivation (documented, frozen):
///
/// 1. The telemetry must carry at least 2 samples: a single-sample
///    telemetry cannot define a ZOH step width (validation error).
/// 2. The telemetry grid must be UNIFORM per the single-home
///    [`uniform_grid_step`] check (`interval.rs`): every consecutive
///    difference must match the first one within the shared
///    relative-plus-epoch-ulp tolerance; the first offending index is
///    named. `CommsTelemetry` only guarantees strictly increasing
///    times, so this is checked here. The derived `step` is the
///    span-averaged canonical step, not the ulp-polluted first
///    difference.
/// 3. The transmit-active flag at telemetry sample `j` is
///    `link_closed[j] AND NOT gated`, where `gated` means the optional
///    `transmit_gated` channel is non-empty AND `transmit_gated[j]` is
///    true. `transmit_gated[j] == true` means power vetoed the whole
///    step's drain — it is NOT link closure (frozen C7 semantics); an
///    empty channel means the power group is absent and nothing is
///    gated.
/// 4. Maximal true-runs `j0..j1` (inclusive) with `j1 < n - 1` collapse
///    into `TimeInterval` from `times_s[j0]` to `times_s[j1] + step`:
///    the run end extends one FULL step past the last true sample
///    because sample `j` is ZOH-active over `[t_j, t_j + step)`.
/// 5. FINAL-sample exception (frozen C7 semantics): the producing C7
///    flow simulates NO step after the final telemetry sample and
///    records base-only, ungated load there
///    (`comms/simulation/flow.rs`), so a run reaching sample `n - 1`
///    ends AT `times_s[n - 1]` (half-open — the final node itself
///    carries no transmit energy), never one step past; a run
///    consisting of ONLY the final sample yields no interval at all.
///    Extending past the final node would book one telemetry step of
///    transmit energy the comms simulation never drew and contradict
///    the recorded `load_w` channel at that node.
///
/// Rule 4 deliberately DIFFERS from `TransmitGateEvent::from_flags`
/// (`analysis/comms/telemetry.rs`), which ends at the last true NODE
/// (`end_et_s = times_s[j1]`): that type is a reporting artifact, this
/// one is an energy interval — dropping an interior run's last step
/// width would under-count transmit energy by one full step per run.
///
/// The resulting intervals are sorted and disjoint by construction
/// (debug-asserted via [`validate_disjoint_sorted`]).
pub fn transmit_intervals_from_telemetry(
    telemetry: &CommsTelemetry,
) -> LeibnizResult<Vec<TimeInterval>> {
    let times = &telemetry.times_s;
    let n = times.len();
    // Uniform-grid requirement: the single-home check (2-sample
    // minimum, finite positive step, epoch-ulp-aware uniformity) and
    // the canonical span-averaged step both come from
    // `uniform_grid_step` — never re-derived here.
    let step = uniform_grid_step(
        times,
        "transmit_intervals_from_telemetry: telemetry times_s",
    )?;
    // Defensive shape checks so this public function never indexes out
    // of bounds on unvalidated telemetry (from_telemetry runs the full
    // CommsTelemetry::validate first, which subsumes these).
    if telemetry.link_closed.len() != n {
        return Err(LeibnizError::validation(format!(
            "transmit_intervals_from_telemetry: link_closed has {} entries, expected {n}",
            telemetry.link_closed.len()
        )));
    }
    if !telemetry.transmit_gated.is_empty() && telemetry.transmit_gated.len() != n {
        return Err(LeibnizError::validation(format!(
            "transmit_intervals_from_telemetry: transmit_gated has {} entries, expected 0 \
             (power group absent) or {n}",
            telemetry.transmit_gated.len()
        )));
    }

    // gated means: the optional channel is present AND vetoes sample j.
    let gated = |j: usize| !telemetry.transmit_gated.is_empty() && telemetry.transmit_gated[j];
    let mut intervals = Vec::new();
    let mut run_start: Option<usize> = None;
    for j in 0..n {
        let active = telemetry.link_closed[j] && !gated(j);
        match (active, run_start) {
            (true, None) => run_start = Some(j),
            (false, Some(j0)) => {
                intervals.push(TimeInterval::new(times[j0], times[j - 1] + step)?);
                run_start = None;
            }
            _ => {}
        }
    }
    if let Some(j0) = run_start {
        // FINAL-sample exception (frozen C7 semantics, derivation rule
        // 5): no step follows the final telemetry sample — the C7 flow
        // records base-only, ungated load there — so a run reaching
        // sample n - 1 ends AT the final node (half-open: the node
        // itself carries no transmit energy), and a run of ONLY the
        // final sample yields no interval at all.
        if j0 < n - 1 {
            intervals.push(TimeInterval::new(times[j0], times[n - 1])?);
        }
    }

    debug_assert!(
        validate_disjoint_sorted(&intervals, "telemetry transmit intervals").is_ok(),
        "transmit intervals must be sorted and disjoint by construction"
    );
    Ok(intervals)
}
