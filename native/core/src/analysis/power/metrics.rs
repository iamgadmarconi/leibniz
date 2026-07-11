//! Derived power metrics over [`PowerTelemetry`] (P6, owned by
//! p6-analysis-metrics).
//!
//! Layering (frozen convention 7): this file imports NOTHING from the
//! `power/` domain — `std`, the crate error types, and the sibling
//! telemetry contract only.
//!
//! Frozen conventions: energies in Wh, power in W, SoC in [0,1] over
//! FULL capacity (usable floor `soc_floor = 1 - depth_of_discharge_limit`),
//! epochs in TDB seconds past J2000 (et).
//!
//! # Frozen integration semantics (ZOH step energy)
//!
//! Step `i` (for `i` in `0..=n-2`) contributes
//! `channel[i] * (times_s[i + 1] - times_s[i])` watt-seconds; the FINAL
//! sample contributes nothing — no step follows it (the comms
//! final-sample convention). `Wh = watt-seconds / 3600.0`. Summation is
//! plain left-to-right in index order (bit-reproducible).
//!
//! # Shape guards
//!
//! Metrics deliberately do NOT call [`PowerTelemetry::validate`] (no
//! coupling to the telemetry package). Each metric performs its OWN
//! minimal shape guards — `times_s` non-empty and every channel IT
//! reads present with length equal to `times_s` — rejecting via
//! [`LeibnizError::validation`] naming the channel. Metrics never panic
//! on valid shapes; all are pure and deterministic (no RNG).

use std::collections::BTreeMap;

use super::telemetry::PowerTelemetry;
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Seconds per hour for Wh conversion.
///
/// Declared locally because `analysis/power` never imports the `power/`
/// domain (frozen convention 7): the domain home of this constant is
/// `power/energy.rs`; analysis mirrors it exactly the way
/// `analysis/comms` mirrors `FlowDirection` instead of importing it.
const SECONDS_PER_HOUR: f64 = 3600.0;

/// Largest orbit index [`per_orbit_energy_balance`] accepts: `2^53`,
/// the last f64 whose integer neighborhood is exact.
///
/// Beyond it the `f64 -> usize` cast of the floored span/period ratio
/// loses integrality (and near `usize::MAX` the saturating cast makes
/// `orbit_index + 1` overflow), so a period that small relative to the
/// span is rejected up front rather than producing garbage orbit
/// bounds.
const MAX_ORBIT_INDEX: f64 = 9_007_199_254_740_992.0;

/// Minimum state of charge over the marched span.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MinSoc {
    /// Minimum SoC in [0,1] over FULL capacity.
    pub soc: f64,
    /// Epoch of the minimum (TDB seconds past J2000).
    pub epoch_et_s: f64,
    /// Sample index of the minimum.
    pub sample_index: usize,
}

/// Per-orbit array-in / load-out energy balance (energies in Wh).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitEnergyBalance {
    /// Zero-based orbit index from the start of the span.
    pub orbit_index: usize,
    /// Orbit-window start epoch (TDB seconds past J2000).
    pub start_et_s: f64,
    /// Orbit-window end epoch (TDB seconds past J2000).
    pub end_et_s: f64,
    /// Array energy delivered over the window in Wh.
    pub array_wh: f64,
    /// Load energy consumed over the window in Wh.
    pub load_wh: f64,
    /// Net energy (array minus load) over the window in Wh.
    pub net_wh: f64,
}

/// Eclipse statistics over the marched span.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EclipseStats {
    /// Number of distinct eclipse intervals.
    pub count: usize,
    /// Duration of the worst (longest) eclipse in seconds.
    pub worst_duration_s: f64,
    /// Peak shadow fraction of the worst eclipse in [0,1].
    pub worst_depth: f64,
    /// Worst-eclipse start epoch (TDB seconds past J2000).
    pub worst_start_et_s: f64,
    /// Worst-eclipse end epoch (TDB seconds past J2000).
    pub worst_end_et_s: f64,
}

/// One load source's share of total consumed energy.
#[derive(Debug, Clone, PartialEq)]
pub struct EnergyShare {
    /// Load-channel name.
    pub name: String,
    /// Energy consumed by this channel in Wh.
    pub energy_wh: f64,
    /// Fraction of total load energy in [0,1].
    pub fraction: f64,
}

/// Reject an empty time grid.
fn require_times_non_empty(times_s: &[f64]) -> LeibnizResult<()> {
    if times_s.is_empty() {
        return Err(LeibnizError::validation(
            "power metrics: telemetry channel `times_s` must be non-empty",
        ));
    }
    Ok(())
}

/// Reject a channel whose length differs from `times_s`, naming it.
fn require_channel_parity(
    times_len: usize,
    channel_len: usize,
    channel: &str,
) -> LeibnizResult<()> {
    if channel_len != times_len {
        return Err(LeibnizError::validation(format!(
            "power metrics: telemetry channel `{channel}` has length {channel_len} \
             but `times_s` has length {times_len}"
        )));
    }
    Ok(())
}

/// ZOH energy of one channel over the whole grid, in Wh (frozen
/// integration semantics documented on the module).
///
/// Caller guarantees `channel.len() == times_s.len()`.
fn zoh_energy_wh(times_s: &[f64], channel: &[f64]) -> f64 {
    let mut watt_seconds = 0.0;
    // Final sample contributes nothing: steps run 0..=n-2 only.
    for i in 0..times_s.len().saturating_sub(1) {
        watt_seconds += channel[i] * (times_s[i + 1] - times_s[i]);
    }
    watt_seconds / SECONDS_PER_HOUR
}

/// Minimum SoC (value, epoch, sample index) over the telemetry span.
///
/// Ties resolve to the FIRST occurrence of the minimum (strict `<`
/// comparison in index order).
pub fn min_soc(telemetry: &PowerTelemetry) -> LeibnizResult<MinSoc> {
    require_times_non_empty(&telemetry.times_s)?;
    require_channel_parity(telemetry.times_s.len(), telemetry.soc.len(), "soc")?;

    let mut best_index = 0usize;
    let mut best_soc = telemetry.soc[0];
    for (index, &soc) in telemetry.soc.iter().enumerate().skip(1) {
        if soc < best_soc {
            best_soc = soc;
            best_index = index;
        }
    }
    Ok(MinSoc {
        soc: best_soc,
        epoch_et_s: telemetry.times_s[best_index],
        sample_index: best_index,
    })
}

/// Margin between the observed minimum SoC and the usable floor
/// `soc_floor = 1 - depth_of_discharge_limit` (frozen SoC convention).
///
/// `soc_floor` is an EXPLICIT parameter: the caller derives it from
/// `BatterySpec::soc_floor` (the single home); this function never
/// re-derives it. It must be finite, at least `0.0`, and strictly
/// below `1.0`.
pub fn dod_margin(telemetry: &PowerTelemetry, soc_floor: f64) -> LeibnizResult<f64> {
    if !soc_floor.is_finite() || soc_floor < 0.0 || soc_floor >= 1.0 {
        return Err(LeibnizError::validation(format!(
            "power metrics: `soc_floor` must be finite, at least 0.0, and strictly \
             below 1.0, got {soc_floor}"
        )));
    }
    Ok(min_soc(telemetry)?.soc - soc_floor)
}

/// Per-orbit array/load/net energy balance in Wh over fixed
/// `orbit_period_s` windows.
///
/// Each step `(i, i + 1)` is assigned by its step-START time to
/// `orbit_index = floor((times_s[i] - times_s[0]) / orbit_period_s)` —
/// plain floor, no snapping. `array_wh` integrates `array_p_w`,
/// `load_wh` integrates `load_p_w` (frozen ZOH semantics on the
/// module), and `net_wh = array_wh - load_wh` is computed from the two
/// accumulated values. One record is returned per orbit index that
/// received at least one step, in ascending index order.
/// `start_et_s` / `end_et_s` are the NOMINAL orbit bounds
/// `times_s[0] + k * orbit_period_s` and
/// `times_s[0] + (k + 1) * orbit_period_s`; a trailing partial orbit is
/// included with its actual step coverage (its nominal end may lie past
/// the sampled span). A period so small relative to the span that an
/// orbit index would exceed [`MAX_ORBIT_INDEX`] (`2^53`) is rejected
/// with a validation error — past that the index arithmetic (f64 cast,
/// `+ 1` for the nominal end) is no longer exact.
pub fn per_orbit_energy_balance(
    telemetry: &PowerTelemetry,
    orbit_period_s: f64,
) -> LeibnizResult<Vec<OrbitEnergyBalance>> {
    if !orbit_period_s.is_finite() || orbit_period_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "power metrics: `orbit_period_s` must be finite and strictly positive, \
             got {orbit_period_s}"
        )));
    }
    let times_s = &telemetry.times_s;
    require_times_non_empty(times_s)?;
    require_channel_parity(times_s.len(), telemetry.array_p_w.len(), "array_p_w")?;
    require_channel_parity(times_s.len(), telemetry.load_p_w.len(), "load_p_w")?;

    // Accumulate watt-seconds per orbit index; BTreeMap iteration gives
    // ascending order and steps arrive in index order, so per-orbit
    // summation stays plain left-to-right (bit-reproducible).
    let start_et_s = times_s[0];
    // Guard the index arithmetic BEFORE any f64 -> usize cast: the cast
    // saturates for huge ratios, and `orbit_index + 1` (nominal end
    // bound below) would then overflow in debug / wrap in release,
    // yielding an orbit record whose end precedes its start. `times_s`
    // is strictly increasing, so the last step START carries the
    // largest index.
    let last_step_start_s = times_s[times_s.len().saturating_sub(2)];
    let max_index = ((last_step_start_s - start_et_s) / orbit_period_s).floor();
    if max_index > MAX_ORBIT_INDEX {
        return Err(LeibnizError::validation(format!(
            "power metrics: `orbit_period_s` = {orbit_period_s} is too small for the \
             telemetry span (orbit index {max_index} exceeds the supported cap \
             {MAX_ORBIT_INDEX})"
        )));
    }
    let mut orbits: BTreeMap<usize, (f64, f64)> = BTreeMap::new();
    for i in 0..times_s.len().saturating_sub(1) {
        let orbit_index = ((times_s[i] - start_et_s) / orbit_period_s).floor() as usize;
        let dt_s = times_s[i + 1] - times_s[i];
        let entry = orbits.entry(orbit_index).or_insert((0.0, 0.0));
        entry.0 += telemetry.array_p_w[i] * dt_s;
        entry.1 += telemetry.load_p_w[i] * dt_s;
    }

    Ok(orbits
        .into_iter()
        .map(|(orbit_index, (array_ws, load_ws))| {
            let array_wh = array_ws / SECONDS_PER_HOUR;
            let load_wh = load_ws / SECONDS_PER_HOUR;
            OrbitEnergyBalance {
                orbit_index,
                start_et_s: start_et_s + orbit_index as f64 * orbit_period_s,
                end_et_s: start_et_s + (orbit_index + 1) as f64 * orbit_period_s,
                array_wh,
                load_wh,
                net_wh: array_wh - load_wh,
            }
        })
        .collect())
}

/// Statistics of the worst eclipse, or `None` when the span has none.
///
/// An eclipse sample has `shadow_fraction` strictly below `1.0`
/// (visible-sun fraction: `1.0` fully lit, `0.0` umbra). Maximal runs
/// of consecutive eclipse samples are collapsed (the `from_flags`
/// run-collapse idiom); a run's duration is
/// `times_s[last] - times_s[first]` (grid-quantized — a single-sample
/// run has duration exactly `0.0`) and its depth is the maximum over
/// the run of `1.0 - shadow_fraction[i]`. `count` is the number of
/// runs; the worst run is the one with the LONGEST duration, ties
/// resolving to the earliest. Returns `Ok(None)` when no sample is
/// eclipsed.
pub fn worst_eclipse(telemetry: &PowerTelemetry) -> LeibnizResult<Option<EclipseStats>> {
    let times_s = &telemetry.times_s;
    require_times_non_empty(times_s)?;
    require_channel_parity(
        times_s.len(),
        telemetry.shadow_fraction.len(),
        "shadow_fraction",
    )?;

    let shadow_fraction = &telemetry.shadow_fraction;
    let n = times_s.len();
    let mut count = 0usize;
    let mut worst: Option<EclipseStats> = None;
    let mut i = 0usize;
    while i < n {
        if shadow_fraction[i] < 1.0 {
            let first = i;
            let mut depth = 0.0f64;
            while i < n && shadow_fraction[i] < 1.0 {
                let sample_depth = 1.0 - shadow_fraction[i];
                if sample_depth > depth {
                    depth = sample_depth;
                }
                i += 1;
            }
            let last = i - 1;
            count += 1;
            let duration_s = times_s[last] - times_s[first];
            // Strict `>` keeps the EARLIEST run on duration ties.
            let is_worse = worst
                .as_ref()
                .is_none_or(|current| duration_s > current.worst_duration_s);
            if is_worse {
                worst = Some(EclipseStats {
                    count: 0, // patched below once all runs are counted
                    worst_duration_s: duration_s,
                    worst_depth: depth,
                    worst_start_et_s: times_s[first],
                    worst_end_et_s: times_s[last],
                });
            }
        } else {
            i += 1;
        }
    }

    Ok(worst.map(|mut stats| {
        stats.count = count;
        stats
    }))
}

/// Energy (Wh) and fraction of total per named load channel.
///
/// One [`EnergyShare`] is returned per `load_channels` entry, in
/// channel declaration order; each energy follows the frozen ZOH rule
/// on the module. `fraction = energy_wh / total`, where `total` is the
/// plain left-to-right sum of all channel energies; when `total` is
/// `0.0` every fraction is `0.0` (no NaN).
pub fn per_source_energy_shares(telemetry: &PowerTelemetry) -> LeibnizResult<Vec<EnergyShare>> {
    let times_s = &telemetry.times_s;
    require_times_non_empty(times_s)?;
    for channel in &telemetry.load_channels {
        require_channel_parity(times_s.len(), channel.power_w.len(), &channel.name)?;
    }

    let energies_wh: Vec<f64> = telemetry
        .load_channels
        .iter()
        .map(|channel| zoh_energy_wh(times_s, &channel.power_w))
        .collect();
    let mut total_wh = 0.0f64;
    for &energy_wh in &energies_wh {
        total_wh += energy_wh;
    }

    Ok(telemetry
        .load_channels
        .iter()
        .zip(energies_wh)
        .map(|(channel, energy_wh)| EnergyShare {
            name: channel.name.clone(),
            energy_wh,
            fraction: if total_wh == 0.0 {
                0.0
            } else {
                energy_wh / total_wh
            },
        })
        .collect())
}

/// Battery throughput in full equivalent cycles over the span.
///
/// `FEC = sum over i in 0..=n-2 of |soc[i + 1] - soc[i]| / 2.0`, summed
/// plain left-to-right (the plan P9 FEC precursor).
pub fn battery_throughput_fec(telemetry: &PowerTelemetry) -> LeibnizResult<f64> {
    require_times_non_empty(&telemetry.times_s)?;
    require_channel_parity(telemetry.times_s.len(), telemetry.soc.len(), "soc")?;

    let mut fec = 0.0f64;
    for i in 0..telemetry.soc.len().saturating_sub(1) {
        fec += (telemetry.soc[i + 1] - telemetry.soc[i]).abs() / 2.0;
    }
    Ok(fec)
}
