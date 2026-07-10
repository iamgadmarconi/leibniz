//! Comms data-flow metrics (C6): backlog, oldest-data latency, per-pass
//! volume, and overflow events over the `CommsTelemetry` SoA.
//!
//! FROZEN conventions: volumes bits, rates bit/s, times seconds (TDB
//! `et` for absolute epochs); `margin_db = achieved - required`;
//! analysis never imports from the comms domain (layering: comms depends
//! on analysis, never the reverse).
//!
//! All metrics are pure, deterministic post-processing over the telemetry
//! view (no RNG, no `Context`); every public function validates the view
//! first and propagates the validation error.

use crate::{
    analysis::{
        access::AccessWindow,
        comms::telemetry::{CommsTelemetry, FlowDirection},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Recorder backlog statistics over one data-flow run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BacklogStats {
    /// Peak recorder fill, bits.
    pub peak_fill_bits: f64,
    /// Sample time of the peak fill, seconds (FROZEN tie-break: the FIRST
    /// sample attaining the peak).
    pub peak_fill_time_s: f64,
    /// Minimum recorder fill, bits.
    pub min_fill_bits: f64,
    /// Time-weighted (trapezoidal) mean recorder fill, bits.
    pub mean_fill_bits: f64,
    /// Recorder fill at the final sample, bits.
    pub final_fill_bits: f64,
    /// Peak fill as a fraction of the recorder capacity.
    pub peak_capacity_fraction: f64,
}

/// One sample of the oldest-onboard-data age series.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DataLatencySample {
    /// Sample time, seconds.
    pub time_s: f64,
    /// Age of the oldest data still onboard, seconds.
    pub age_s: f64,
}

/// Downlinked volume attributed to one contact window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassVolume {
    /// Window start epoch, TDB `et` seconds (echoed unclamped from the
    /// input window).
    pub start_epoch_et: f64,
    /// Window end epoch, TDB `et` seconds (echoed unclamped from the
    /// input window).
    pub end_epoch_et: f64,
    /// Volume downlinked inside the window, bits.
    pub downlinked_bits: f64,
}

/// One contiguous recorder-overflow (drop-new) interval.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OverflowEvent {
    /// Overflow interval start, seconds.
    pub start_time_s: f64,
    /// Overflow interval end, seconds.
    pub end_time_s: f64,
    /// Volume dropped during the event, bits.
    pub dropped_bits: f64,
}

/// Backlog statistics over a validated telemetry run.
///
/// Direction-agnostic: the stats describe whatever store
/// `recorder_fill_bits` watches — the source recorder under
/// [`FlowDirection::Downlink`], the spacecraft destination store under
/// [`FlowDirection::Uplink`] (the N1 mapping).
///
/// `peak_fill_time_s` is the FIRST sample time attaining the peak (frozen
/// tie-break). `mean_fill_bits` is the TIME-WEIGHTED trapezoidal mean:
/// the sum over consecutive samples of
/// `0.5 * (fill_i + fill_{i+1}) * (t_{i+1} - t_i)`, divided by
/// `t_last - t_first`. Degenerate case: a single-sample view returns that
/// sample's fill as the mean (there is no time span to weight over).
/// `peak_capacity_fraction = peak_fill_bits / capacity_bits`.
pub fn backlog_stats(view: &CommsTelemetry) -> LeibnizResult<BacklogStats> {
    view.validate()?;
    let fill = &view.recorder_fill_bits;
    let times = &view.times_s;
    let n = fill.len();

    let mut peak_fill_bits = fill[0];
    let mut peak_fill_time_s = times[0];
    let mut min_fill_bits = fill[0];
    for (i, &f) in fill.iter().enumerate().skip(1) {
        // Strict inequality keeps the FIRST attainment of the peak.
        if f > peak_fill_bits {
            peak_fill_bits = f;
            peak_fill_time_s = times[i];
        }
        if f < min_fill_bits {
            min_fill_bits = f;
        }
    }

    let mean_fill_bits = if n == 1 {
        fill[0]
    } else {
        let mut area = 0.0;
        for i in 0..n - 1 {
            area += 0.5 * (fill[i] + fill[i + 1]) * (times[i + 1] - times[i]);
        }
        area / (times[n - 1] - times[0])
    };

    Ok(BacklogStats {
        peak_fill_bits,
        peak_fill_time_s,
        min_fill_bits,
        mean_fill_bits,
        final_fill_bits: fill[n - 1],
        peak_capacity_fraction: peak_fill_bits / view.capacity_bits,
    })
}

/// Acceptance epoch of the stored bit at cumulative acceptance coordinate
/// `coord`, by piecewise-linear interpolation on the sampled
/// `(times[j], accepted[j])` curve.
///
/// Locates the first segment whose accepted value rises STRICTLY ABOVE
/// `coord` and interpolates linearly inside it. Flat segments holding
/// exactly `coord` are SKIPPED: the bit at coordinate `coord` is accepted
/// only when the accepted count passes `coord`, so data stored after a
/// full drain-and-pause is dated to its actual (re-)acceptance epoch,
/// never to the epoch of data that was already downlinked before the
/// pause. Coordinates strictly below `accepted[0]` map to `times[0]`
/// (bits already accepted at the first sample). A coordinate at or beyond
/// `accepted[last]` is only reachable for non-conserving producers and
/// fail-soft clamps to the final sample time.
///
/// `cursor` is a resumable scan position: across calls with
/// NON-DECREASING `coord` (the cumulative-downlink coordinate is
/// non-decreasing) the crossing index is monotone, so resuming from the
/// previous hit keeps a whole series scan linear instead of quadratic.
fn acceptance_epoch(times: &[f64], accepted: &[f64], coord: f64, cursor: &mut usize) -> f64 {
    if coord < accepted[0] {
        return times[0];
    }
    for j in *cursor..accepted.len() - 1 {
        if accepted[j + 1] > coord {
            // Reaching here guarantees accepted[j] <= coord < accepted[j+1]
            // (accepted[cursor] <= every earlier coord <= coord), so the
            // rise is strictly positive and frac lies in [0, 1).
            *cursor = j;
            let frac = (coord - accepted[j]) / (accepted[j + 1] - accepted[j]);
            return times[j] + frac * (times[j + 1] - times[j]);
        }
    }
    *cursor = accepted.len() - 1;
    times[times.len() - 1]
}

/// Oldest-onboard-data age series over a validated telemetry run: the
/// plan's "age of oldest stored bit" approximation.
///
/// DOWNLINK ONLY (N1 direction gate): this metric hard-codes the C6
/// downlink FIFO-drain semantics — `oldest_coord =
/// cumulative_downlinked_bits[i] - fill0` assumes downlinked bits LEAVE
/// `recorder_fill_bits`. Under the N1 uplink mapping delivered bits
/// ENTER that channel instead (`fill = fill0 + downlinked`), and the
/// same arithmetic would silently date the store's oldest bit by when
/// the GROUND generation stream crossed the delivered coordinate — a
/// wrong answer with no error. A view whose
/// [`direction`](CommsTelemetry::direction) is not
/// [`FlowDirection::Downlink`] is therefore rejected loudly (the repo's
/// never-silently convention) until N4's network surface carries a
/// per-direction latency metric.
///
/// This is a FIFO sample-resolution APPROXIMATION with these frozen
/// modeling choices:
///
/// - (a) the store drains first-in-first-out;
/// - (b) dropped bits are NEW bits (drop-new), so the ACCEPTED stream
///   `accepted_i = cumulative_generated_bits[i] - cumulative_dropped_bits[i]`
///   is non-decreasing and orders the stored bits;
/// - (c) the initial fill `fill0 = recorder_fill_bits[0]` is treated as
///   accepted exactly at `times_s[0]` (the true generation epochs of
///   pre-run data are unknown).
///
/// Algorithm per sample `i`:
/// - if `recorder_fill_bits[i] == 0.0`, `age_s = 0.0` (frozen: an empty
///   recorder has zero latency);
/// - else let `oldest_coord = cumulative_downlinked_bits[i] - fill0`; if
///   `oldest_coord` is strictly negative the oldest stored bit is initial
///   stock: `age_s = times_s[i] - times_s[0]`;
/// - else find `tau`, the acceptance epoch, by piecewise-linear
///   interpolation on the sampled `(times_s[j], accepted_j)` curve —
///   the first segment on which the curve rises STRICTLY ABOVE
///   `oldest_coord` (flat segments are skipped: data stored after a full
///   drain is dated to its actual acceptance epoch, never to the epoch of
///   data already downlinked before the pause) — and
///   `age_s = times_s[i] - tau`.
///
/// The output has one sample per telemetry sample, in the same order.
/// Because `oldest_coord` is non-decreasing along the run, the epoch
/// lookup resumes from the previous crossing (a cursor), keeping the
/// whole series linear in the sample count.
pub fn data_latency_series(view: &CommsTelemetry) -> LeibnizResult<Vec<DataLatencySample>> {
    view.validate()?;
    // N1 direction gate (see the doc above): the downlink FIFO-drain
    // arithmetic below silently mis-dates the oldest stored bit on
    // uplink-mapped telemetry — reject loudly instead.
    if view.direction != FlowDirection::Downlink {
        return Err(LeibnizError::validation(format!(
            "data_latency_series supports only FlowDirection::Downlink telemetry (the \
             C6 FIFO-drain fill semantics); got {:?}, whose recorder_fill_bits is the \
             DESTINATION store (delivered bits enter it), so the downlink oldest-bit \
             arithmetic would silently mis-date the stored data",
            view.direction
        )));
    }
    let times = &view.times_s;
    let fill0 = view.recorder_fill_bits[0];
    let accepted: Vec<f64> = view
        .cumulative_generated_bits
        .iter()
        .zip(&view.cumulative_dropped_bits)
        .map(|(generated, dropped)| generated - dropped)
        .collect();

    let mut series = Vec::with_capacity(times.len());
    let mut cursor = 0usize;
    for (i, &t) in times.iter().enumerate() {
        let age_s = if view.recorder_fill_bits[i] == 0.0 {
            0.0
        } else {
            let oldest_coord = view.cumulative_downlinked_bits[i] - fill0;
            if oldest_coord < 0.0 {
                // The oldest stored bit is initial stock, accepted at t0.
                t - times[0]
            } else {
                t - acceptance_epoch(times, &accepted, oldest_coord, &mut cursor)
            }
        };
        series.push(DataLatencySample { time_s: t, age_s });
    }
    Ok(series)
}

/// Piecewise-linear interpolation of a cumulative channel at time `t`
/// (exact at sample instants). `t` must lie within the sampled span.
fn interp_cumulative(times: &[f64], values: &[f64], t: f64) -> f64 {
    // Largest index j with times[j] <= t.
    let j = match times.partition_point(|&x| x <= t) {
        0 => 0,
        k => k - 1,
    };
    if j + 1 >= times.len() || t == times[j] {
        return values[j];
    }
    let frac = (t - times[j]) / (times[j + 1] - times[j]);
    values[j] + (values[j + 1] - values[j]) * frac
}

/// Downlinked volume attributed to each contact window.
///
/// Every window's `start_epoch_et` / `end_epoch_et` must be FINITE
/// (windows are caller-supplied and unvalidated; a NaN epoch would
/// otherwise clamp to the full sampled span through IEEE min/max and
/// silently attribute the run's total volume to the window) — a
/// violation rejects loudly naming the window index.
///
/// For each window IN INPUT ORDER, `[start_epoch_et, end_epoch_et]` is
/// clamped to the sampled span `[times_s.first, times_s.last]`. If the
/// clamped interval is empty, `downlinked_bits = 0.0`; otherwise
/// `downlinked_bits = D(clamped end) - D(clamped start)` where `D` is the
/// piecewise-linear interpolation of `cumulative_downlinked_bits` between
/// samples (exact at sample instants). The window epochs are echoed
/// UNCLAMPED in the output record.
pub fn per_pass_volume(
    view: &CommsTelemetry,
    windows: &[AccessWindow],
) -> LeibnizResult<Vec<PassVolume>> {
    view.validate()?;
    for (index, w) in windows.iter().enumerate() {
        if !w.start_epoch_et.is_finite() || !w.end_epoch_et.is_finite() {
            return Err(LeibnizError::validation(format!(
                "per_pass_volume windows[{index}] epochs must be finite, got \
                 start_epoch_et = {}, end_epoch_et = {}",
                w.start_epoch_et, w.end_epoch_et,
            )));
        }
    }
    let times = &view.times_s;
    let t_first = times[0];
    let t_last = times[times.len() - 1];

    let volumes = windows
        .iter()
        .map(|w| {
            let start = w.start_epoch_et.max(t_first);
            let end = w.end_epoch_et.min(t_last);
            let downlinked_bits = if start >= end {
                0.0
            } else {
                interp_cumulative(times, &view.cumulative_downlinked_bits, end)
                    - interp_cumulative(times, &view.cumulative_downlinked_bits, start)
            };
            PassVolume {
                start_epoch_et: w.start_epoch_et,
                end_epoch_et: w.end_epoch_et,
                downlinked_bits,
            }
        })
        .collect();
    Ok(volumes)
}

/// Contiguous recorder-overflow intervals over a validated telemetry run.
///
/// Step `i` (from sample `i` to `i+1`) drops iff
/// `cumulative_dropped_bits[i+1] > cumulative_dropped_bits[i]`. MAXIMAL
/// runs of consecutive dropping steps are grouped into one event with
/// `start_time_s` = the first dropping step's start-sample time,
/// `end_time_s` = the last dropping step's END-sample time, and
/// `dropped_bits` = the cumulative difference across the run. Events are
/// chronologically sorted by construction; a run with no drops yields an
/// empty `Vec`.
pub fn overflow_events(view: &CommsTelemetry) -> LeibnizResult<Vec<OverflowEvent>> {
    view.validate()?;
    let dropped = &view.cumulative_dropped_bits;
    let times = &view.times_s;
    let last = dropped.len() - 1;

    let mut events = Vec::new();
    let mut run_start: Option<usize> = None;
    for i in 0..last {
        let dropping = dropped[i + 1] > dropped[i];
        if dropping {
            run_start.get_or_insert(i);
        } else if let Some(start) = run_start.take() {
            events.push(OverflowEvent {
                start_time_s: times[start],
                end_time_s: times[i],
                dropped_bits: dropped[i] - dropped[start],
            });
        }
    }
    if let Some(start) = run_start {
        events.push(OverflowEvent {
            start_time_s: times[start],
            end_time_s: times[last],
            dropped_bits: dropped[last] - dropped[start],
        });
    }
    Ok(events)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a validated-shape view from the volume channels; rate/margin
    /// channels are filled with neutral valid values (unused by metrics).
    fn view(
        times: Vec<f64>,
        capacity: f64,
        fill: Vec<f64>,
        gen_cum: Vec<f64>,
        down_cum: Vec<f64>,
        drop_cum: Vec<f64>,
    ) -> CommsTelemetry {
        let n = times.len();
        CommsTelemetry {
            times_s: times,
            capacity_bits: capacity,
            direction: FlowDirection::Downlink,
            recorder_fill_bits: fill,
            generation_rate_bps: vec![0.0; n],
            downlink_rate_bps: vec![0.0; n],
            margin_db: vec![0.0; n],
            link_closed: vec![true; n],
            cumulative_generated_bits: gen_cum,
            cumulative_downlinked_bits: down_cum,
            cumulative_dropped_bits: drop_cum,
            battery_wh: Vec::new(),
            solar_input_w: Vec::new(),
            load_w: Vec::new(),
            transmit_gated: Vec::new(),
            transmit_gate_events: Vec::new(),
            soc: Vec::new(),
            bus_v: Vec::new(),
        }
    }

    /// AccessWindow literal with the extra fields None/0.0.
    fn window(start: f64, end: f64) -> AccessWindow {
        AccessWindow {
            start_epoch_et: start,
            end_epoch_et: end,
            duration_s: end - start,
            tca_epoch_et: 0.0,
            tca_range_km: 0.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        }
    }

    #[test]
    fn backlog_stats_closed_form() {
        // Symmetric triangle fill (dyadic values, exact in f64).
        let triangle = view(
            vec![0.0, 1.0, 2.0, 3.0, 4.0],
            1024.0,
            vec![0.0, 256.0, 512.0, 256.0, 0.0],
            vec![0.0, 256.0, 512.0, 512.0, 512.0],
            vec![0.0, 0.0, 0.0, 256.0, 512.0],
            vec![0.0; 5],
        );
        let stats = backlog_stats(&triangle).expect("triangle view must validate");
        assert_eq!(stats.peak_fill_bits, 512.0);
        assert_eq!(stats.peak_fill_time_s, 2.0);
        assert_eq!(stats.min_fill_bits, 0.0);
        assert_eq!(stats.mean_fill_bits, 256.0); // trapezoidal, exact
        assert_eq!(stats.final_fill_bits, 0.0);
        assert_eq!(stats.peak_capacity_fraction, 0.5);

        // Plateau: the peak is attained twice; peak_fill_time_s is the
        // FIRST attainment (frozen tie-break).
        let plateau = view(
            vec![0.0, 1.0, 2.0, 3.0],
            1024.0,
            vec![0.0, 512.0, 512.0, 0.0],
            vec![0.0, 512.0, 512.0, 512.0],
            vec![0.0, 0.0, 0.0, 512.0],
            vec![0.0; 4],
        );
        let stats = backlog_stats(&plateau).expect("plateau view must validate");
        assert_eq!(stats.peak_fill_bits, 512.0);
        assert_eq!(stats.peak_fill_time_s, 1.0);

        // Single-sample degenerate mean: the mean is that sample's fill.
        let single = view(
            vec![7.0],
            1024.0,
            vec![320.0],
            vec![320.0],
            vec![0.0],
            vec![0.0],
        );
        let stats = backlog_stats(&single).expect("single-sample view must validate");
        assert_eq!(stats.mean_fill_bits, 320.0);
        assert_eq!(stats.peak_fill_bits, 320.0);
        assert_eq!(stats.peak_fill_time_s, 7.0);
        assert_eq!(stats.min_fill_bits, 320.0);
        assert_eq!(stats.final_fill_bits, 320.0);
    }

    #[test]
    fn latency_constant_fill_no_drain() {
        // Generation at 128 bit/s from empty, no drain, step 1.0 s.
        let v = view(
            vec![0.0, 1.0, 2.0, 3.0, 4.0],
            1024.0,
            vec![0.0, 128.0, 256.0, 384.0, 512.0],
            vec![0.0, 128.0, 256.0, 384.0, 512.0],
            vec![0.0; 5],
            vec![0.0; 5],
        );
        let series = data_latency_series(&v).expect("view must validate");
        assert_eq!(series.len(), 5);
        // Initial empty sample has zero age.
        assert_eq!(series[0].age_s, 0.0);
        for (i, sample) in series.iter().enumerate() {
            assert_eq!(sample.time_s, v.times_s[i]);
            if v.recorder_fill_bits[i] > 0.0 {
                // Exact: the oldest bit was accepted at t0.
                assert_eq!(sample.age_s, v.times_s[i] - v.times_s[0]);
            }
        }
    }

    #[test]
    fn latency_steady_state_closed_form() {
        // MILESTONE KEY TEST: equal generation and drain at 128 bit/s with
        // initial fill 512 bits. For elapsed < fill0/rate = 4.0 s the
        // oldest stored bit is initial stock (age = elapsed, exact); from
        // elapsed 4.0 s on the age is the constant steady-state latency
        // fill0/rate = 4.0 s, exact (dyadic values).
        let n = 9;
        let times: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let cumulative: Vec<f64> = (0..n).map(|i| 128.0 * i as f64).collect();
        let v = view(
            times.clone(),
            1024.0,
            vec![512.0; n],
            cumulative.clone(),
            cumulative,
            vec![0.0; n],
        );
        let series = data_latency_series(&v).expect("view must validate");
        assert_eq!(series.len(), n);
        for (i, sample) in series.iter().enumerate() {
            let elapsed = times[i] - times[0];
            if elapsed < 4.0 {
                assert_eq!(sample.age_s, elapsed, "initial-stock age at sample {i}");
            } else {
                assert_eq!(sample.age_s, 4.0, "steady-state age at sample {i}");
            }
        }
    }

    #[test]
    fn latency_empty_recorder_is_zero_and_flat_segments_skip_to_reacceptance() {
        // REGRESSION (duty-cycled drain-to-empty): burst of 256 bits in
        // [0,1], drained in [1,2]; recorder empty over [2,4]; second burst
        // in [4,5]; drained again in [6,7]. The accepted curve is flat
        // over [1,4], so the oldest bit of the second burst (coordinate
        // 256, the flat value) must resolve to the physical re-acceptance
        // segment starting at t = 4.0 — NEVER to the leftmost time
        // attaining the flat value (t = 1.0), which would date the second
        // burst to an interval when the recorder held zero bits and
        // inflate every post-resume age by the full idle gap.
        let v = view(
            vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0],
            1024.0,
            vec![0.0, 256.0, 0.0, 0.0, 0.0, 256.0, 256.0, 0.0],
            vec![0.0, 256.0, 256.0, 256.0, 256.0, 512.0, 512.0, 512.0],
            vec![0.0, 0.0, 256.0, 256.0, 256.0, 256.0, 256.0, 512.0],
            vec![0.0; 8],
        );
        let series = data_latency_series(&v).expect("view must validate");
        let ages: Vec<f64> = series.iter().map(|s| s.age_s).collect();
        // Fully drained middle region (and endpoints) have zero age.
        assert_eq!(ages[0], 0.0);
        assert_eq!(ages[2], 0.0);
        assert_eq!(ages[3], 0.0);
        assert_eq!(ages[4], 0.0);
        assert_eq!(ages[7], 0.0);
        // First burst: oldest bit accepted at t0.
        assert_eq!(ages[1], 1.0);
        // Second burst: the flat run at coordinate 256 is skipped; the
        // oldest bit dates to the re-acceptance segment start t = 4.0.
        assert_eq!(ages[5], 1.0);
        assert_eq!(ages[6], 2.0);
    }

    /// Linear-time guard: 400k steady-drain samples resolve well inside a
    /// generous wall-clock bound. The per-sample epoch lookup resumes from
    /// a cursor; a from-zero rescan is O(n^2) (~8e10 inner iterations
    /// here) and cannot finish inside the bound on any realistic machine.
    #[test]
    fn latency_series_long_steady_drain_is_linear_time() {
        let n = 400_000usize;
        let times: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let cumulative: Vec<f64> = (0..n).map(|i| 128.0 * i as f64).collect();
        let v = view(
            times,
            1024.0,
            vec![512.0; n],
            cumulative.clone(),
            cumulative,
            vec![0.0; n],
        );
        let started = std::time::Instant::now();
        let series = data_latency_series(&v).expect("view must validate");
        assert!(
            started.elapsed() < std::time::Duration::from_secs(20),
            "data_latency_series over {n} samples must run in linear time, took {:?}",
            started.elapsed()
        );
        // Same closed form as the small steady-state test: age = elapsed
        // until the initial stock (fill0/rate = 4 s) drains, then 4.0 s.
        assert_eq!(series.len(), n);
        for (i, sample) in series.iter().enumerate().skip(4) {
            assert_eq!(sample.age_s, 4.0, "steady-state age at sample {i}");
        }
    }

    /// REGRESSION: windows with non-finite epochs are rejected loudly
    /// instead of clamping to the full sampled span (IEEE min/max drop
    /// the NaN operand) and silently reporting the run's total volume.
    #[test]
    fn per_pass_volume_rejects_non_finite_window_epochs() {
        let down = vec![0.0, 128.0, 256.0];
        let v = view(
            vec![0.0, 1.0, 2.0],
            1024.0,
            vec![0.0; 3],
            down.clone(),
            down,
            vec![0.0; 3],
        );
        for (start, end) in [
            (f64::NAN, 2.0),
            (0.0, f64::NAN),
            (f64::NEG_INFINITY, 2.0),
            (0.0, f64::INFINITY),
        ] {
            let err = per_pass_volume(&v, &[window(0.0, 1.0), window(start, end)])
                .expect_err("non-finite window epochs must be rejected")
                .to_string();
            for needle in ["windows[1]", "finite"] {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }
    }

    #[test]
    fn per_pass_volume_interpolated_closed_form() {
        // Piecewise-linear cumulative downlink over times 0..10: slope
        // 256 bit/s inside steps 3..7, zero elsewhere (dyadic, exact).
        let down = vec![
            0.0, 0.0, 0.0, 0.0, 256.0, 512.0, 768.0, 1024.0, 1024.0, 1024.0, 1024.0,
        ];
        let v = view(
            (0..11).map(f64::from).collect(),
            1024.0,
            vec![0.0; 11],
            down.clone(),
            down,
            vec![0.0; 11],
        );

        // Mid-step interpolation at both ends: D(6.5) - D(3.5) =
        // 896 - 128 = 768 exactly.
        let inside = window(3.5, 6.5);
        // Entirely outside the sampled span: zero volume.
        let outside = window(20.0, 30.0);
        // Overhangs the span end: clamps to t_last = 10.
        let overhang = window(6.5, 12.0);

        // Shuffled input order: output order equals input order.
        let windows = vec![overhang, inside, outside];
        let volumes = per_pass_volume(&v, &windows).expect("view must validate");
        assert_eq!(volumes.len(), 3);
        assert_eq!(volumes[0].downlinked_bits, 128.0); // 1024 - 896
        assert_eq!(volumes[1].downlinked_bits, 768.0);
        assert_eq!(volumes[2].downlinked_bits, 0.0);
        // Window epochs are echoed unclamped, in input order.
        assert_eq!(volumes[0].start_epoch_et, 6.5);
        assert_eq!(volumes[0].end_epoch_et, 12.0);
        assert_eq!(volumes[1].start_epoch_et, 3.5);
        assert_eq!(volumes[1].end_epoch_et, 6.5);
        assert_eq!(volumes[2].start_epoch_et, 20.0);
        assert_eq!(volumes[2].end_epoch_et, 30.0);
    }

    #[test]
    fn overflow_events_exact() {
        // Two separated drop runs: steps 2..4 (64 bits each) and step 8
        // (256 bits, ending at the final sample).
        let dropped = vec![
            0.0, 0.0, 0.0, 64.0, 128.0, 192.0, 192.0, 192.0, 192.0, 448.0,
        ];
        let v = view(
            (0..10).map(f64::from).collect(),
            1024.0,
            vec![0.0; 10],
            dropped.clone(),
            vec![0.0; 10],
            dropped,
        );
        let events = overflow_events(&v).expect("view must validate");
        assert_eq!(events.len(), 2);
        assert_eq!(events[0].start_time_s, 2.0);
        assert_eq!(events[0].end_time_s, 5.0);
        assert_eq!(events[0].dropped_bits, 192.0);
        // Run ending at the final sample closes at the last time.
        assert_eq!(events[1].start_time_s, 8.0);
        assert_eq!(events[1].end_time_s, 9.0);
        assert_eq!(events[1].dropped_bits, 256.0);
        // Chronologically sorted by construction.
        assert!(events[0].end_time_s < events[1].start_time_s);

        // An all-zero dropped channel yields no events.
        let quiet = view(
            vec![0.0, 1.0, 2.0],
            1024.0,
            vec![0.0; 3],
            vec![0.0; 3],
            vec![0.0; 3],
            vec![0.0; 3],
        );
        assert!(
            overflow_events(&quiet)
                .expect("quiet view must validate")
                .is_empty()
        );
    }

    /// N1 REGRESSION (direction gate): `data_latency_series` hard-codes
    /// the downlink FIFO-drain fill semantics, so an uplink-mapped view
    /// (delivered bits ENTER `recorder_fill_bits`) must be rejected
    /// loudly naming the direction — never silently mis-dated. The
    /// direction-agnostic metrics keep working on the same view.
    #[test]
    fn latency_rejects_uplink_direction_loudly() {
        // Uplink-shaped channels (the N1 mapping): fill = fill0 +
        // downlinked (delivered), while generation outruns the link.
        let mut v = view(
            vec![0.0, 1.0, 2.0, 3.0],
            1024.0,
            vec![0.0, 128.0, 256.0, 384.0],
            vec![0.0, 256.0, 512.0, 768.0],
            vec![0.0, 128.0, 256.0, 384.0],
            vec![0.0; 4],
        );
        v.direction = FlowDirection::Uplink;
        let err = data_latency_series(&v)
            .expect_err("uplink telemetry must be rejected by the latency metric")
            .to_string();
        for needle in ["data_latency_series", "Downlink", "Uplink"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
        // The direction-agnostic metrics stay available on uplink views.
        let stats = backlog_stats(&v).expect("backlog_stats is direction-agnostic");
        assert_eq!(stats.peak_fill_bits, 384.0);
        let volumes =
            per_pass_volume(&v, &[window(0.0, 3.0)]).expect("per_pass_volume works on uplink");
        assert_eq!(volumes[0].downlinked_bits, 384.0);
        assert!(
            overflow_events(&v)
                .expect("overflow_events works on uplink")
                .is_empty()
        );
    }

    #[test]
    fn every_metric_rejects_invalid_view() {
        // Length mismatch: margin_db shorter than times_s.
        let mut invalid = view(
            vec![0.0, 1.0, 2.0],
            1024.0,
            vec![0.0; 3],
            vec![0.0; 3],
            vec![0.0; 3],
            vec![0.0; 3],
        );
        invalid.margin_db.pop();

        let assert_rejected = |message: String| {
            assert!(
                message.contains("CommsTelemetry:"),
                "message {message:?} must carry the CommsTelemetry: prefix",
            );
        };
        assert_rejected(
            backlog_stats(&invalid)
                .expect_err("backlog_stats must reject")
                .to_string(),
        );
        assert_rejected(
            data_latency_series(&invalid)
                .expect_err("data_latency_series must reject")
                .to_string(),
        );
        assert_rejected(
            per_pass_volume(&invalid, &[window(0.0, 1.0)])
                .expect_err("per_pass_volume must reject")
                .to_string(),
        );
        assert_rejected(
            overflow_events(&invalid)
                .expect_err("overflow_events must reject")
                .to_string(),
        );
    }
}
