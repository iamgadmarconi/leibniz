//! `CommsTelemetry` (C6): the frozen structure-of-arrays contract for
//! comms data-flow runs (the comms domain fills it; analysis consumes).
//!
//! FROZEN: structure-of-arrays view of one comms data-flow simulation
//! run. Times are absolute TDB `et` seconds past J2000. Bit volumes are
//! `f64` (exact for integer counts up to 2^53). Rates are bit/s. The
//! margin sign is `margin_db = achieved - required`. Every C6 channel is
//! required and parallel to `times_s`; the C7 power group is OPTIONAL
//! (empty means absent — the `AdcsTelemetryView` convention). The `pub`
//! fields below are the frozen data contract consumed by the metrics in
//! [`crate::analysis::comms::metrics`] and by historical data-flow
//! transport rows retained as regression artifacts.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Check that a channel has exactly `expected` entries (every C6 channel
/// is required; only the C7 power group is optional).
fn check_channel_len(name: &str, actual: usize, expected: usize) -> LeibnizResult<()> {
    if actual == expected {
        Ok(())
    } else {
        Err(LeibnizError::validation(format!(
            "CommsTelemetry: {name} has {actual} entries, expected {expected}",
        )))
    }
}

/// Check that every entry of a channel is finite.
fn check_finite_channel(name: &str, channel: &[f64]) -> LeibnizResult<()> {
    for (index, &value) in channel.iter().enumerate() {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "CommsTelemetry: {name}[{index}] = {value} must be finite",
            )));
        }
    }
    Ok(())
}

/// Check that every entry of a channel is finite and at least `0.0`, and
/// (when `max` is `Some`) at most `max`.
fn check_bounded_channel(name: &str, channel: &[f64], max: Option<f64>) -> LeibnizResult<()> {
    for (index, &value) in channel.iter().enumerate() {
        let in_bounds = match max {
            Some(max) => value.is_finite() && (0.0..=max).contains(&value),
            None => value.is_finite() && value >= 0.0,
        };
        if !in_bounds {
            let bound = match max {
                Some(max) => format!("within [0, {max}]"),
                None => ">= 0".to_string(),
            };
            return Err(LeibnizError::validation(format!(
                "CommsTelemetry: {name}[{index}] = {value} must be finite and {bound}",
            )));
        }
    }
    Ok(())
}

/// Check that a cumulative-volume channel is finite, non-negative and
/// non-decreasing along the run.
fn check_cumulative_channel(name: &str, channel: &[f64]) -> LeibnizResult<()> {
    for (index, &value) in channel.iter().enumerate() {
        if !(value.is_finite() && value >= 0.0) {
            return Err(LeibnizError::validation(format!(
                "CommsTelemetry: {name}[{index}] = {value} must be finite and >= 0",
            )));
        }
        if index > 0 && value < channel[index - 1] {
            return Err(LeibnizError::validation(format!(
                "CommsTelemetry: {name} must be non-decreasing \
                 ({name}[{index}] = {value} < {name}[{}] = {})",
                index - 1,
                channel[index - 1],
            )));
        }
    }
    Ok(())
}

/// One grid-quantized maximal run of power-gated samples — samples where
/// the drain was suppressed by the transmit power gate. Times are
/// absolute TDB `et` seconds past J2000; a single-sample run has
/// `start_et_s == end_et_s`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TransmitGateEvent {
    /// Event start, absolute TDB `et` seconds past J2000.
    pub start_et_s: f64,
    /// Event end, absolute TDB `et` seconds past J2000.
    pub end_et_s: f64,
}

impl TransmitGateEvent {
    /// Collapse per-sample gate flags into grid-quantized maximal runs:
    /// each run of consecutive `true` flags over samples `i..j`
    /// (inclusive) yields one event with `start_et_s = times_s[i]` and
    /// `end_et_s = times_s[j]` (a single-sample run has
    /// `start_et_s == end_et_s`).
    ///
    /// Deterministic and allocation-light (one output `Vec`); never
    /// panics — when the slice lengths differ the scan truncates to the
    /// shorter one (producers guarantee equal lengths; the truncation is
    /// a defensive convention, not a supported input shape).
    pub fn from_flags(times_s: &[f64], transmit_gated: &[bool]) -> Vec<Self> {
        let n = usize::min(times_s.len(), transmit_gated.len());
        let mut events = Vec::new();
        let mut run_start: Option<usize> = None;
        for i in 0..n {
            match (transmit_gated[i], run_start) {
                (true, None) => run_start = Some(i),
                (false, Some(start)) => {
                    events.push(Self {
                        start_et_s: times_s[start],
                        end_et_s: times_s[i - 1],
                    });
                    run_start = None;
                }
                _ => {}
            }
        }
        if let Some(start) = run_start {
            events.push(Self {
                start_et_s: times_s[start],
                end_et_s: times_s[n - 1],
            });
        }
        events
    }
}

/// Direction of the simulated flow a [`CommsTelemetry`] run describes
/// (N1) — the FILL-CHANNEL SEMANTICS depend on it. Defined here, not
/// reused from the comms domain, because analysis never imports from
/// comms (the frozen layering rule).
///
/// - [`Downlink`](Self::Downlink) (the C6 semantics, the default):
///   `recorder_fill_bits` watches the SOURCE recorder; downlinked bits
///   LEAVE it, so `fill = fill0 + generated - downlinked - dropped`
///   holds (up to producer rounding).
/// - [`Uplink`](Self::Uplink) (the N1 ground-to-space mapping):
///   `recorder_fill_bits` watches the DESTINATION store; delivered bits
///   ENTER it, so `fill = fill0 + downlinked` holds EXACTLY instead.
///   The ground-queue backlog is NOT carried as a channel — recover it
///   as `generated - downlinked - dropped`.
///
/// A metric that hard-codes one direction's fill semantics MUST gate on
/// this field (see
/// [`data_latency_series`](crate::analysis::comms::metrics::data_latency_series))
/// rather than silently mis-computing on the other direction. N4's
/// dedicated network surface supersedes this marker.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FlowDirection {
    /// Space-to-ground drain: `recorder_fill_bits` is the source
    /// recorder (the C6 FIFO-drain semantics).
    #[default]
    Downlink,
    /// Ground-to-space fill: `recorder_fill_bits` is the destination
    /// store (the N1 uplink mapping).
    Uplink,
}

/// Structure-of-arrays comms data-flow telemetry (frozen C6 field set
/// plus the OPTIONAL C7 power group and the N1 `direction` marker:
/// other packages compile against these exact fields).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CommsTelemetry {
    /// Sample times, absolute TDB `et` seconds past J2000 (strictly
    /// increasing).
    pub times_s: Vec<f64>,
    /// Recorder capacity, bits (scalar run-context field).
    pub capacity_bits: f64,
    /// Direction of the simulated flow (scalar run-context field): fixes
    /// the fill-channel semantics — see [`FlowDirection`].
    pub direction: FlowDirection,
    /// Recorder fill at each sample, bits (within `[0, capacity_bits]`).
    pub recorder_fill_bits: Vec<f64>,
    /// Generation rate at each sample, bit/s.
    pub generation_rate_bps: Vec<f64>,
    /// Downlink (drain) rate at each sample, bit/s.
    pub downlink_rate_bps: Vec<f64>,
    /// Link margin at each sample, dB (FROZEN sign:
    /// `margin_db = achieved - required`).
    pub margin_db: Vec<f64>,
    /// Drain-gate flag at each sample: whether the sample lies inside an
    /// RF-feasible contact window, grid-quantized (window MEMBERSHIP on
    /// the producer's refined windows — elevation mask AND link closure
    /// AND any extra constraints; for relay sources the per-leg window
    /// intersection). NOT the bare pointwise
    /// `margin_db >= closure_threshold_db` test: a sample below the
    /// elevation mask can carry a large margin with the flag false, and
    /// inside an intersected relay window the composed margin can sit
    /// below the threshold with the flag true. When the producing run
    /// carries a C8 contact schedule, this channel is the composed
    /// drain-eligibility gate (scheduled AND RF-closed) rather than raw
    /// RF closure — see the producer docs in
    /// `comms/simulation/service.rs`.
    pub link_closed: Vec<bool>,
    /// Running total of generated volume, bits (non-decreasing).
    pub cumulative_generated_bits: Vec<f64>,
    /// Running total of downlinked volume, bits (non-decreasing).
    pub cumulative_downlinked_bits: Vec<f64>,
    /// Running total of dropped (overflow) volume, bits (non-decreasing).
    pub cumulative_dropped_bits: Vec<f64>,
    /// OPTIONAL C7 power group: battery energy at each sample, Wh (empty
    /// means absent — the run had no power subsystem).
    ///
    /// P7 TIER CAVEAT: on the `Electrical` fidelity tier (discriminator:
    /// `soc` is non-empty) this channel is `soc * capacity_wh` with the
    /// LEGACY `BatterySpec::capacity_wh()` scale, which is deliberately
    /// NOT cross-validated against the electrical pack's coulomb scale —
    /// it is a DISPLAY-SCALE rescaling of the SoC, energy-consistent
    /// with the pack's actual drain only when the user sizes
    /// `capacity_wh` to match the pack. Electrical-tier energy
    /// accounting must use `soc` plus the pack parameters, never
    /// `battery_wh` deltas (see
    /// `power/simulation/transmit.rs::ElectricalModel`).
    pub battery_wh: Vec<f64>,
    /// OPTIONAL C7 power group: solar input at each sample, W (empty
    /// means absent).
    ///
    /// P7 TIER-DEPENDENT SEMANTICS (discriminator: `soc` non-empty means
    /// the producing run used the `Electrical` fidelity tier):
    /// - `EnergyBalance` tier (`soc` empty): the CONVERTED array
    ///   electrical input, W — the bit-frozen C7 series `irradiance *
    ///   area * cell_efficiency * incidence * shadow_fraction`;
    /// - `Electrical` tier (`soc` non-empty): the INCIDENT-on-array
    ///   power, W — `irradiance * effective_area * shadow_fraction`,
    ///   with NO cell-efficiency factor (the conversion happens inside
    ///   the per-step EPS solve). Do NOT compare this directly against
    ///   `load_w` on electrical-tier runs: it overstates convertible
    ///   power by the reciprocal of the cell efficiency.
    pub solar_input_w: Vec<f64>,
    /// OPTIONAL C7 power group: total electrical load at each sample, W
    /// (empty means absent).
    pub load_w: Vec<f64>,
    /// OPTIONAL C7 power group: whether the transmit gate BLOCKED the
    /// drain at each sample (empty means absent).
    pub transmit_gated: Vec<bool>,
    /// OPTIONAL C7 power group: grid-quantized maximal runs of
    /// power-gated samples (empty means absent or no gating occurred).
    pub transmit_gate_events: Vec<TransmitGateEvent>,
    /// OPTIONAL P7 electrical channel: state of charge at each sample,
    /// dimensionless in `[0, 1]` over FULL capacity (empty means
    /// absent). Frozen convention: `battery_wh = soc * capacity_wh` —
    /// producers guarantee that identity; like the conservation
    /// identity, `validate()` deliberately does NOT cross-check it.
    /// Populated only by `Electrical`-tier producers; `EnergyBalance`-
    /// tier and power-less runs leave it empty.
    pub soc: Vec<f64>,
    /// OPTIONAL P7 electrical channel: bus voltage at each sample, V
    /// (finite, at least `0.0`; empty means absent). Populated only by
    /// `Electrical`-tier producers; `EnergyBalance`-tier and power-less
    /// runs leave it empty.
    pub bus_v: Vec<f64>,
}

impl CommsTelemetry {
    /// Check internal consistency (lengths, monotonic times, finite and
    /// bounded values).
    ///
    /// Enforced invariants:
    /// - `times_s` is non-empty with every entry finite, strictly
    ///   increasing;
    /// - `capacity_bits` is finite and strictly positive;
    /// - every C6 channel (including `link_closed`) has exactly
    ///   `times_s.len()` entries — only the C7 power group is optional
    ///   (its validation rules land with package c7-sim-service-power);
    /// - `recorder_fill_bits` entries are finite and within
    ///   `[0, capacity_bits]`;
    /// - `generation_rate_bps` and `downlink_rate_bps` entries are finite
    ///   and at least `0.0`;
    /// - `margin_db` entries are finite (series margins are finite by
    ///   construction: producers record the finite achieved-minus-required
    ///   value, never a `-inf` fail-safe sentinel);
    /// - the three cumulative channels have finite, non-negative,
    ///   non-decreasing entries.
    ///
    /// OPTIONAL C7 POWER GROUP (empty-`Vec`-means-absent — the
    /// `AdcsTelemetryView` convention; this amends the C6 statement that
    /// every channel is required; P7 AMENDMENT: the group now spans
    /// SEVEN fields): the group counts as PRESENT when ANY of
    /// `battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`,
    /// `transmit_gate_events`, `soc`, or `bus_v` is non-empty. When
    /// absent nothing more is checked. When present:
    /// - `battery_wh`, `solar_input_w`, `load_w`, and `transmit_gated`
    ///   must EACH have exactly `times_s.len()` entries;
    /// - `battery_wh`, `solar_input_w`, and `load_w` entries must be
    ///   finite and at least `0.0`;
    /// - P7 electrical channels: `soc` must be EITHER empty OR have
    ///   exactly `times_s.len()` entries, each finite and within
    ///   `[0, 1]`; `bus_v` must be EITHER empty OR have exactly
    ///   `times_s.len()` entries, each finite and at least `0.0`. The
    ///   two are INDEPENDENTLY optional within a present group — a
    ///   producer may fill one without the other (the P7 comms service
    ///   fills both; the independent rule is forward-compatible);
    /// - every `transmit_gate_events` entry must have finite
    ///   `start_et_s`/`end_et_s` with `start_et_s <= end_et_s`, lie
    ///   within the sampled span (`start_et_s >= times_s[0]` and
    ///   `end_et_s <= times_s[n - 1]`), and the events must be disjoint
    ///   and ordered (`events[k].start_et_s` strictly above
    ///   `events[k - 1].end_et_s`).
    ///
    /// Deliberately NOT enforced: the conservation identity
    /// `fill = fill0 + generated - downlinked - dropped`, and the P7
    /// state-of-charge identity `battery_wh = soc * capacity_wh`. Those
    /// are producer invariants tested at the simulation level, not
    /// shape invariants of the telemetry contract.
    pub fn validate(&self) -> LeibnizResult<()> {
        let n = self.times_s.len();
        if n == 0 {
            return Err(LeibnizError::validation(
                "CommsTelemetry: times_s must be non-empty",
            ));
        }
        for (i, &t) in self.times_s.iter().enumerate() {
            if !t.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "CommsTelemetry: times_s[{i}] = {t} must be finite",
                )));
            }
            if i > 0 && t <= self.times_s[i - 1] {
                return Err(LeibnizError::validation(format!(
                    "CommsTelemetry: times_s must be strictly increasing \
                     (times_s[{i}] = {t} <= times_s[{}] = {})",
                    i - 1,
                    self.times_s[i - 1],
                )));
            }
        }

        if !(self.capacity_bits.is_finite() && self.capacity_bits > 0.0) {
            return Err(LeibnizError::validation(format!(
                "CommsTelemetry: capacity_bits = {} must be finite and > 0",
                self.capacity_bits,
            )));
        }

        // Every channel is required and parallel to times_s.
        check_channel_len("recorder_fill_bits", self.recorder_fill_bits.len(), n)?;
        check_channel_len("generation_rate_bps", self.generation_rate_bps.len(), n)?;
        check_channel_len("downlink_rate_bps", self.downlink_rate_bps.len(), n)?;
        check_channel_len("margin_db", self.margin_db.len(), n)?;
        check_channel_len("link_closed", self.link_closed.len(), n)?;
        check_channel_len(
            "cumulative_generated_bits",
            self.cumulative_generated_bits.len(),
            n,
        )?;
        check_channel_len(
            "cumulative_downlinked_bits",
            self.cumulative_downlinked_bits.len(),
            n,
        )?;
        check_channel_len(
            "cumulative_dropped_bits",
            self.cumulative_dropped_bits.len(),
            n,
        )?;

        check_bounded_channel(
            "recorder_fill_bits",
            &self.recorder_fill_bits,
            Some(self.capacity_bits),
        )?;
        check_bounded_channel("generation_rate_bps", &self.generation_rate_bps, None)?;
        check_bounded_channel("downlink_rate_bps", &self.downlink_rate_bps, None)?;
        check_finite_channel("margin_db", &self.margin_db)?;
        check_cumulative_channel("cumulative_generated_bits", &self.cumulative_generated_bits)?;
        check_cumulative_channel(
            "cumulative_downlinked_bits",
            &self.cumulative_downlinked_bits,
        )?;
        check_cumulative_channel("cumulative_dropped_bits", &self.cumulative_dropped_bits)?;

        // OPTIONAL C7 power group (empty-Vec-means-absent): present when
        // ANY of the seven power fields (the five C7 fields plus the P7
        // electrical channels `soc` and `bus_v`) is non-empty.
        let power_present = !self.battery_wh.is_empty()
            || !self.solar_input_w.is_empty()
            || !self.load_w.is_empty()
            || !self.transmit_gated.is_empty()
            || !self.transmit_gate_events.is_empty()
            || !self.soc.is_empty()
            || !self.bus_v.is_empty();
        if power_present {
            check_channel_len("battery_wh", self.battery_wh.len(), n)?;
            check_channel_len("solar_input_w", self.solar_input_w.len(), n)?;
            check_channel_len("load_w", self.load_w.len(), n)?;
            check_channel_len("transmit_gated", self.transmit_gated.len(), n)?;

            check_bounded_channel("battery_wh", &self.battery_wh, None)?;
            check_bounded_channel("solar_input_w", &self.solar_input_w, None)?;
            check_bounded_channel("load_w", &self.load_w, None)?;

            // P7 electrical channels: independently optional within a
            // present group (empty OR exactly n entries each).
            if !self.soc.is_empty() {
                check_channel_len("soc", self.soc.len(), n)?;
                check_bounded_channel("soc", &self.soc, Some(1.0))?;
            }
            if !self.bus_v.is_empty() {
                check_channel_len("bus_v", self.bus_v.len(), n)?;
                check_bounded_channel("bus_v", &self.bus_v, None)?;
            }

            let span_start = self.times_s[0];
            let span_end = self.times_s[n - 1];
            for (k, event) in self.transmit_gate_events.iter().enumerate() {
                if !(event.start_et_s.is_finite() && event.end_et_s.is_finite()) {
                    return Err(LeibnizError::validation(format!(
                        "CommsTelemetry: transmit_gate_events[{k}] = [{}, {}] must have \
                         finite start_et_s and end_et_s",
                        event.start_et_s, event.end_et_s,
                    )));
                }
                if event.start_et_s > event.end_et_s {
                    return Err(LeibnizError::validation(format!(
                        "CommsTelemetry: transmit_gate_events[{k}] start_et_s = {} must be \
                         <= end_et_s = {}",
                        event.start_et_s, event.end_et_s,
                    )));
                }
                if event.start_et_s < span_start || event.end_et_s > span_end {
                    return Err(LeibnizError::validation(format!(
                        "CommsTelemetry: transmit_gate_events[{k}] = [{}, {}] must lie \
                         within the sampled span [{span_start}, {span_end}]",
                        event.start_et_s, event.end_et_s,
                    )));
                }
                if k > 0 {
                    let previous_end = self.transmit_gate_events[k - 1].end_et_s;
                    if event.start_et_s <= previous_end {
                        return Err(LeibnizError::validation(format!(
                            "CommsTelemetry: transmit_gate_events must be disjoint and \
                             ordered (transmit_gate_events[{k}].start_et_s = {} <= \
                             transmit_gate_events[{}].end_et_s = {previous_end})",
                            event.start_et_s,
                            k - 1,
                        )));
                    }
                }
            }
        }

        Ok(())
    }

    /// Number of samples in the telemetry.
    pub fn len(&self) -> usize {
        self.times_s.len()
    }

    /// Whether the telemetry holds no samples.
    pub fn is_empty(&self) -> bool {
        self.times_s.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fully consistent 5-sample view (dyadic values, exact in f64).
    fn consistent_view() -> CommsTelemetry {
        CommsTelemetry {
            times_s: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            capacity_bits: 1024.0,
            direction: FlowDirection::Downlink,
            recorder_fill_bits: vec![0.0, 128.0, 256.0, 128.0, 0.0],
            generation_rate_bps: vec![128.0, 128.0, 0.0, 0.0, 0.0],
            downlink_rate_bps: vec![0.0, 0.0, 128.0, 128.0, 0.0],
            margin_db: vec![3.0, 3.0, 3.0, 3.0, 3.0],
            link_closed: vec![false, false, true, true, true],
            cumulative_generated_bits: vec![0.0, 128.0, 256.0, 256.0, 256.0],
            cumulative_downlinked_bits: vec![0.0, 0.0, 0.0, 128.0, 256.0],
            cumulative_dropped_bits: vec![0.0; 5],
            battery_wh: Vec::new(),
            solar_input_w: Vec::new(),
            load_w: Vec::new(),
            transmit_gated: Vec::new(),
            transmit_gate_events: Vec::new(),
            soc: Vec::new(),
            bus_v: Vec::new(),
        }
    }

    /// Assert `view` fails validation with a message containing every
    /// needle (plus the mandatory `CommsTelemetry:` prefix).
    fn expect_rejection(view: &CommsTelemetry, needles: &[&str]) {
        let err = view.validate().expect_err("view must be rejected");
        let message = err.to_string();
        assert!(
            message.contains("CommsTelemetry:"),
            "message {message:?} must carry the CommsTelemetry: prefix",
        );
        for needle in needles {
            assert!(
                message.contains(needle),
                "message {message:?} must contain {needle:?}",
            );
        }
    }

    #[test]
    fn validate_happy_path() {
        let view = consistent_view();
        view.validate().expect("consistent view must validate");
        // len and is_empty agree: 5 samples, so not empty.
        assert_eq!(view.len(), 5);
        assert!(!view.is_empty());
        assert!(CommsTelemetry::default().is_empty());
        assert_eq!(CommsTelemetry::default().len(), 0);
    }

    #[test]
    fn validate_rejections_name_the_channel() {
        // (1) times_s rules.
        let mut v = consistent_view();
        v.times_s = vec![];
        expect_rejection(&v, &["times_s", "non-empty"]);

        let mut v = consistent_view();
        v.times_s[2] = f64::NAN;
        expect_rejection(&v, &["times_s[2]", "finite"]);

        let mut v = consistent_view();
        v.times_s[2] = v.times_s[1]; // repeated time
        expect_rejection(&v, &["times_s", "strictly increasing"]);

        // (2) capacity rules.
        let mut v = consistent_view();
        v.capacity_bits = 0.0;
        expect_rejection(&v, &["capacity_bits", "> 0"]);

        let mut v = consistent_view();
        v.capacity_bits = f64::NAN;
        expect_rejection(&v, &["capacity_bits"]);

        // (3) every channel must be parallel to times_s, link_closed
        // included.
        let channel_truncations: Vec<(&str, fn(&mut CommsTelemetry))> = vec![
            ("recorder_fill_bits", |v| {
                v.recorder_fill_bits.pop();
            }),
            ("generation_rate_bps", |v| {
                v.generation_rate_bps.pop();
            }),
            ("downlink_rate_bps", |v| {
                v.downlink_rate_bps.pop();
            }),
            ("margin_db", |v| {
                v.margin_db.pop();
            }),
            ("link_closed", |v| {
                v.link_closed.pop();
            }),
            ("cumulative_generated_bits", |v| {
                v.cumulative_generated_bits.pop();
            }),
            ("cumulative_downlinked_bits", |v| {
                v.cumulative_downlinked_bits.pop();
            }),
            ("cumulative_dropped_bits", |v| {
                v.cumulative_dropped_bits.pop();
            }),
        ];
        for (name, truncate) in channel_truncations {
            let mut v = consistent_view();
            truncate(&mut v);
            expect_rejection(&v, &[name, "entries", "expected 5"]);
        }

        // (4) recorder fill bounds.
        let mut v = consistent_view();
        v.recorder_fill_bits[1] = -1.0;
        expect_rejection(&v, &["recorder_fill_bits[1]", "within [0, 1024]"]);

        let mut v = consistent_view();
        v.recorder_fill_bits[1] = 2048.0; // above capacity
        expect_rejection(&v, &["recorder_fill_bits[1]", "within [0, 1024]"]);

        let mut v = consistent_view();
        v.recorder_fill_bits[1] = f64::NAN;
        expect_rejection(&v, &["recorder_fill_bits[1]", "finite"]);

        // (5) rate channels non-negative.
        let mut v = consistent_view();
        v.generation_rate_bps[0] = -1.0;
        expect_rejection(&v, &["generation_rate_bps[0]", ">= 0"]);

        let mut v = consistent_view();
        v.downlink_rate_bps[0] = -1.0;
        expect_rejection(&v, &["downlink_rate_bps[0]", ">= 0"]);

        // (6) margin finite (NaN and infinity both rejected).
        let mut v = consistent_view();
        v.margin_db[3] = f64::NAN;
        expect_rejection(&v, &["margin_db[3]", "finite"]);

        let mut v = consistent_view();
        v.margin_db[3] = f64::INFINITY;
        expect_rejection(&v, &["margin_db[3]", "finite"]);

        // (7) cumulative channels: non-negative and non-decreasing.
        let mut v = consistent_view();
        v.cumulative_generated_bits[0] = -1.0;
        expect_rejection(&v, &["cumulative_generated_bits[0]", ">= 0"]);

        let mut v = consistent_view();
        v.cumulative_generated_bits[2] = 64.0; // below [1] = 128
        expect_rejection(&v, &["cumulative_generated_bits", "non-decreasing"]);

        let mut v = consistent_view();
        v.cumulative_downlinked_bits[4] = 64.0; // below [3] = 128
        expect_rejection(&v, &["cumulative_downlinked_bits", "non-decreasing"]);

        let mut v = consistent_view();
        v.cumulative_dropped_bits[0] = 32.0; // above [1] = 0
        expect_rejection(&v, &["cumulative_dropped_bits", "non-decreasing"]);
    }

    #[test]
    fn default_view_rejects() {
        // Guards the Default derive against silent misuse: an all-empty
        // default view must not validate.
        expect_rejection(&CommsTelemetry::default(), &["times_s", "non-empty"]);
    }

    // ------------------------------------------------------------------
    // C7 power group: TransmitGateEvent::from_flags + validation rules.
    // ------------------------------------------------------------------

    /// A consistent view with a fully populated power group (dyadic
    /// values): gated at samples 2 and 4, so `from_flags` yields the two
    /// single-sample events `[2, 2]` and `[4, 4]`.
    fn powered_view() -> CommsTelemetry {
        let mut view = consistent_view();
        view.battery_wh = vec![100.0, 99.0, 98.0, 97.5, 97.5];
        view.solar_input_w = vec![0.0, 0.0, 300.0, 300.0, 300.0];
        view.load_w = vec![50.0, 50.0, 120.0, 120.0, 50.0];
        view.transmit_gated = vec![false, false, true, false, true];
        view.transmit_gate_events =
            TransmitGateEvent::from_flags(&view.times_s, &view.transmit_gated);
        view
    }

    /// `from_flags` oracles: no true flags gives empty; runs at the
    /// start, middle, and end map to exact sample-time intervals; a
    /// single-sample run has `start_et_s == end_et_s`; adjacent runs
    /// separated by exactly one false sample stay disjoint; mismatched
    /// lengths truncate to the shorter slice without panicking.
    #[test]
    fn from_flags_oracles() {
        let times: Vec<f64> = (0..8).map(|i| 10.0 + 2.0 * f64::from(i)).collect();

        // No true flags (and fully empty inputs) give no events.
        assert!(TransmitGateEvent::from_flags(&times, &[false; 8]).is_empty());
        assert!(TransmitGateEvent::from_flags(&[], &[]).is_empty());

        // Run at the start: samples 0..=1 -> [10, 12].
        let start_run = [true, true, false, false, false, false, false, false];
        assert_eq!(
            TransmitGateEvent::from_flags(&times, &start_run),
            vec![TransmitGateEvent {
                start_et_s: 10.0,
                end_et_s: 12.0,
            }],
        );

        // Run at the end: samples 6..=7 -> [22, 24].
        let end_run = [false, false, false, false, false, false, true, true];
        assert_eq!(
            TransmitGateEvent::from_flags(&times, &end_run),
            vec![TransmitGateEvent {
                start_et_s: 22.0,
                end_et_s: 24.0,
            }],
        );

        // Middle run plus two single-sample runs separated by exactly one
        // false sample: three disjoint events, single-sample runs with
        // start == end.
        let mixed = [false, true, true, true, false, true, false, true];
        let events = TransmitGateEvent::from_flags(&times, &mixed);
        assert_eq!(
            events,
            vec![
                TransmitGateEvent {
                    start_et_s: 12.0,
                    end_et_s: 16.0,
                },
                TransmitGateEvent {
                    start_et_s: 20.0,
                    end_et_s: 20.0,
                },
                TransmitGateEvent {
                    start_et_s: 24.0,
                    end_et_s: 24.0,
                },
            ],
        );
        for pair in events.windows(2) {
            assert!(
                pair[1].start_et_s > pair[0].end_et_s,
                "adjacent runs must stay disjoint"
            );
        }

        // All-true flags collapse into one whole-span event.
        assert_eq!(
            TransmitGateEvent::from_flags(&times, &[true; 8]),
            vec![TransmitGateEvent {
                start_et_s: 10.0,
                end_et_s: 24.0,
            }],
        );

        // Length mismatch truncates to the shorter slice (both ways).
        assert_eq!(
            TransmitGateEvent::from_flags(&times[..3], &[true; 8]),
            vec![TransmitGateEvent {
                start_et_s: 10.0,
                end_et_s: 14.0,
            }],
        );
        assert_eq!(
            TransmitGateEvent::from_flags(&times, &[true, true]),
            vec![TransmitGateEvent {
                start_et_s: 10.0,
                end_et_s: 12.0,
            }],
        );
    }

    /// The optional power group validates when fully populated and
    /// consistent, and the all-empty group (a pure C6 view) still
    /// validates — the empty-Vec-means-absent regression.
    #[test]
    fn power_group_happy_path_and_absent_group_regression() {
        powered_view()
            .validate()
            .expect("fully populated power group must validate");
        // Pure C6 view (all five power fields empty): still valid.
        consistent_view()
            .validate()
            .expect("the all-empty power group must keep validating");
    }

    /// Every power-group validation rule rejects with a message naming
    /// the channel (and index where applicable).
    #[test]
    fn power_group_rejections_name_the_channel() {
        // (1) Each per-sample power channel truncated by one entry.
        let channel_truncations: Vec<(&str, fn(&mut CommsTelemetry))> = vec![
            ("battery_wh", |v| {
                v.battery_wh.pop();
            }),
            ("solar_input_w", |v| {
                v.solar_input_w.pop();
            }),
            ("load_w", |v| {
                v.load_w.pop();
            }),
            ("transmit_gated", |v| {
                v.transmit_gated.pop();
            }),
        ];
        for (name, truncate) in channel_truncations {
            let mut v = powered_view();
            truncate(&mut v);
            expect_rejection(&v, &[name, "entries", "expected 5"]);
        }

        // (2) Negative entries reject naming channel and index.
        let mut v = powered_view();
        v.battery_wh[1] = -1.0;
        expect_rejection(&v, &["battery_wh[1]", ">= 0"]);

        let mut v = powered_view();
        v.solar_input_w[3] = -0.5;
        expect_rejection(&v, &["solar_input_w[3]", ">= 0"]);

        let mut v = powered_view();
        v.load_w[0] = -10.0;
        expect_rejection(&v, &["load_w[0]", ">= 0"]);

        // Non-finite entries reject too.
        let mut v = powered_view();
        v.battery_wh[2] = f64::NAN;
        expect_rejection(&v, &["battery_wh[2]", "finite"]);

        // (3) Event rules. Non-finite start/end.
        let mut v = powered_view();
        v.transmit_gate_events[0].start_et_s = f64::NAN;
        expect_rejection(&v, &["transmit_gate_events[0]", "finite"]);

        let mut v = powered_view();
        v.transmit_gate_events[1].end_et_s = f64::INFINITY;
        expect_rejection(&v, &["transmit_gate_events[1]", "finite"]);

        // Inverted event (start above end).
        let mut v = powered_view();
        v.transmit_gate_events[0] = TransmitGateEvent {
            start_et_s: 3.0,
            end_et_s: 2.0,
        };
        expect_rejection(&v, &["transmit_gate_events[0]", "<= end_et_s"]);

        // Outside the sampled span (both sides).
        let mut v = powered_view();
        v.transmit_gate_events[0].start_et_s = -1.0;
        expect_rejection(&v, &["transmit_gate_events[0]", "sampled span"]);

        let mut v = powered_view();
        v.transmit_gate_events[1] = TransmitGateEvent {
            start_et_s: 4.0,
            end_et_s: 5.0,
        };
        expect_rejection(&v, &["transmit_gate_events[1]", "sampled span"]);

        // Out of order (swapped events).
        let mut v = powered_view();
        v.transmit_gate_events.swap(0, 1);
        expect_rejection(&v, &["transmit_gate_events", "disjoint and ordered"]);

        // Overlapping / touching events: the second must start STRICTLY
        // above the first's end.
        let mut v = powered_view();
        v.transmit_gate_events = vec![
            TransmitGateEvent {
                start_et_s: 1.0,
                end_et_s: 2.0,
            },
            TransmitGateEvent {
                start_et_s: 2.0,
                end_et_s: 3.0,
            },
        ];
        expect_rejection(&v, &["transmit_gate_events", "disjoint and ordered"]);

        // (4) Group presence rule: events alone (all per-sample power
        // channels empty) flip the group to present, so the empty
        // channels reject naming the first one checked.
        let mut v = consistent_view();
        v.transmit_gate_events = vec![TransmitGateEvent {
            start_et_s: 1.0,
            end_et_s: 2.0,
        }];
        expect_rejection(&v, &["battery_wh", "expected 5"]);
    }

    // ------------------------------------------------------------------
    // P7 electrical channels: soc + bus_v validation rules.
    // ------------------------------------------------------------------

    /// A present power group accepts the P7 electrical channels when
    /// they carry n in-bounds entries, and equally when BOTH are empty
    /// (they are independently optional within a present group — a
    /// producer may also fill just one, the forward-compatible rule).
    #[test]
    fn p7_electrical_channels_accepted_with_power_group() {
        // Full power group plus both electrical channels populated.
        let mut v = powered_view();
        v.soc = vec![1.0, 0.99, 0.5, 0.25, 0.0];
        v.bus_v = vec![28.0, 27.5, 27.0, 26.5, 0.0];
        v.validate()
            .expect("power group with populated soc and bus_v must validate");

        // Same power group with both electrical channels empty.
        powered_view()
            .validate()
            .expect("power group with empty soc and bus_v must validate");

        // Independently optional: one filled, the other empty.
        let mut v = powered_view();
        v.soc = vec![1.0, 0.9, 0.8, 0.7, 0.6];
        v.validate()
            .expect("power group with soc alone must validate");

        let mut v = powered_view();
        v.bus_v = vec![28.0; 5];
        v.validate()
            .expect("power group with bus_v alone must validate");
    }

    /// Every P7 electrical-channel rule rejects with a message naming
    /// the channel (and counts or bound where applicable).
    #[test]
    fn p7_electrical_channel_rejections() {
        // soc wrong length: names soc and both counts.
        let mut v = powered_view();
        v.soc = vec![1.0, 0.9, 0.8, 0.7];
        expect_rejection(&v, &["soc", "4 entries", "expected 5"]);

        // soc out of [0, 1] (above).
        let mut v = powered_view();
        v.soc = vec![1.0, 0.9, 1.5, 0.7, 0.6];
        expect_rejection(&v, &["soc[2]", "within [0, 1]"]);

        // soc NaN.
        let mut v = powered_view();
        v.soc = vec![1.0, f64::NAN, 0.8, 0.7, 0.6];
        expect_rejection(&v, &["soc[1]", "finite"]);

        // bus_v wrong length.
        let mut v = powered_view();
        v.bus_v = vec![28.0; 6];
        expect_rejection(&v, &["bus_v", "6 entries", "expected 5"]);

        // bus_v negative entry.
        let mut v = powered_view();
        v.bus_v = vec![28.0, 28.0, -1.0, 28.0, 28.0];
        expect_rejection(&v, &["bus_v[2]", ">= 0"]);

        // bus_v non-finite entry.
        let mut v = powered_view();
        v.bus_v = vec![28.0, 28.0, 28.0, f64::INFINITY, 28.0];
        expect_rejection(&v, &["bus_v[3]", "finite"]);
    }

    /// A non-empty P7 electrical channel ALONE marks the power group
    /// present, so the four core channels (battery_wh first) reject as
    /// missing — soc/bus_v joined the presence disjunction.
    #[test]
    fn p7_electrical_channel_alone_marks_group_present() {
        let mut v = consistent_view();
        v.soc = vec![1.0, 0.9, 0.8, 0.7, 0.6];
        // battery_wh is the first core channel checked, so its
        // missing-channel message surfaces first.
        expect_rejection(&v, &["battery_wh", "0 entries", "expected 5"]);
    }
}
