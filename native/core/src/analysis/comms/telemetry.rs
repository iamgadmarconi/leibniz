//! `CommsTelemetry` (C6): the frozen structure-of-arrays contract for
//! comms data-flow runs (the comms domain fills it; analysis consumes).
//!
//! FROZEN: structure-of-arrays view of one comms data-flow simulation
//! run. Times are absolute TDB `et` seconds past J2000. Bit volumes are
//! `f64` (exact for integer counts up to 2^53). Rates are bit/s. The
//! margin sign is `margin_db = achieved - required`. Unlike
//! `AdcsTelemetryView` there are NO optional channels in v1: every
//! channel is required and parallel to `times_s`. The `pub` fields below
//! are the frozen C6 data contract consumed by the metrics in
//! [`crate::analysis::comms::metrics`] and by the simulate-comms
//! transport rows.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Check that a channel has exactly `expected` entries (no optional
/// channels exist in the v1 contract).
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

/// Structure-of-arrays comms data-flow telemetry (frozen C6 field set:
/// other packages compile against these exact fields).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CommsTelemetry {
    /// Sample times, absolute TDB `et` seconds past J2000 (strictly
    /// increasing).
    pub times_s: Vec<f64>,
    /// Recorder capacity, bits (scalar run-context field).
    pub capacity_bits: f64,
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
    /// below the threshold with the flag true.
    pub link_closed: Vec<bool>,
    /// Running total of generated volume, bits (non-decreasing).
    pub cumulative_generated_bits: Vec<f64>,
    /// Running total of downlinked volume, bits (non-decreasing).
    pub cumulative_downlinked_bits: Vec<f64>,
    /// Running total of dropped (overflow) volume, bits (non-decreasing).
    pub cumulative_dropped_bits: Vec<f64>,
}

impl CommsTelemetry {
    /// Check internal consistency (lengths, monotonic times, finite and
    /// bounded values).
    ///
    /// Enforced invariants:
    /// - `times_s` is non-empty with every entry finite, strictly
    ///   increasing;
    /// - `capacity_bits` is finite and strictly positive;
    /// - every channel (including `link_closed`) has exactly
    ///   `times_s.len()` entries — there are no optional channels in v1;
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
    /// Deliberately NOT enforced: the conservation identity
    /// `fill = fill0 + generated - downlinked - dropped`. That is a
    /// producer invariant tested at the data-flow simulation level, not a
    /// shape invariant of the telemetry contract.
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
            recorder_fill_bits: vec![0.0, 128.0, 256.0, 128.0, 0.0],
            generation_rate_bps: vec![128.0, 128.0, 0.0, 0.0, 0.0],
            downlink_rate_bps: vec![0.0, 0.0, 128.0, 128.0, 0.0],
            margin_db: vec![3.0, 3.0, 3.0, 3.0, 3.0],
            link_closed: vec![false, false, true, true, true],
            cumulative_generated_bits: vec![0.0, 128.0, 256.0, 256.0, 256.0],
            cumulative_downlinked_bits: vec![0.0, 0.0, 0.0, 128.0, 256.0],
            cumulative_dropped_bits: vec![0.0; 5],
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
}
