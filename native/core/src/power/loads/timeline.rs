//! P5 load-composition core: the closed [`LoadSource`] enum, per-source
//! named channels, and the composed [`LoadTimeline`].
//!
//! FROZEN channel names: `base`, `modes`, `comms:{transmitter}`,
//! `adcs_actuators`, `payload:{name}` — [`LoadSource::channel_name`] is
//! the single home. [`LoadSource`] is CLOSED: matches are exhaustive
//! with NO wildcard arm so new variants fail to compile until handled
//! everywhere.
//!
//! Units: power W, time TDB `et` seconds past J2000. March: ZOH on the
//! explicit [`MarchGrid`], decisions at step START, half-open
//! intervals. Layering: `power/` never imports `comms/` or
//! `dynamics/`; comms/adcs data only via the analysis contracts.
//! Fully deterministic — no RNG, bit-identical replay.

use super::{
    adcs::AdcsActuatorSource, comms_transmit::CommsTransmitSource, interval::MarchGrid,
    modes::ModeScheduleSpec, payload::PayloadDutySource,
};
use crate::{
    analysis::{LeibnizError, LeibnizResult},
    mission::attitude::validate_finite_non_negative,
};

/// One electrical load source (CLOSED enum — exhaustive matches, no
/// wildcard arms).
#[derive(Debug, Clone)]
pub enum LoadSource {
    /// Constant base bus load, W.
    Base { load_w: f64 },
    /// Mode-schedule load (per-mode W table plus windows).
    Modes(ModeScheduleSpec),
    /// Comms transmitter load over transmit intervals.
    CommsTransmit(CommsTransmitSource),
    /// ADCS actuator (wheel motor + MTQ coil) load from telemetry.
    AdcsActuators(AdcsActuatorSource),
    /// Payload duty-cycle load over duty windows.
    PayloadDuty(PayloadDutySource),
}

impl LoadSource {
    /// FROZEN channel names: `base`, `modes`, `comms:{transmitter}`,
    /// `adcs_actuators`, `payload:{name}` (single home).
    pub fn channel_name(&self) -> String {
        match self {
            LoadSource::Base { .. } => "base".to_string(),
            LoadSource::Modes(_) => "modes".to_string(),
            LoadSource::CommsTransmit(source) => format!("comms:{}", source.transmitter()),
            LoadSource::AdcsActuators(_) => "adcs_actuators".to_string(),
            LoadSource::PayloadDuty(source) => format!("payload:{}", source.name()),
        }
    }

    /// Evaluates this source's per-sample load (W) on `grid`.
    pub fn evaluate(&self, grid: &MarchGrid) -> LeibnizResult<Vec<f64>> {
        match self {
            LoadSource::Base { load_w } => evaluate_base(*load_w, grid),
            LoadSource::Modes(source) => source.evaluate(grid),
            LoadSource::CommsTransmit(source) => source.evaluate(grid),
            LoadSource::AdcsActuators(source) => source.evaluate(grid),
            LoadSource::PayloadDuty(source) => source.evaluate(grid),
        }
    }
}

/// Constant base-load evaluation (W) on `grid`: `load_w` must be
/// finite and at least `0.0`; the series repeats it at every sample.
fn evaluate_base(load_w: f64, grid: &MarchGrid) -> LeibnizResult<Vec<f64>> {
    validate_finite_non_negative(load_w, "base load_w")?;
    Ok(vec![load_w; grid.sample_count()])
}

/// One named per-sample load channel (W) on the shared grid.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadChannel {
    name: String,
    power_w: Vec<f64>,
}

impl LoadChannel {
    /// Channel name (FROZEN naming, see [`LoadSource::channel_name`]).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Per-sample channel load, W.
    pub fn power_w(&self) -> &[f64] {
        &self.power_w
    }
}

/// Composed load timeline: shared grid times, per-source channels, and
/// the per-sample total (W).
#[derive(Debug, Clone, PartialEq)]
pub struct LoadTimeline {
    times_s: Vec<f64>,
    channels: Vec<LoadChannel>,
    total_w: Vec<f64>,
}

impl LoadTimeline {
    /// Composes all `sources` onto `grid`: one channel per source plus
    /// the per-sample total (W). Deterministic, ZOH, decisions at step
    /// START.
    ///
    /// Sources are evaluated IN DECLARATION ORDER and each returned
    /// series is re-checked here (length == `sample_count`, every entry
    /// finite and at least `0.0`) as defense against a misbehaving
    /// source implementation. Duplicate channel names are rejected
    /// (mirroring the `LoadSpec` duplicate-transmitter rule).
    ///
    /// FROZEN summation order: `total_w[i]` is the plain left-to-right
    /// sum over channels in declaration order at sample `i` — the
    /// exactness contract behind the sum-equals-total invariant and
    /// bit-identical replay (same idiom as the P4 effective-area sum in
    /// `power/geometry/illumination.rs`). An empty source list is
    /// legal: no channels, total all zeros.
    pub fn compose(grid: &MarchGrid, sources: &[LoadSource]) -> LeibnizResult<Self> {
        let times_s = grid.times();
        let sample_count = grid.sample_count();

        let mut channels: Vec<LoadChannel> = Vec::with_capacity(sources.len());
        for source in sources {
            let name = source.channel_name();
            let power_w = source.evaluate(grid)?;
            if power_w.len() != sample_count {
                return Err(LeibnizError::validation(format!(
                    "load channel '{name}' must have {sample_count} samples, got {}",
                    power_w.len()
                )));
            }
            for (i, value) in power_w.iter().enumerate() {
                if !value.is_finite() || *value < 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "load channel '{name}' sample {i} must be finite and at least 0.0, \
                         got {value}"
                    )));
                }
            }
            if channels.iter().any(|channel| channel.name == name) {
                return Err(LeibnizError::validation(format!(
                    "duplicate load channel name '{name}'"
                )));
            }
            channels.push(LoadChannel { name, power_w });
        }

        // FROZEN: plain left-to-right sum over channels in declaration
        // order at every sample (bit-identical replay contract).
        let mut total_w = vec![0.0_f64; sample_count];
        for channel in &channels {
            for (total, value) in total_w.iter_mut().zip(&channel.power_w) {
                *total += *value;
            }
        }

        Ok(Self {
            times_s,
            channels,
            total_w,
        })
    }

    /// Grid times, TDB et seconds past J2000.
    pub fn times_s(&self) -> &[f64] {
        &self.times_s
    }

    /// Per-source channels (FROZEN names).
    pub fn channels(&self) -> &[LoadChannel] {
        &self.channels
    }

    /// Per-sample total load, W.
    pub fn total_w(&self) -> &[f64] {
        &self.total_w
    }

    /// Per-sample series of the named channel, or `None` when absent.
    pub fn channel(&self, name: &str) -> Option<&[f64]> {
        self.channels
            .iter()
            .find(|channel| channel.name == name)
            .map(|channel| channel.power_w.as_slice())
    }

    /// Validates internal consistency: non-empty finite strictly
    /// increasing times, every channel the same length with finite
    /// non-negative entries, and `total_w[i]` within `1e-12 *
    /// max(1.0, |total|)` of the left-to-right channel re-sum at every
    /// sample.
    pub fn validate(&self) -> LeibnizResult<()> {
        let n = self.times_s.len();
        if n == 0 {
            return Err(LeibnizError::validation(
                "LoadTimeline times_s must be non-empty",
            ));
        }
        for (i, time) in self.times_s.iter().enumerate() {
            if !time.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "LoadTimeline times_s[{i}] must be finite, got {time}"
                )));
            }
            if i > 0 && *time <= self.times_s[i - 1] {
                return Err(LeibnizError::validation(format!(
                    "LoadTimeline times_s must be strictly increasing: times_s[{i}] = {time} \
                     does not exceed times_s[{}] = {}",
                    i - 1,
                    self.times_s[i - 1]
                )));
            }
        }
        if self.total_w.len() != n {
            return Err(LeibnizError::validation(format!(
                "LoadTimeline total_w length {} must equal times_s length {n}",
                self.total_w.len()
            )));
        }
        for channel in &self.channels {
            if channel.power_w.len() != n {
                return Err(LeibnizError::validation(format!(
                    "LoadTimeline channel '{}' length {} must equal times_s length {n}",
                    channel.name,
                    channel.power_w.len()
                )));
            }
            for (i, value) in channel.power_w.iter().enumerate() {
                if !value.is_finite() || *value < 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "LoadTimeline channel '{}' sample {i} must be finite and at least 0.0, \
                         got {value}",
                        channel.name
                    )));
                }
            }
        }
        for i in 0..n {
            let total = self.total_w[i];
            if !total.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "LoadTimeline total_w[{i}] must be finite, got {total}"
                )));
            }
            // Left-to-right re-sum over channels in declaration order
            // (the frozen summation order used by compose).
            let mut resum = 0.0_f64;
            for channel in &self.channels {
                resum += channel.power_w[i];
            }
            if (total - resum).abs() > 1e-12 * total.abs().max(1.0) {
                return Err(LeibnizError::validation(format!(
                    "LoadTimeline total_w[{i}] = {total} does not match the channel re-sum \
                     {resum} within 1e-12 relative tolerance"
                )));
            }
        }
        Ok(())
    }
}
