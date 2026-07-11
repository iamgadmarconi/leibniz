//! Power telemetry contract (P6, owned by p6-analysis-telemetry).
//!
//! Layering (frozen convention 7): this file imports NOTHING from the
//! `power/` domain — `std` plus the crate error types only. The power
//! service RETURNS this telemetry; analysis only consumes it. Any
//! constant needed here is declared locally (the mirror of the
//! analysis-never-imports-domain rule from `analysis/comms`).
//!
//! Frozen conventions: power channels in W, SoC in [0,1] over FULL
//! capacity, battery current in A with positive = CHARGING, voltages
//! in V, epochs in TDB seconds past J2000 (et). The march is ZOH on an
//! explicit grid; shed decisions are evaluated at step START and
//! events are grid-quantized.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Check that a channel has exactly `expected` entries.
fn check_channel_len(name: &str, actual: usize, expected: usize) -> LeibnizResult<()> {
    if actual == expected {
        Ok(())
    } else {
        Err(LeibnizError::validation(format!(
            "PowerTelemetry: {name} has {actual} entries, expected {expected}",
        )))
    }
}

/// Check that every entry of a channel is finite.
fn check_finite_channel(name: &str, channel: &[f64]) -> LeibnizResult<()> {
    for (index, &value) in channel.iter().enumerate() {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "PowerTelemetry: {name}[{index}] = {value} must be finite",
            )));
        }
    }
    Ok(())
}

/// Check that every entry of a channel is finite and at least `0.0`,
/// and (when `max` is `Some`) at most `max`.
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
                "PowerTelemetry: {name}[{index}] = {value} must be finite and {bound}",
            )));
        }
    }
    Ok(())
}

/// One maximal contiguous load-shed interval, grid-quantized
/// (`[start_et_s, end_et_s]` in TDB seconds past J2000).
///
/// Both epochs are grid sample times (shed decisions are made at step
/// START on the explicit march grid, frozen convention 4); a
/// single-sample run has `start_et_s == end_et_s`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoadShedEvent {
    /// Interval start epoch (TDB seconds past J2000).
    pub start_et_s: f64,
    /// Interval end epoch (TDB seconds past J2000).
    pub end_et_s: f64,
}

impl LoadShedEvent {
    /// Collapse per-sample shed flags into maximal contiguous events
    /// (the `TransmitGateEvent::from_flags` idiom, mirrored VERBATIM):
    /// each run of consecutive `true` flags over samples `i..j`
    /// (inclusive) yields one event with `start_et_s = times_s[i]` and
    /// `end_et_s = times_s[j]` (a single-sample run has
    /// `start_et_s == end_et_s`); a run still open at the end of the
    /// scan closes at the last scanned sample time.
    ///
    /// Deterministic and allocation-light (one output `Vec`); never
    /// panics — when the slice lengths differ the scan truncates to the
    /// shorter one (producers guarantee equal lengths; the truncation
    /// is a defensive convention, not a supported input shape).
    pub fn from_flags(times_s: &[f64], shed: &[bool]) -> Vec<Self> {
        let n = usize::min(times_s.len(), shed.len());
        let mut events = Vec::new();
        let mut run_start: Option<usize> = None;
        for i in 0..n {
            match (shed[i], run_start) {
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

/// One named load channel: per-sample electrical power draw in W.
///
/// Channel names follow the FROZEN P5 naming home
/// `LoadSource::channel_name` in `power/loads` (`base`, `modes`,
/// `comms:{transmitter}`, `adcs_actuators`, `payload:{name}`) —
/// documented here, never re-derived (analysis never imports the
/// `power/` domain).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PowerLoadChannel {
    /// Channel name (unique within one telemetry set).
    pub name: String,
    /// Per-sample REQUESTED load power in W (ZOH over the march grid).
    pub power_w: Vec<f64>,
}

/// Structure-of-arrays power telemetry returned by the power march.
///
/// Field order is scaffold-FROZEN. Units: W / V / A / Wh conventions
/// per the power master plan; SoC in [0,1] over FULL capacity (frozen
/// convention 2); battery current in A, positive = CHARGING (frozen
/// convention 3); times in TDB seconds past J2000. Every per-step
/// channel is evaluated at step START on the explicit ZOH grid (frozen
/// convention 4).
///
/// SERVED vs REQUESTED loads: `load_p_w` is the SERVED total load (0
/// on shed steps in the Electrical tier), while `load_channels` carry
/// the REQUESTED per-source loads from the P5 `LoadTimeline` — so the
/// per-channel sum may exceed `load_p_w` on shed steps.
/// [`validate`](Self::validate) deliberately does NOT cross-check
/// them.
///
/// OPTIONAL ELECTRICAL GROUP: the four fields `battery_v`,
/// `battery_i_a`, `bus_v`, and `shunt_p_w` use the repo
/// empty-`Vec`-means-absent convention (the mirror of the
/// `CommsTelemetry` C7 power group). The EnergyBalance fidelity tier
/// leaves all four empty; the group counts as PRESENT iff ANY of the
/// four is non-empty, and then all four must be fully populated.
///
/// OPTIONAL P9 DEGRADATION GROUP: the three trailing fields
/// `array_degradation_factor`, `battery_capacity_factor`, and
/// `battery_fec` form a second empty-`Vec`-means-absent group
/// (Electrical tier with a degradation spec only); the group counts as
/// PRESENT iff ANY of the three is non-empty, and then all three must
/// be fully populated.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PowerTelemetry {
    /// Sample epochs (TDB seconds past J2000).
    pub times_s: Vec<f64>,
    /// Battery state of charge in [0,1] over FULL capacity.
    pub soc: Vec<f64>,
    /// Battery terminal voltage in V (OPTIONAL electrical group).
    pub battery_v: Vec<f64>,
    /// Battery current in A, positive = CHARGING (OPTIONAL electrical
    /// group; the only signed electrical channel).
    pub battery_i_a: Vec<f64>,
    /// Bus voltage in V (OPTIONAL electrical group).
    pub bus_v: Vec<f64>,
    /// Shunt-dissipated power in W (OPTIONAL electrical group).
    pub shunt_p_w: Vec<f64>,
    /// Delivered solar-array power in W.
    pub array_p_w: Vec<f64>,
    /// Solar power incident on the array in W (pre-conversion).
    pub solar_incident_w: Vec<f64>,
    /// Total SERVED load power in W (0 on shed steps in the Electrical
    /// tier).
    pub load_p_w: Vec<f64>,
    /// Per-source REQUESTED load channels (each `power_w` parallel to
    /// `times_s`; names per the frozen P5 `LoadSource::channel_name`
    /// home). Their sum may exceed `load_p_w` on shed steps.
    pub load_channels: Vec<PowerLoadChannel>,
    /// Visible-sun fraction nu in [0,1] (1 = fully lit, 0 = umbra),
    /// matching the `environment/eclipse` convention; a sample is in
    /// eclipse iff strictly below 1.0.
    pub shadow_fraction: Vec<f64>,
    /// Array incidence factor in [0,1].
    pub incidence: Vec<f64>,
    /// Per-sample load-shed flags (decision at step START, ZOH).
    pub shed: Vec<bool>,
    /// Maximal contiguous shed intervals, grid-quantized.
    pub shed_events: Vec<LoadShedEvent>,
    /// OPTIONAL P9 degradation group (empty-Vec-means-absent, the
    /// electrical-group convention of this file): per-sample solar
    /// array degradation factor — a dimensionless multiplicative
    /// factor in the half-open interval (0, 1], evaluated at step
    /// START.
    pub array_degradation_factor: Vec<f64>,
    /// OPTIONAL P9 degradation group (empty-Vec-means-absent):
    /// per-sample combined battery capacity factor — a dimensionless
    /// multiplicative factor in the half-open interval (0, 1],
    /// evaluated at step START.
    pub battery_capacity_factor: Vec<f64>,
    /// OPTIONAL P9 degradation group (empty-Vec-means-absent):
    /// per-sample accumulated full-equivalent-cycle count AT STEP
    /// START (`battery_fec[0]` is the configured `initial_fec`);
    /// non-decreasing by construction.
    pub battery_fec: Vec<f64>,
}

impl PowerTelemetry {
    /// Validate channel shape (length parity, monotonic times,
    /// finiteness, event ordering) before consumers index the arrays.
    ///
    /// Rules, in FROZEN order — every rejection is a
    /// `LeibnizError::validation` naming the offending field and bound:
    ///
    /// 1. `times_s` is non-empty, every entry finite, strictly
    ///    increasing.
    /// 2. Required channels `soc`, `array_p_w`, `solar_incident_w`,
    ///    `load_p_w`, `shadow_fraction`, `incidence` each have exactly
    ///    `times_s.len()` entries and are all-finite; `shed` has
    ///    `times_s.len()` entries. Ranges: `soc`, `shadow_fraction`,
    ///    `incidence` each within `[0.0, 1.0]`; `array_p_w`,
    ///    `solar_incident_w`, `load_p_w` each at least `0.0`.
    /// 3. OPTIONAL electrical group: if ANY of `battery_v`,
    ///    `battery_i_a`, `bus_v`, `shunt_p_w` is non-empty then ALL
    ///    FOUR must have `times_s.len()` entries and be all-finite (a
    ///    partial group is rejected naming the short channel);
    ///    `battery_v`, `bus_v`, `shunt_p_w` at least `0.0`;
    ///    `battery_i_a` may carry any sign (positive = CHARGING).
    /// 4. `load_channels`: each `name` non-empty; names unique (a
    ///    duplicate is rejected naming the name); each `power_w` has
    ///    `times_s.len()` entries, finite, at least `0.0`.
    /// 5. `shed_events`: each event has finite epochs with
    ///    `start_et_s <= end_et_s`, both within
    ///    `[times_s[0], times_s[n - 1]]`; events strictly ordered and
    ///    disjoint (`events[k].start_et_s` strictly above
    ///    `events[k - 1].end_et_s`) — the exact `TransmitGateEvent`
    ///    rule set of `CommsTelemetry::validate`, mirrored.
    /// 6. OPTIONAL P9 degradation group (mirrors rule 3 exactly): if
    ///    ANY of `array_degradation_factor`,
    ///    `battery_capacity_factor`, `battery_fec` is non-empty then
    ///    ALL THREE must have `times_s.len()` entries (a partial group
    ///    is rejected naming the short channel);
    ///    `array_degradation_factor` and `battery_capacity_factor`
    ///    each within `[0.0, 1.0]`; `battery_fec` finite and at least
    ///    `0.0`.
    ///
    /// Deliberately NOT enforced: `shed_events` are not cross-checked
    /// against the `shed` flags, and `load_channels` are not summed
    /// against `load_p_w` (the channels carry REQUESTED loads while
    /// `load_p_w` is the SERVED load, so they legitimately disagree on
    /// shed steps); `battery_fec` is not checked for monotone
    /// non-decrease, nor cross-checked for consistency with the `soc`
    /// channel. All are producer invariants tested at the power march
    /// level, not shape invariants of this contract.
    pub fn validate(&self) -> LeibnizResult<()> {
        // (1) times_s: non-empty, finite, strictly increasing.
        let n = self.times_s.len();
        if n == 0 {
            return Err(LeibnizError::validation(
                "PowerTelemetry: times_s must be non-empty",
            ));
        }
        for (i, &t) in self.times_s.iter().enumerate() {
            if !t.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: times_s[{i}] = {t} must be finite",
                )));
            }
            if i > 0 && t <= self.times_s[i - 1] {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: times_s must be strictly increasing \
                     (times_s[{i}] = {t} <= times_s[{}] = {})",
                    i - 1,
                    self.times_s[i - 1],
                )));
            }
        }

        // (2) required channels: length parity, finiteness, ranges.
        check_channel_len("soc", self.soc.len(), n)?;
        check_channel_len("array_p_w", self.array_p_w.len(), n)?;
        check_channel_len("solar_incident_w", self.solar_incident_w.len(), n)?;
        check_channel_len("load_p_w", self.load_p_w.len(), n)?;
        check_channel_len("shadow_fraction", self.shadow_fraction.len(), n)?;
        check_channel_len("incidence", self.incidence.len(), n)?;
        check_channel_len("shed", self.shed.len(), n)?;

        check_bounded_channel("soc", &self.soc, Some(1.0))?;
        check_bounded_channel("array_p_w", &self.array_p_w, None)?;
        check_bounded_channel("solar_incident_w", &self.solar_incident_w, None)?;
        check_bounded_channel("load_p_w", &self.load_p_w, None)?;
        check_bounded_channel("shadow_fraction", &self.shadow_fraction, Some(1.0))?;
        check_bounded_channel("incidence", &self.incidence, Some(1.0))?;

        // (3) OPTIONAL electrical group (empty-Vec-means-absent):
        // present when ANY of the four fields is non-empty.
        let electrical_present = !self.battery_v.is_empty()
            || !self.battery_i_a.is_empty()
            || !self.bus_v.is_empty()
            || !self.shunt_p_w.is_empty();
        if electrical_present {
            check_channel_len("battery_v", self.battery_v.len(), n)?;
            check_channel_len("battery_i_a", self.battery_i_a.len(), n)?;
            check_channel_len("bus_v", self.bus_v.len(), n)?;
            check_channel_len("shunt_p_w", self.shunt_p_w.len(), n)?;

            check_bounded_channel("battery_v", &self.battery_v, None)?;
            check_bounded_channel("bus_v", &self.bus_v, None)?;
            check_bounded_channel("shunt_p_w", &self.shunt_p_w, None)?;
            // battery_i_a may carry any sign (positive = CHARGING).
            check_finite_channel("battery_i_a", &self.battery_i_a)?;
        }

        // (4) load channels: non-empty unique names, parallel finite
        // non-negative samples.
        for (k, channel) in self.load_channels.iter().enumerate() {
            if channel.name.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: load_channels[{k}] name must be non-empty",
                )));
            }
            if self.load_channels[..k]
                .iter()
                .any(|earlier| earlier.name == channel.name)
            {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: load_channels[{k}] name {:?} duplicates an \
                     earlier channel name (names must be unique)",
                    channel.name,
                )));
            }
            let name = format!("load_channels[{k}] ({}) power_w", channel.name);
            check_channel_len(&name, channel.power_w.len(), n)?;
            check_bounded_channel(&name, &channel.power_w, None)?;
        }

        // (5) shed events: finite, ordered within each event, within
        // the sampled span, strictly ordered and disjoint across
        // events (the mirrored TransmitGateEvent rule set).
        let span_start = self.times_s[0];
        let span_end = self.times_s[n - 1];
        for (k, event) in self.shed_events.iter().enumerate() {
            if !(event.start_et_s.is_finite() && event.end_et_s.is_finite()) {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: shed_events[{k}] = [{}, {}] must have finite \
                     start_et_s and end_et_s",
                    event.start_et_s, event.end_et_s,
                )));
            }
            if event.start_et_s > event.end_et_s {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: shed_events[{k}] start_et_s = {} must be \
                     <= end_et_s = {}",
                    event.start_et_s, event.end_et_s,
                )));
            }
            if event.start_et_s < span_start || event.end_et_s > span_end {
                return Err(LeibnizError::validation(format!(
                    "PowerTelemetry: shed_events[{k}] = [{}, {}] must lie within \
                     the sampled span [{span_start}, {span_end}]",
                    event.start_et_s, event.end_et_s,
                )));
            }
            if k > 0 {
                let previous_end = self.shed_events[k - 1].end_et_s;
                if event.start_et_s <= previous_end {
                    return Err(LeibnizError::validation(format!(
                        "PowerTelemetry: shed_events must be disjoint and ordered \
                         (shed_events[{k}].start_et_s = {} <= \
                         shed_events[{}].end_et_s = {previous_end})",
                        event.start_et_s,
                        k - 1,
                    )));
                }
            }
        }

        // (6) OPTIONAL P9 degradation group (empty-Vec-means-absent,
        // mirroring rule 3): present when ANY of the three fields is
        // non-empty.
        let degradation_present = !self.array_degradation_factor.is_empty()
            || !self.battery_capacity_factor.is_empty()
            || !self.battery_fec.is_empty();
        if degradation_present {
            check_channel_len(
                "array_degradation_factor",
                self.array_degradation_factor.len(),
                n,
            )?;
            check_channel_len(
                "battery_capacity_factor",
                self.battery_capacity_factor.len(),
                n,
            )?;
            check_channel_len("battery_fec", self.battery_fec.len(), n)?;

            check_bounded_channel(
                "array_degradation_factor",
                &self.array_degradation_factor,
                Some(1.0),
            )?;
            check_bounded_channel(
                "battery_capacity_factor",
                &self.battery_capacity_factor,
                Some(1.0),
            )?;
            check_bounded_channel("battery_fec", &self.battery_fec, None)?;
        }

        Ok(())
    }
}
