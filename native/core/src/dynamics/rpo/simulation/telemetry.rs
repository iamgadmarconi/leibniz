//! RPO component-run telemetry and response types (M9, extended M10), owned
//! by the rpo-simulation-service package; shapes frozen by the M9/M10
//! scaffolds.
//!
//! SoA telemetry contract mirroring `analysis/adcs/telemetry.rs`: parallel
//! per-sample channels, one row per control tick plus the terminal sample.
//!
//! FROZEN conventions: target LVLH frame from `LocalOrbitalBasis::rsw`,
//! relative order `[x, y, z, vx, vy, vz]` in km and km/s; scalar-first
//! Hamilton quaternions.
//!
//! # FROZEN M10 additions
//!
//! - Optional channels use the empty-Vec-equals-absent convention (the
//!   `analysis/adcs` telemetry idiom): each is empty OR exactly `times_s`
//!   long. The five port channels are present iff docking is configured;
//!   `passive_abort_margin` iff the passive-abort screen is configured;
//!   `safety_condition_ids` / `safety_margins_flat` iff safety conditions
//!   are declared.
//! - `safety_margins_flat` is sample-major
//!   (`[sample * condition_count + condition]`), mirroring the
//!   torque-diagnostics flat layout; every evaluated safety margin is finite.
//!   A configured passive-abort screen with no remaining unlatched keep-out
//!   zone is represented by `None` in its row, never by an infinity sentinel.
//! - Budget exhaustion KEEPS the M9-frozen `Aborted`-with-reason mapping;
//!   `KozViolation` is emitted for ANY Terminate-policy safety stop (see
//!   [`RpoRunOutcome`]).

use super::{
    super::{
        burns::BurnRecord,
        docking::CaptureSummary,
        events::SafetyEventRecord,
        relative::{PortRelativeState, RelativeState},
        sequencer::PhaseTransitionRecord,
    },
    request::RpoTargetAttitudeProvenance,
};
use crate::{
    adcs::{NavTelemetry, SensorTelemetry},
    analysis::adcs::AdcsTelemetryView,
    math::numerics::math::is_finite_vec3,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Recorded RPO telemetry (SoA; one sample per control tick plus the
/// terminal sample).
///
/// K6 (DECIDED, frozen): the LVLH relative series and the target/chaser
/// inertial series are kept as derived relative-navigation telemetry,
/// reconstructed from truth for analysis; not an authoritative state
/// channel. The lane dynamics component is the single writer of the
/// authoritative `ObjectState`/`Trajectory` channels.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RpoTelemetry {
    /// Sample times, seconds.
    pub times_s: Vec<f64>,
    /// Chaser position relative to the target, target LVLH, km (derived
    /// nav telemetry).
    pub rel_position_lvlh_km: Vec<[f64; 3]>,
    /// Chaser velocity relative to the target, target LVLH, km/s (derived
    /// nav telemetry).
    pub rel_velocity_lvlh_km_s: Vec<[f64; 3]>,
    /// Chaser-to-target range, km (derived nav telemetry).
    pub range_km: Vec<f64>,
    /// Range rate, km/s (positive opening; derived nav telemetry).
    pub range_rate_km_s: Vec<f64>,
    /// Index of the RPO phase active at each sample.
    pub active_phase: Vec<usize>,
    /// Target inertial position per sample, km (derived nav telemetry,
    /// reconstructed from truth for analysis; not an authoritative state
    /// channel).
    pub target_r_i_km: Vec<[f64; 3]>,
    /// Target inertial velocity per sample, km/s (derived nav telemetry).
    pub target_v_i_km_s: Vec<[f64; 3]>,
    /// Chaser inertial position per sample, km (derived nav telemetry,
    /// reconstructed from truth for analysis; not an authoritative state
    /// channel).
    pub chaser_r_i_km: Vec<[f64; 3]>,
    /// Chaser inertial velocity per sample, km/s (derived nav telemetry).
    pub chaser_v_i_km_s: Vec<[f64; 3]>,
    /// Port-to-port axial offset per sample, meters SI (M10; empty =
    /// absent — recorded only when a docking config is present).
    pub port_axial_offset_m: Vec<f64>,
    /// Port-to-port lateral offset per sample, meters SI (M10; empty =
    /// absent).
    pub port_lateral_offset_m: Vec<f64>,
    /// Port-to-port closing rate per sample, m/s SI, positive closing
    /// (M10; empty = absent).
    pub port_closing_rate_m_s: Vec<f64>,
    /// Port boresight misalignment per sample, rad (M10; empty = absent).
    pub port_misalignment_rad: Vec<f64>,
    /// Roll error about the target port boresight per sample, rad (M10;
    /// empty = absent).
    pub port_roll_error_rad: Vec<f64>,
    /// Passive-abort minimum CW-coast margin per sample, km,
    /// POSITIVE-SAFE (M10; empty = screen absent). A `None` row means the
    /// screen is configured but no unlatched keep-out zone remains.
    pub passive_abort_margin: Vec<Option<f64>>,
    /// Frozen safety condition ids in margin-column order (M10; empty =
    /// absent — recorded only when safety conditions are declared).
    pub safety_condition_ids: Vec<String>,
    /// POSITIVE-SAFE safety margins, sample-major flat
    /// (`[sample * condition_count + condition]`, M10; empty = absent).
    pub safety_margins_flat: Vec<f64>,
}

impl RpoTelemetry {
    /// Structural validation: parallel channel lengths, finite values,
    /// strictly increasing times.
    pub fn validate(&self) -> LeibnizResult<()> {
        let samples = self.times_s.len();
        let channels = [
            ("rel_position_lvlh_km", self.rel_position_lvlh_km.len()),
            ("rel_velocity_lvlh_km_s", self.rel_velocity_lvlh_km_s.len()),
            ("range_km", self.range_km.len()),
            ("range_rate_km_s", self.range_rate_km_s.len()),
            ("active_phase", self.active_phase.len()),
            ("target_r_i_km", self.target_r_i_km.len()),
            ("target_v_i_km_s", self.target_v_i_km_s.len()),
            ("chaser_r_i_km", self.chaser_r_i_km.len()),
            ("chaser_v_i_km_s", self.chaser_v_i_km_s.len()),
        ];
        for (name, len) in channels {
            if len != samples {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: {name} has {len} rows, expected the \
                     times_s length {samples}",
                )));
            }
        }
        for (index, t) in self.times_s.iter().enumerate() {
            if !t.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: times_s[{index}] is not finite ({t})",
                )));
            }
            if index > 0 && *t <= self.times_s[index - 1] {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: times_s must be strictly increasing \
                     (times_s[{}] = {} then times_s[{index}] = {t})",
                    index - 1,
                    self.times_s[index - 1],
                )));
            }
        }
        for index in 0..samples {
            for (name, vec) in [
                ("rel_position_lvlh_km", self.rel_position_lvlh_km[index]),
                ("rel_velocity_lvlh_km_s", self.rel_velocity_lvlh_km_s[index]),
                ("target_r_i_km", self.target_r_i_km[index]),
                ("target_v_i_km_s", self.target_v_i_km_s[index]),
                ("chaser_r_i_km", self.chaser_r_i_km[index]),
                ("chaser_v_i_km_s", self.chaser_v_i_km_s[index]),
            ] {
                if !is_finite_vec3(vec) {
                    return Err(LeibnizError::validation(format!(
                        "rpo telemetry: {name}[{index}] is not finite ({vec:?})",
                    )));
                }
            }
            if !self.range_km[index].is_finite() || !self.range_rate_km_s[index].is_finite() {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: range channels at sample {index} are not \
                     finite (range_km {}, range_rate_km_s {})",
                    self.range_km[index], self.range_rate_km_s[index],
                )));
            }
        }

        // M10 optional channels: each empty OR exactly the times_s length
        // (empty-Vec-equals-absent, frozen). The five port channels share
        // one presence (they are recorded together from one
        // PortRelativeState).
        let port_channels = [
            ("port_axial_offset_m", &self.port_axial_offset_m),
            ("port_lateral_offset_m", &self.port_lateral_offset_m),
            ("port_closing_rate_m_s", &self.port_closing_rate_m_s),
            ("port_misalignment_rad", &self.port_misalignment_rad),
            ("port_roll_error_rad", &self.port_roll_error_rad),
        ];
        let port_present = !self.port_axial_offset_m.is_empty();
        for (name, channel) in port_channels {
            let expected = if port_present { samples } else { 0 };
            if channel.len() != expected {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: {name} has {} rows, expected {expected} \
                     (the five port channels are recorded together: all empty \
                     or all times_s-length)",
                    channel.len(),
                )));
            }
            for (index, value) in channel.iter().enumerate() {
                if !value.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "rpo telemetry: {name}[{index}] is not finite ({value})",
                    )));
                }
            }
        }
        if !self.passive_abort_margin.is_empty() && self.passive_abort_margin.len() != samples {
            return Err(LeibnizError::validation(format!(
                "rpo telemetry: passive_abort_margin has {} rows, expected \
                 either 0 (absent) or the times_s length {samples}",
                self.passive_abort_margin.len(),
            )));
        }
        for (index, value) in self.passive_abort_margin.iter().enumerate() {
            if value.is_some_and(|margin| !margin.is_finite()) {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: passive_abort_margin[{index}] must be finite when present",
                )));
            }
        }
        let condition_count = self.safety_condition_ids.len();
        for (index, id) in self.safety_condition_ids.iter().enumerate() {
            if id.trim().is_empty() {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: safety_condition_ids[{index}] must be \
                     non-empty after trimming",
                )));
            }
        }
        let expected_margins = samples * condition_count;
        if self.safety_margins_flat.len() != expected_margins {
            return Err(LeibnizError::validation(format!(
                "rpo telemetry: safety_margins_flat has {} entries, expected \
                 {expected_margins} (samples {samples} times condition count \
                 {condition_count}, sample-major)",
                self.safety_margins_flat.len(),
            )));
        }
        for (index, value) in self.safety_margins_flat.iter().enumerate() {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "rpo telemetry: safety_margins_flat[{index}] is not finite ({value})",
                )));
            }
        }
        Ok(())
    }

    /// Number of recorded samples.
    pub fn len(&self) -> usize {
        self.times_s.len()
    }

    /// True when no samples were recorded.
    pub fn is_empty(&self) -> bool {
        self.times_s.is_empty()
    }
}

/// Per-sample M10 optional inputs handed to
/// [`RpoTelemetryRecorder::record`] alongside the frozen M9 row: the
/// port relative state (docking configured), the passive-abort screen
/// margin (screen configured), and the index-aligned per-condition safety
/// margins (safety conditions declared). The service must pass each
/// consistently — `Some` on every sample or `None` on every sample —
/// which `finish` enforces through [`RpoTelemetry::validate`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum PassiveAbortMarginSample {
    /// The screen evaluated at least one unlatched keep-out zone.
    Evaluated(f64),
    /// The screen is configured but every keep-out zone is latched.
    NoActiveKeepOutZone,
}

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct RpoSampleExtras<'a> {
    /// TRUTH port-to-port relative state at the sample (SI meters / rad).
    pub(crate) port: Option<&'a PortRelativeState>,
    /// Passive-abort screen row. `None` means the screen is not configured;
    /// `NoActiveKeepOutZone` preserves the configured-but-inactive state.
    pub(crate) passive_abort_margin: Option<PassiveAbortMarginSample>,
    /// Positive-safe per-condition margins, index-aligned with the frozen
    /// condition-id order.
    pub(crate) safety_margins: Option<&'a [f64]>,
}

/// Crate-private RPO telemetry recorder mirroring `AocsTelemetryRecorder`
/// (`adcs/simulation/telemetry.rs`): the service pushes one row per
/// control tick plus the terminal row, and `finish` validates — the
/// recorder must never emit an invalid view.
pub(crate) struct RpoTelemetryRecorder {
    inner: RpoTelemetry,
}

impl RpoTelemetryRecorder {
    /// New recorder sized for roughly `sample_capacity` samples;
    /// `safety_condition_ids` is the frozen margin-column order (empty
    /// when no safety conditions are declared).
    pub(crate) fn new(sample_capacity: usize, safety_condition_ids: Vec<String>) -> Self {
        Self {
            inner: RpoTelemetry {
                times_s: Vec::with_capacity(sample_capacity),
                rel_position_lvlh_km: Vec::with_capacity(sample_capacity),
                rel_velocity_lvlh_km_s: Vec::with_capacity(sample_capacity),
                range_km: Vec::with_capacity(sample_capacity),
                range_rate_km_s: Vec::with_capacity(sample_capacity),
                active_phase: Vec::with_capacity(sample_capacity),
                target_r_i_km: Vec::with_capacity(sample_capacity),
                target_v_i_km_s: Vec::with_capacity(sample_capacity),
                chaser_r_i_km: Vec::with_capacity(sample_capacity),
                chaser_v_i_km_s: Vec::with_capacity(sample_capacity),
                // M10 optional channels (empty = absent): filled per
                // sample from RpoSampleExtras when the matching config is
                // present.
                port_axial_offset_m: Vec::new(),
                port_lateral_offset_m: Vec::new(),
                port_closing_rate_m_s: Vec::new(),
                port_misalignment_rad: Vec::new(),
                port_roll_error_rad: Vec::new(),
                passive_abort_margin: Vec::new(),
                safety_condition_ids,
                safety_margins_flat: Vec::new(),
            },
        }
    }

    /// Record one sample: the PRE-burn relative estimate, the active phase
    /// index, the target/chaser inertial truth at the sample time, and the
    /// M10 optional extras (port state, passive-abort margin, safety
    /// margins).
    pub(crate) fn record(
        &mut self,
        t_s: f64,
        rel: &RelativeState,
        active_phase: usize,
        target_r_i_km: [f64; 3],
        target_v_i_km_s: [f64; 3],
        chaser_r_i_km: [f64; 3],
        chaser_v_i_km_s: [f64; 3],
        extras: RpoSampleExtras<'_>,
    ) {
        self.inner.times_s.push(t_s);
        self.inner.rel_position_lvlh_km.push(rel.position_lvlh_km);
        self.inner
            .rel_velocity_lvlh_km_s
            .push(rel.velocity_lvlh_km_s);
        self.inner.range_km.push(rel.range_km);
        self.inner.range_rate_km_s.push(rel.range_rate_km_s);
        self.inner.active_phase.push(active_phase);
        self.inner.target_r_i_km.push(target_r_i_km);
        self.inner.target_v_i_km_s.push(target_v_i_km_s);
        self.inner.chaser_r_i_km.push(chaser_r_i_km);
        self.inner.chaser_v_i_km_s.push(chaser_v_i_km_s);
        if let Some(port) = extras.port {
            self.inner.port_axial_offset_m.push(port.axial_offset_m);
            self.inner.port_lateral_offset_m.push(port.lateral_offset_m);
            self.inner.port_closing_rate_m_s.push(port.closing_rate_m_s);
            self.inner.port_misalignment_rad.push(port.misalignment_rad);
            self.inner.port_roll_error_rad.push(port.roll_error_rad);
        }
        if let Some(sample) = extras.passive_abort_margin {
            self.inner.passive_abort_margin.push(match sample {
                PassiveAbortMarginSample::Evaluated(margin) => Some(margin),
                PassiveAbortMarginSample::NoActiveKeepOutZone => None,
            });
        }
        if let Some(margins) = extras.safety_margins {
            self.inner.safety_margins_flat.extend_from_slice(margins);
        }
    }

    /// Finish recording and produce the validated telemetry (finish-time
    /// validation: parallel lengths including the M10 optional channels,
    /// finite values, strictly increasing times, the sample-major
    /// safety-margin flat layout).
    pub(crate) fn finish(self) -> LeibnizResult<RpoTelemetry> {
        // The recorder must never emit an invalid view.
        self.inner.validate()?;
        Ok(self.inner)
    }
}

/// How the RPO run ended.
#[derive(Debug, Clone, PartialEq)]
pub enum RpoRunOutcome {
    /// Every phase exited via its rules before the tick budget ran out.
    SequenceComplete,
    /// The tick span ended with phases still active.
    SpanComplete,
    /// The abort policy fired (also the M9-frozen budget-exhaustion
    /// outcome — the plan-sketch name `BudgetExhausted` is deliberately
    /// NOT a variant; M9 shipped and its tests froze this mapping).
    Aborted {
        /// Human-readable abort reason.
        reason: String,
    },
    /// The docking capture criteria held for the required hold time (M10;
    /// capture beats a same-tick sequencer exit — frozen).
    Captured {
        /// Capture time (hold completion), seconds.
        t_capture_s: f64,
    },
    /// A Terminate-policy safety condition stopped the run (M10; frozen:
    /// `KozViolation` is the outcome for ANY Terminate-policy safety stop,
    /// whatever the condition kind).
    KozViolation {
        /// Frozen safety condition id (`koz[i]` / `corridor[i]` /
        /// `closing_rate[i]` / `passive_abort`).
        condition_id: String,
        /// Violation time, seconds.
        t_violation_s: f64,
    },
}

/// Closed-loop RPO component-run response.
///
/// K6 (frozen convention 7): the response carries FSW-derived telemetry,
/// the burn ledger, and the run outcome — never authoritative absolute
/// state. The former `final_chaser_state_flat` terminal truth-state field
/// was deleted at K6; its absence is a compile-time guarantee that no
/// consumer reads an authoritative terminal state from this payload. The
/// terminal truth lives only in the kernel `ObjectState` trace; the
/// [`RpoTelemetry`] LVLH/inertial series are kept as derived
/// relative-navigation telemetry, reconstructed from truth for analysis —
/// not an authoritative state channel.
#[derive(Debug, Clone)]
pub struct RpoComponentRunResponse {
    /// Provenance of the target attitude and angular rate consumed by this
    /// run.
    pub target_attitude_provenance: RpoTargetAttitudeProvenance,
    /// Recorded RPO relative-motion telemetry (derived nav telemetry, K6).
    pub telemetry: RpoTelemetry,
    /// Chaser FSW telemetry (frozen SoA contract, `analysis/adcs`).
    pub adcs: AdcsTelemetryView,
    /// Chaser navigation telemetry (one row per control tick).
    pub nav: NavTelemetry,
    /// Raw per-sensor measurement telemetry of the chaser's configured
    /// attitude sensors: one channel per sensor
    /// (`adcs/simulation/sensor_telemetry.rs`), rows on the sensor's due
    /// control ticks, no terminal row — recorded at the SAME seam as the
    /// ADCS component (identical due-tick grid, `valid`, and hold
    /// semantics). Empty = no sensors configured (empty-equals-absent).
    pub sensors: Vec<SensorTelemetry>,
    /// Executed-burn ledger, chronological.
    pub burns: Vec<BurnRecord>,
    /// Phase transitions, chronological.
    pub transitions: Vec<PhaseTransitionRecord>,
    /// Safety event records, chronological (M10; empty when no safety
    /// conditions fired).
    pub safety_events: Vec<SafetyEventRecord>,
    /// Capture summary when the run ended in capture (M10).
    pub capture: Option<CaptureSummary>,
    /// How the run ended.
    pub outcome: RpoRunOutcome,
    /// Total commanded delta-v magnitude, km/s.
    pub total_dv_km_s: f64,
    /// Final simulation time, seconds.
    pub t_final_s: f64,
    /// Master determinism seed the run used.
    pub seed: u64,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one_safety_sample() -> RpoTelemetry {
        RpoTelemetry {
            times_s: vec![0.0],
            rel_position_lvlh_km: vec![[1.0, 0.0, 0.0]],
            rel_velocity_lvlh_km_s: vec![[0.0; 3]],
            range_km: vec![1.0],
            range_rate_km_s: vec![0.0],
            active_phase: vec![0],
            target_r_i_km: vec![[7_000.0, 0.0, 0.0]],
            target_v_i_km_s: vec![[0.0, 7.5, 0.0]],
            chaser_r_i_km: vec![[7_001.0, 0.0, 0.0]],
            chaser_v_i_km_s: vec![[0.0, 7.5, 0.0]],
            passive_abort_margin: vec![Some(0.5)],
            safety_condition_ids: vec!["koz[0]".to_string()],
            safety_margins_flat: vec![0.5],
            ..Default::default()
        }
    }

    #[test]
    fn safety_telemetry_accepts_explicit_inactive_screen_but_rejects_nonfinite_margins() {
        let mut telemetry = one_safety_sample();
        telemetry.validate().expect("finite safety telemetry");

        telemetry.passive_abort_margin[0] = None;
        telemetry
            .validate()
            .expect("configured screen with no active KOZ is explicit absence");

        telemetry.passive_abort_margin[0] = Some(f64::INFINITY);
        assert!(telemetry.validate().is_err());

        telemetry.passive_abort_margin[0] = Some(0.5);
        telemetry.safety_margins_flat[0] = f64::NEG_INFINITY;
        assert!(telemetry.validate().is_err());
    }
}
