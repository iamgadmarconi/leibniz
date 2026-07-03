//! RPO simulation telemetry and response types (M9), owned by the
//! rpo-simulation-service package; shapes frozen by the M9 scaffold.
//!
//! SoA telemetry contract mirroring `analysis/adcs/telemetry.rs`: parallel
//! per-sample channels, one row per control tick plus the terminal sample.
//!
//! FROZEN conventions: target LVLH frame from `rsw_basis_from_rv`,
//! relative order `[x, y, z, vx, vy, vz]` in km and km/s; scalar-first
//! Hamilton quaternions.

use super::super::{burns::BurnRecord, relative::RelativeState, sequencer::PhaseTransitionRecord};
use crate::{
    adcs::NavTelemetry,
    analysis::adcs::AdcsTelemetryView,
    math::numerics::math::is_finite_vec3,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Recorded RPO telemetry (SoA; one sample per control tick plus the
/// terminal sample).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RpoTelemetry {
    /// Sample times, seconds.
    pub times_s: Vec<f64>,
    /// Chaser position relative to the target, target LVLH, km.
    pub rel_position_lvlh_km: Vec<[f64; 3]>,
    /// Chaser velocity relative to the target, target LVLH, km/s.
    pub rel_velocity_lvlh_km_s: Vec<[f64; 3]>,
    /// Chaser-to-target range, km.
    pub range_km: Vec<f64>,
    /// Range rate, km/s (positive opening).
    pub range_rate_km_s: Vec<f64>,
    /// Index of the RPO phase active at each sample.
    pub active_phase: Vec<usize>,
    /// Target inertial position per sample, km.
    pub target_r_i_km: Vec<[f64; 3]>,
    /// Target inertial velocity per sample, km/s.
    pub target_v_i_km_s: Vec<[f64; 3]>,
    /// Chaser inertial position per sample, km.
    pub chaser_r_i_km: Vec<[f64; 3]>,
    /// Chaser inertial velocity per sample, km/s.
    pub chaser_v_i_km_s: Vec<[f64; 3]>,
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

/// Crate-private RPO telemetry recorder mirroring `AocsTelemetryRecorder`
/// (`adcs/simulation/telemetry.rs`): the service pushes one row per
/// control tick plus the terminal row, and `finish` validates — the
/// recorder must never emit an invalid view.
pub(crate) struct RpoTelemetryRecorder {
    inner: RpoTelemetry,
}

impl RpoTelemetryRecorder {
    /// New recorder sized for roughly `sample_capacity` samples.
    pub(crate) fn new(sample_capacity: usize) -> Self {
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
            },
        }
    }

    /// Record one sample: the PRE-burn relative estimate, the active phase
    /// index, and the target/chaser inertial truth at the sample time.
    pub(crate) fn record(
        &mut self,
        t_s: f64,
        rel: &RelativeState,
        active_phase: usize,
        target_r_i_km: [f64; 3],
        target_v_i_km_s: [f64; 3],
        chaser_r_i_km: [f64; 3],
        chaser_v_i_km_s: [f64; 3],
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
    }

    /// Finish recording and produce the validated telemetry.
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
    /// The abort policy fired.
    Aborted {
        /// Human-readable abort reason.
        reason: String,
    },
}

/// Closed-loop RPO simulation response.
#[derive(Debug, Clone)]
pub struct RpoSimulationResponse {
    /// Recorded RPO relative-motion telemetry.
    pub telemetry: RpoTelemetry,
    /// Chaser FSW telemetry (frozen SoA contract, `analysis/adcs`).
    pub adcs: AdcsTelemetryView,
    /// Chaser navigation telemetry (one row per control tick).
    pub nav: NavTelemetry,
    /// Executed-burn ledger, chronological.
    pub burns: Vec<BurnRecord>,
    /// Phase transitions, chronological.
    pub transitions: Vec<PhaseTransitionRecord>,
    /// How the run ended.
    pub outcome: RpoRunOutcome,
    /// Total commanded delta-v magnitude, km/s.
    pub total_dv_km_s: f64,
    /// Final chaser truth state in the canonical flat layout order.
    pub final_chaser_state_flat: Vec<f64>,
    /// Final simulation time, seconds.
    pub t_final_s: f64,
    /// Master determinism seed the run used.
    pub seed: u64,
}
