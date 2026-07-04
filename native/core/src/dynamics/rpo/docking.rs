//! RPO docking capture criteria and continuous hold-time capture detector
//! (M10, rpo-docking-capture package).
//!
//! The detector is deterministic pure logic — no RNG, no interior
//! mutability: identical step sequences produce identical results.
//!
//! # FROZEN Conventions
//!
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`); single home
//!   [`crate::math::numerics::quaternion`].
//! - Units: translational km, km/s; rotational SI. [`PortRelativeState`]
//!   quantities are SI meters / m/s / rad (the km-to-m conversion lives in
//!   `rpo/relative.rs::PortRelativeState::compute`).
//! - Capture limits are INCLUSIVE (a value exactly at its limit satisfies
//!   the criterion).
//! - Hold-time semantics are identical to the sequencer HoldBox rule
//!   (`rpo/sequencer.rs::RpoExitRule::HoldBox`): the dwell timer starts on
//!   the first satisfied step, RESETS on any violated step, and capture
//!   fires when `t - entry >= hold_time_s`.
//! - The captured state LATCHES: once captured, subsequent steps report
//!   captured without re-evaluating the criteria.
//! - Non-finite port fields are fail-safe VIOLATED (the corresponding
//!   criterion id is reported; the detector never panics).
//! - Capture evaluates the TRUTH relative state (frozen M10 decision), and
//!   capture beats a same-tick sequencer exit.

use super::relative::PortRelativeState;
use crate::{
    math::numerics::math::norm3,
    mission::spacecraft::DockingPort,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_finite, require_in_open_interval, require_positive_finite},
    },
};

/// Capture box: every criterion must hold continuously for `hold_time_s`
/// (all limits INCLUSIVE — frozen).
#[derive(Debug, Clone, PartialEq)]
pub struct CaptureCriteria {
    /// Maximum port-to-port axial offset along the target port boresight,
    /// meters (the chaser port must sit on the approach side: axial offset
    /// in `[0, max_axial_offset_m]`).
    pub max_axial_offset_m: f64,
    /// Maximum lateral offset perpendicular to the target port boresight,
    /// meters.
    pub max_lateral_offset_m: f64,
    /// Minimum closing rate, m/s (the closing-rate window's lower edge;
    /// may be zero or negative — soft contact allows station-keeping
    /// capture).
    pub min_closing_rate_m_s: f64,
    /// Maximum closing rate, m/s (the window's upper edge — must be
    /// closing fast enough but not too fast).
    pub max_closing_rate_m_s: f64,
    /// Maximum boresight misalignment, rad.
    pub max_misalignment_rad: f64,
    /// Maximum roll error magnitude about the target port boresight, rad.
    pub max_roll_error_rad: f64,
    /// Maximum relative angular rate magnitude, rad/s.
    pub max_relative_rate_rad_s: f64,
    /// Required continuous hold inside the capture box, seconds.
    pub hold_time_s: f64,
}

impl CaptureCriteria {
    /// Structural validation of the capture criteria.
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(
            self.max_axial_offset_m,
            "capture criteria max_axial_offset_m",
        )?;
        require_positive_finite(
            self.max_lateral_offset_m,
            "capture criteria max_lateral_offset_m",
        )?;
        require_finite(
            self.min_closing_rate_m_s,
            "capture criteria min_closing_rate_m_s",
        )?;
        require_finite(
            self.max_closing_rate_m_s,
            "capture criteria max_closing_rate_m_s",
        )?;
        if self.min_closing_rate_m_s >= self.max_closing_rate_m_s {
            return Err(LeibnizError::validation(format!(
                "capture criteria closing-rate window requires min_closing_rate_m_s ({}) \
                 strictly below max_closing_rate_m_s ({})",
                self.min_closing_rate_m_s, self.max_closing_rate_m_s
            )));
        }
        require_in_open_interval(
            self.max_misalignment_rad,
            0.0,
            std::f64::consts::PI,
            "capture criteria max_misalignment_rad",
        )?;
        require_in_open_interval(
            self.max_roll_error_rad,
            0.0,
            std::f64::consts::PI,
            "capture criteria max_roll_error_rad",
        )?;
        require_positive_finite(
            self.max_relative_rate_rad_s,
            "capture criteria max_relative_rate_rad_s",
        )?;
        require_positive_finite(self.hold_time_s, "capture criteria hold_time_s")?;
        Ok(())
    }
}

/// Id of the FIRST violated capture criterion at a port relative state, or
/// `None` when every criterion is (inclusively) satisfied.
///
/// FROZEN evaluation order and ids: `axial`, `lateral`, `closing_rate`,
/// `misalignment`, `roll`, `relative_rate`. All limits are INCLUSIVE (a
/// value exactly at its limit satisfies). Non-finite port fields report the
/// corresponding id (fail-safe violated); this function never panics.
#[expect(
    clippy::neg_cmp_op_on_partial_ord,
    reason = "each check is deliberately written as `!(satisfied)` so NaN \
              comparisons (always false) fail safe toward VIOLATED"
)]
pub fn first_violated(
    criteria: &CaptureCriteria,
    port: &PortRelativeState,
) -> Option<&'static str> {
    // Each check is written as `!(satisfied)` so NaN comparisons (always
    // false) fail safe toward VIOLATED.
    if !(port.axial_offset_m >= 0.0 && port.axial_offset_m <= criteria.max_axial_offset_m) {
        return Some("axial");
    }
    if !(port.lateral_offset_m <= criteria.max_lateral_offset_m) {
        return Some("lateral");
    }
    if !(port.closing_rate_m_s >= criteria.min_closing_rate_m_s
        && port.closing_rate_m_s <= criteria.max_closing_rate_m_s)
    {
        return Some("closing_rate");
    }
    if !(port.misalignment_rad <= criteria.max_misalignment_rad) {
        return Some("misalignment");
    }
    if !(port.roll_error_rad.abs() <= criteria.max_roll_error_rad) {
        return Some("roll");
    }
    if !(norm3(port.omega_rel_b_rad_s) <= criteria.max_relative_rate_rad_s) {
        return Some("relative_rate");
    }
    None
}

/// Docking configuration: the CHASER port (the target port lives on
/// `RpoTargetConfig::port`) plus the capture criteria.
#[derive(Debug, Clone)]
pub struct RpoDockingConfig {
    /// Chaser docking port (body frame, SI meters lever arm).
    pub chaser_port: DockingPort,
    /// Capture box and hold-time criteria.
    pub criteria: CaptureCriteria,
}

impl RpoDockingConfig {
    /// Structural validation of the docking configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.chaser_port.validate()?;
        self.criteria.validate()
    }
}

/// Result of one capture-detector step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaptureStep {
    /// True when every criterion is (inclusively) satisfied this step (or
    /// the capture has latched).
    pub satisfied: bool,
    /// The first violated criterion id this step (`None` when satisfied).
    pub violated: Option<&'static str>,
    /// Time the current continuous hold began, seconds (`None` while
    /// violated).
    pub hold_entry_t_s: Option<f64>,
    /// True once the hold time has completed (LATCHES — stays true).
    pub captured: bool,
}

/// Capture summary reported by [`CaptureDetector::summary`] — usable
/// mid-run and at finish.
#[derive(Debug, Clone, PartialEq)]
pub struct CaptureSummary {
    /// True when the hold completed and capture latched.
    pub captured: bool,
    /// Capture time (hold completion), seconds (`None` while not
    /// captured).
    pub t_capture_s: Option<f64>,
    /// Time the current (or completing) continuous hold began, seconds.
    pub hold_entry_t_s: Option<f64>,
    /// Id of the most recently violated criterion, if any step violated.
    pub last_violated: Option<String>,
}

/// Continuous hold-time capture detector over [`CaptureCriteria`],
/// evaluated per tick on the TRUTH [`PortRelativeState`].
///
/// Deterministic pure logic — no RNG, no interior mutability. Hold-time
/// semantics mirror the sequencer HoldBox rule (frozen): the dwell timer
/// starts on the first satisfied step, resets on any violated step, and
/// capture fires when `t - entry >= hold_time_s`; the captured state
/// latches.
#[derive(Debug, Clone)]
pub struct CaptureDetector {
    /// Validated capture criteria.
    criteria: CaptureCriteria,
    /// Time continuous containment began; `None` while not contained
    /// (single dwell timer, sequencer HoldBox semantics).
    hold_entry_t_s: Option<f64>,
    /// Latched capture time once the hold completed.
    captured_at_s: Option<f64>,
    /// Id of the most recently violated criterion.
    last_violated: Option<String>,
}

impl CaptureDetector {
    /// New detector over validated capture criteria.
    pub fn new(criteria: CaptureCriteria) -> LeibnizResult<Self> {
        criteria.validate()?;
        Ok(Self {
            criteria,
            hold_entry_t_s: None,
            captured_at_s: None,
            last_violated: None,
        })
    }

    /// Advance the detector one control tick on the TRUTH port relative
    /// state.
    ///
    /// The hold timer starts on the first satisfied step and resets on any
    /// violated step (sequencer HoldBox semantics, frozen); once captured
    /// the result latches and the criteria are no longer re-evaluated.
    pub fn step(&mut self, t_s: f64, port: &PortRelativeState) -> LeibnizResult<CaptureStep> {
        require_finite(t_s, "capture detector t_s")?;
        if self.captured_at_s.is_some() {
            // Latched: report capture idempotently without re-evaluating.
            return Ok(CaptureStep {
                satisfied: true,
                violated: None,
                hold_entry_t_s: self.hold_entry_t_s,
                captured: true,
            });
        }
        if let Some(id) = first_violated(&self.criteria, port) {
            self.hold_entry_t_s = None;
            self.last_violated = Some(id.to_string());
            return Ok(CaptureStep {
                satisfied: false,
                violated: Some(id),
                hold_entry_t_s: None,
                captured: false,
            });
        }
        // First satisfied step records the hold entry time.
        let entry = *self.hold_entry_t_s.get_or_insert(t_s);
        let captured = t_s - entry >= self.criteria.hold_time_s;
        if captured {
            self.captured_at_s = Some(t_s);
        }
        Ok(CaptureStep {
            satisfied: true,
            violated: None,
            hold_entry_t_s: Some(entry),
            captured,
        })
    }

    /// Snapshot of the detector state — usable mid-run and at finish.
    pub fn summary(&self) -> CaptureSummary {
        CaptureSummary {
            captured: self.captured_at_s.is_some(),
            t_capture_s: self.captured_at_s,
            hold_entry_t_s: self.hold_entry_t_s,
            last_violated: self.last_violated.clone(),
        }
    }
}
