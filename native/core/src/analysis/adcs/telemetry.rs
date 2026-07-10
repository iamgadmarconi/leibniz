//! Frozen M0 telemetry contract: structure-of-arrays view of an ADCS run.
//!
//! Quaternions are scalar-first Hamilton `[qw, qx, qy, qz]`, BODY -> INERTIAL
//! per `crate::math::numerics::quaternion`. Rotational units are SI (rad,
//! rad/s, N·m, N·m·s). The `pub` fields of this module are the frozen M0
//! data contract shared by the pointing/agility/budgets metrics.

use crate::{
    math::numerics::{math::is_finite_vec3, quaternion::quat_norm},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Unit-norm tolerance for quaternions in the telemetry contract.
const QUAT_UNIT_TOL: f64 = 1.0e-9;

/// Check that a channel has `expected` entries (or is empty, when the
/// empty-Vec == absent convention applies to it).
fn check_channel_len(
    name: &str,
    actual: usize,
    expected: usize,
    may_be_absent: bool,
) -> LeibnizResult<()> {
    if actual == expected || (may_be_absent && actual == 0) {
        Ok(())
    } else {
        Err(LeibnizError::validation(format!(
            "AdcsTelemetryView: {name} has {actual} entries, expected {expected}{}",
            if may_be_absent { " or 0" } else { "" },
        )))
    }
}

/// Check that a quaternion is finite and unit within [`QUAT_UNIT_TOL`].
fn check_unit_quat(name: &str, index: usize, q: [f64; 4]) -> LeibnizResult<()> {
    if q.iter().all(|c| c.is_finite()) && (quat_norm(q) - 1.0).abs() <= QUAT_UNIT_TOL {
        Ok(())
    } else {
        Err(LeibnizError::validation(format!(
            "AdcsTelemetryView: {name}[{index}] = {q:?} must be a finite unit \
             quaternion within {QUAT_UNIT_TOL:e}",
        )))
    }
}

/// Check that every 3-vector of a channel is finite.
fn check_finite_vec3_channel(name: &str, channel: &[[f64; 3]]) -> LeibnizResult<()> {
    for (index, &v) in channel.iter().enumerate() {
        if !is_finite_vec3(v) {
            return Err(LeibnizError::validation(format!(
                "AdcsTelemetryView: {name}[{index}] = {v:?} must be finite",
            )));
        }
    }
    Ok(())
}

/// Check that every scalar of a flat channel is finite.
fn check_finite_scalar_channel(name: &str, channel: &[f64]) -> LeibnizResult<()> {
    for (index, &value) in channel.iter().enumerate() {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "AdcsTelemetryView: {name}[{index}] = {value} must be finite",
            )));
        }
    }
    Ok(())
}

/// Attitude-mode transition event.
#[derive(Debug, Clone, PartialEq)]
pub struct ModeTransitionRecord {
    /// Transition time in seconds (same timeline as `AdcsTelemetryView::times_s`).
    pub time_s: f64,
    /// Mode name before the transition.
    pub from_mode: String,
    /// Mode name after the transition.
    pub to_mode: String,
    /// Commanded attitude before the transition (scalar-first, body->inertial).
    pub q_from_bi: [f64; 4],
    /// Commanded attitude after the transition (scalar-first, body->inertial).
    pub q_to_bi: [f64; 4],
}

/// Momentum desaturation event.
#[derive(Debug, Clone, PartialEq)]
pub struct DesatEventRecord {
    /// Desaturation start time in seconds.
    pub start_time_s: f64,
    /// Desaturation end time in seconds.
    pub end_time_s: f64,
    /// Total wheel momentum removed during the event, N·m·s.
    pub delta_momentum_nms: f64,
}

/// Structure-of-arrays telemetry view of one ADCS component run.
///
/// Sample channels are parallel to `times_s`. Optional channels use the
/// convention: empty `Vec` == channel absent (applies to `omega_ref_b_rad_s`,
/// `torque_cmd_b_nm`, `torque_achieved_b_nm`, `wheel_momentum_nms`,
/// `wheel_torque_nm`). Command channels are right-continuous: the terminal row
/// is zero when the component's authoritative command port is `Ceased`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AdcsTelemetryView {
    /// Sample times in seconds, strictly increasing.
    pub times_s: Vec<f64>,
    /// True attitude per sample, scalar-first Hamilton body->inertial.
    pub q_true_bi: Vec<[f64; 4]>,
    /// Reference (commanded) attitude per sample, scalar-first Hamilton body->inertial.
    pub q_ref_bi: Vec<[f64; 4]>,
    /// True body angular rate per sample, rad/s.
    pub omega_true_b_rad_s: Vec<[f64; 3]>,
    /// Reference body angular rate per sample, rad/s. Empty == absent.
    pub omega_ref_b_rad_s: Vec<[f64; 3]>,
    /// Commanded body control torque per sample, N·m. Empty == absent.
    pub torque_cmd_b_nm: Vec<[f64; 3]>,
    /// Achieved body control torque per sample, N·m. Empty == absent.
    pub torque_achieved_b_nm: Vec<[f64; 3]>,
    /// Commanded TOTAL body-frame magnetorquer dipole per sample, A·m².
    /// Present (times-length) exactly when the run's actuator suite carries
    /// magnetorquers; ticks whose controller output carried no dipole
    /// record zeros. Empty == absent (no magnetorquers configured).
    pub mtq_dipole_cmd_b_a_m2: Vec<[f64; 3]>,
    /// Number of reaction wheels (columns of the flat wheel arrays).
    pub wheel_count: usize,
    /// Per-wheel momentum, N·m·s, sample-major flat: `[sample * wheel_count + wheel]`.
    /// Empty == absent.
    pub wheel_momentum_nms: Vec<f64>,
    /// Per-wheel torque, N·m, sample-major flat: `[sample * wheel_count + wheel]`.
    /// Empty == absent.
    pub wheel_torque_nm: Vec<f64>,
    /// Attitude-mode transitions on the run timeline.
    pub mode_transitions: Vec<ModeTransitionRecord>,
    /// Momentum desaturation events on the run timeline.
    pub desat_events: Vec<DesatEventRecord>,
}

impl AdcsTelemetryView {
    /// Check internal consistency (lengths, monotonic times, finite values).
    ///
    /// Enforced invariants:
    /// - `times_s` is non-empty, finite and strictly increasing;
    /// - `q_true_bi`, `q_ref_bi`, `omega_true_b_rad_s` are parallel to
    ///   `times_s` (required channels);
    /// - `omega_ref_b_rad_s`, `torque_cmd_b_nm`, `torque_achieved_b_nm`,
    ///   `mtq_dipole_cmd_b_a_m2` are parallel to `times_s` or empty (absent);
    /// - all quaternions are finite and unit within `1e-9`;
    /// - wheel channels have `len() * wheel_count` entries or are empty, and
    ///   must be empty when `wheel_count == 0`;
    /// - `mode_transitions` are sorted by `time_s`, lie within the sampled
    ///   time span and carry unit `q_from_bi`/`q_to_bi`;
    /// - `desat_events` are finite with `start_time_s < end_time_s` and
    ///   sorted by `start_time_s` (consumers such as the desat cadence
    ///   summary rely on chronological order).
    pub fn validate(&self) -> LeibnizResult<()> {
        let n = self.times_s.len();
        if n == 0 {
            return Err(LeibnizError::validation(
                "AdcsTelemetryView: times_s must be non-empty",
            ));
        }
        for (i, &t) in self.times_s.iter().enumerate() {
            if !t.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: times_s[{i}] = {t} must be finite",
                )));
            }
            if i > 0 && t <= self.times_s[i - 1] {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: times_s must be strictly increasing \
                     (times_s[{i}] = {t} <= times_s[{}] = {})",
                    i - 1,
                    self.times_s[i - 1],
                )));
            }
        }

        // Required sample channels are parallel to times_s; optional ones may
        // also be empty (channel absent).
        check_channel_len("q_true_bi", self.q_true_bi.len(), n, false)?;
        check_channel_len("q_ref_bi", self.q_ref_bi.len(), n, false)?;
        check_channel_len(
            "omega_true_b_rad_s",
            self.omega_true_b_rad_s.len(),
            n,
            false,
        )?;
        check_channel_len("omega_ref_b_rad_s", self.omega_ref_b_rad_s.len(), n, true)?;
        check_channel_len("torque_cmd_b_nm", self.torque_cmd_b_nm.len(), n, true)?;
        check_channel_len(
            "torque_achieved_b_nm",
            self.torque_achieved_b_nm.len(),
            n,
            true,
        )?;
        check_channel_len(
            "mtq_dipole_cmd_b_a_m2",
            self.mtq_dipole_cmd_b_a_m2.len(),
            n,
            true,
        )?;

        for (i, &q) in self.q_true_bi.iter().enumerate() {
            check_unit_quat("q_true_bi", i, q)?;
        }
        for (i, &q) in self.q_ref_bi.iter().enumerate() {
            check_unit_quat("q_ref_bi", i, q)?;
        }
        check_finite_vec3_channel("omega_true_b_rad_s", &self.omega_true_b_rad_s)?;
        check_finite_vec3_channel("omega_ref_b_rad_s", &self.omega_ref_b_rad_s)?;
        check_finite_vec3_channel("torque_cmd_b_nm", &self.torque_cmd_b_nm)?;
        check_finite_vec3_channel("torque_achieved_b_nm", &self.torque_achieved_b_nm)?;
        check_finite_vec3_channel("mtq_dipole_cmd_b_a_m2", &self.mtq_dipole_cmd_b_a_m2)?;

        // Wheel channels: sample-major flat, one column per wheel.
        if self.wheel_count == 0 {
            if !self.wheel_momentum_nms.is_empty() || !self.wheel_torque_nm.is_empty() {
                return Err(LeibnizError::validation(
                    "AdcsTelemetryView: wheel channels must be empty when \
                     wheel_count == 0",
                ));
            }
        } else {
            let expected = n * self.wheel_count;
            check_channel_len(
                "wheel_momentum_nms",
                self.wheel_momentum_nms.len(),
                expected,
                true,
            )?;
            check_channel_len(
                "wheel_torque_nm",
                self.wheel_torque_nm.len(),
                expected,
                true,
            )?;
        }
        check_finite_scalar_channel("wheel_momentum_nms", &self.wheel_momentum_nms)?;
        check_finite_scalar_channel("wheel_torque_nm", &self.wheel_torque_nm)?;

        // Mode transitions: sorted, on the sampled timeline, unit attitudes.
        // Range checks are written so that a NaN time_s also fails them.
        let t_first = self.times_s[0];
        let t_last = self.times_s[n - 1];
        for (i, record) in self.mode_transitions.iter().enumerate() {
            if !(record.time_s >= t_first && record.time_s <= t_last) {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: mode_transitions[{i}].time_s = {} is \
                     outside the sampled span [{t_first}, {t_last}]",
                    record.time_s,
                )));
            }
            // NaN times are already rejected by the span check above, so a
            // plain `<` comparison is exact here.
            if i > 0 && record.time_s < self.mode_transitions[i - 1].time_s {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: mode_transitions must be sorted by \
                     time_s (index {i})",
                )));
            }
            check_unit_quat("mode_transitions.q_from_bi", i, record.q_from_bi)?;
            check_unit_quat("mode_transitions.q_to_bi", i, record.q_to_bi)?;
        }

        // Desaturation events: finite with positive duration, sorted by
        // start time (the budgets desat-cadence summary differences
        // consecutive start times and assumes chronological order).
        for (i, event) in self.desat_events.iter().enumerate() {
            if !event.start_time_s.is_finite()
                || !event.end_time_s.is_finite()
                || !event.delta_momentum_nms.is_finite()
            {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: desat_events[{i}] must be finite",
                )));
            }
            if event.start_time_s >= event.end_time_s {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: desat_events[{i}] must satisfy \
                     start_time_s < end_time_s (got {} >= {})",
                    event.start_time_s, event.end_time_s,
                )));
            }
            // NaN start times are already rejected by the finiteness check
            // above (for both this event and its predecessor), so a plain
            // `<` comparison is exact here.
            if i > 0 && event.start_time_s < self.desat_events[i - 1].start_time_s {
                return Err(LeibnizError::validation(format!(
                    "AdcsTelemetryView: desat_events must be sorted by \
                     start_time_s (index {i})",
                )));
            }
        }

        Ok(())
    }

    /// Number of samples.
    pub fn len(&self) -> usize {
        self.times_s.len()
    }

    /// True when the view holds no samples.
    pub fn is_empty(&self) -> bool {
        self.times_s.is_empty()
    }

    /// Momentum of `wheel` at `sample`, N·m·s (sample-major flat indexing).
    ///
    /// Assumes [`Self::validate`] passed and the `wheel_momentum_nms` channel
    /// is present; performs plain indexing (panics on out-of-range indices).
    pub fn wheel_momentum_at(&self, sample: usize, wheel: usize) -> f64 {
        self.wheel_momentum_nms[sample * self.wheel_count + wheel]
    }

    /// Torque of `wheel` at `sample`, N·m (sample-major flat indexing).
    ///
    /// Assumes [`Self::validate`] passed and the `wheel_torque_nm` channel is
    /// present; performs plain indexing (panics on out-of-range indices).
    pub fn wheel_torque_at(&self, sample: usize, wheel: usize) -> f64 {
        self.wheel_torque_nm[sample * self.wheel_count + wheel]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::quaternion::QUAT_IDENTITY;

    /// Well-formed view with the required channels over `n` 1 s samples.
    fn base_view(n: usize) -> AdcsTelemetryView {
        AdcsTelemetryView {
            times_s: (0..n).map(|i| i as f64).collect(),
            q_true_bi: vec![QUAT_IDENTITY; n],
            q_ref_bi: vec![QUAT_IDENTITY; n],
            omega_true_b_rad_s: vec![[0.0; 3]; n],
            ..Default::default()
        }
    }

    fn assert_rejected(view: &AdcsTelemetryView, label: &str) {
        assert!(
            matches!(view.validate(), Err(LeibnizError::Validation(_))),
            "{label}: expected a validation error",
        );
    }

    #[test]
    fn validate_accepts_well_formed_three_sample_view() {
        base_view(3).validate().expect("well-formed view validates");
    }

    #[test]
    fn validate_rejects_malformed_views() {
        // Non-monotonic times.
        let mut view = base_view(3);
        view.times_s = vec![0.0, 2.0, 1.0];
        assert_rejected(&view, "non-monotonic times");

        // Repeated time (strictness).
        let mut view = base_view(3);
        view.times_s = vec![0.0, 1.0, 1.0];
        assert_rejected(&view, "repeated time");

        // Wrong q_true length.
        let mut view = base_view(3);
        view.q_true_bi.pop();
        assert_rejected(&view, "wrong q_true_bi length");

        // Non-unit quaternion.
        let mut view = base_view(3);
        view.q_true_bi[1] = [1.0, 0.1, 0.0, 0.0];
        assert_rejected(&view, "non-unit quaternion");

        // Wheel channel length not a multiple of wheel_count * samples.
        let mut view = base_view(3);
        view.wheel_count = 2;
        view.wheel_momentum_nms = vec![0.0; 5];
        assert_rejected(
            &view,
            "wheel_momentum len 5 with wheel_count 2 over 3 samples",
        );

        // Wheel data present with wheel_count == 0.
        let mut view = base_view(3);
        view.wheel_torque_nm = vec![0.0; 3];
        assert_rejected(&view, "wheel data with wheel_count 0");

        // Desat event with start >= end.
        let mut view = base_view(3);
        view.desat_events.push(DesatEventRecord {
            start_time_s: 2.0,
            end_time_s: 2.0,
            delta_momentum_nms: 0.1,
        });
        assert_rejected(&view, "desat start >= end");

        // Desat events out of chronological order (each event valid on its
        // own) must be rejected: cadence consumers difference consecutive
        // start times.
        let mut view = base_view(3);
        for start_time_s in [1.5, 0.5] {
            view.desat_events.push(DesatEventRecord {
                start_time_s,
                end_time_s: start_time_s + 0.25,
                delta_momentum_nms: 0.1,
            });
        }
        assert_rejected(&view, "unsorted desat events");

        // Mode transition outside the sampled span.
        let mut view = base_view(3);
        view.mode_transitions.push(ModeTransitionRecord {
            time_s: 5.0,
            from_mode: "hold".to_string(),
            to_mode: "slew".to_string(),
            q_from_bi: QUAT_IDENTITY,
            q_to_bi: QUAT_IDENTITY,
        });
        assert_rejected(&view, "mode transition out of span");

        // Unsorted mode transitions.
        let mut view = base_view(3);
        for time_s in [2.0, 1.0] {
            view.mode_transitions.push(ModeTransitionRecord {
                time_s,
                from_mode: "hold".to_string(),
                to_mode: "slew".to_string(),
                q_from_bi: QUAT_IDENTITY,
                q_to_bi: QUAT_IDENTITY,
            });
        }
        assert_rejected(&view, "unsorted mode transitions");

        // Empty view.
        assert_rejected(&AdcsTelemetryView::default(), "empty view");
    }

    #[test]
    fn wheel_accessors_use_sample_major_flat_indexing() {
        let mut view = base_view(2);
        view.wheel_count = 2;
        view.wheel_momentum_nms = vec![1.0, 2.0, 3.0, 4.0];
        view.wheel_torque_nm = vec![10.0, 20.0, 30.0, 40.0];
        view.validate().expect("wheel view validates");

        assert_eq!(view.wheel_momentum_at(1, 0), 3.0);
        assert_eq!(view.wheel_momentum_at(1, 1), 4.0);
        assert_eq!(view.wheel_momentum_at(0, 0), 1.0);
        assert_eq!(view.wheel_momentum_at(0, 1), 2.0);
        assert_eq!(view.wheel_torque_at(0, 1), 20.0);
        assert_eq!(view.wheel_torque_at(1, 0), 30.0);
    }
}
