//! Slew agility metrics over the frozen `AdcsTelemetryView` contract.
//!
//! Angles in rad, rates in rad/s, torques in N·m; quaternions scalar-first
//! Hamilton body->inertial per `crate::math::numerics::quaternion`.
//!
//! One [`SlewRecord`] is produced per entry of
//! `AdcsTelemetryView::mode_transitions`. For transition `k` at time `T_k`
//! the slew segment is the set of samples with `t` in `[T_k, T_{k+1})`
//! (the last segment runs through the final sample inclusive). All metrics of
//! a slew are computed strictly from the samples of its own segment.
//!
//! Attitude errors are recomputed here from `q_ref_bi`/`q_true_bi` via
//! [`quat_error`]/[`quat_angle`] so this module stays independent of the
//! pointing-metrics package.

use super::telemetry::AdcsTelemetryView;
use crate::{
    math::numerics::{
        math::norm3,
        quaternion::{quat_angle, quat_error},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Slew settling detection configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct AgilityConfig {
    /// Attitude error tolerance defining "settled", rad.
    pub settle_tolerance_rad: f64,
    /// Time the error must stay inside tolerance to count as settled, s.
    pub settle_hold_s: f64,
}

impl AgilityConfig {
    /// Structural validation: tolerance finite and > 0, hold finite and >= 0.
    fn validate(&self) -> LeibnizResult<()> {
        if !(self.settle_tolerance_rad.is_finite() && self.settle_tolerance_rad > 0.0) {
            return Err(LeibnizError::validation(format!(
                "AgilityConfig: settle_tolerance_rad must be finite and > 0, got {}",
                self.settle_tolerance_rad,
            )));
        }
        if !(self.settle_hold_s.is_finite() && self.settle_hold_s >= 0.0) {
            return Err(LeibnizError::validation(format!(
                "AgilityConfig: settle_hold_s must be finite and >= 0, got {}",
                self.settle_hold_s,
            )));
        }
        Ok(())
    }
}

/// Metrics for a single slew (one mode transition).
#[derive(Debug, Clone, PartialEq)]
pub struct SlewRecord {
    pub start_time_s: f64,
    pub from_mode: String,
    pub to_mode: String,
    /// Commanded rotation angle of the slew, rad.
    pub commanded_angle_rad: f64,
    /// Time until first entry into the settle tolerance, s.
    pub time_to_first_entry_s: Option<f64>,
    /// Time until settled (inside tolerance for the hold duration), s.
    pub settle_time_s: Option<f64>,
    /// Peak body rate during the slew, rad/s.
    pub peak_rate_rad_s: f64,
    /// Peak ACHIEVED torque during the slew, N·m: `max ‖torque_achieved_b_nm‖`
    /// over the segment (`None` when that channel is absent). Sourced from the
    /// achieved — not the commanded — torque channel, so under actuator
    /// saturation this reports what the actuators actually delivered.
    pub peak_torque_nm: Option<f64>,
    /// Peak attitude error after first tolerance entry, rad.
    pub post_entry_peak_error_rad: Option<f64>,
}

/// Aggregate slew agility report.
#[derive(Debug, Clone, PartialEq)]
pub struct AgilityReport {
    pub slews: Vec<SlewRecord>,
    pub max_settle_time_s: Option<f64>,
    pub mean_settle_time_s: Option<f64>,
}

/// Assess slew agility for every mode transition in the telemetry view.
///
/// Per slew segment (samples with `t` in `[T_k, T_{k+1})`, last segment
/// through the final sample inclusive):
///
/// - `commanded_angle_rad` is `quat_angle(quat_error(q_from_bi, q_to_bi))` of
///   the transition record — exact, independent of sampling.
/// - The error series is `θ_i = quat_angle(quat_error(q_ref_bi[i],
///   q_true_bi[i]))` over the segment samples.
/// - `time_to_first_entry_s` is the first sample time with
///   `θ <= settle_tolerance_rad`, minus `T_k`; `None` if never reached.
/// - `settle_time_s` is `t_s - T_k` for the earliest sample time `t_s` from
///   which every remaining segment sample stays within tolerance, provided at
///   least `settle_hold_s` of confirming data remains before the segment ends
///   (`t_s + settle_hold_s <= segment end time`). Re-excursions above
///   tolerance after a first entry therefore push settling later; `None` when
///   the error never holds or too little settled data remains (the hold
///   window must fit inside the segment).
/// - `peak_rate_rad_s` is the max of `‖omega_true_b_rad_s‖` over the segment.
/// - `peak_torque_nm` is the max of `‖torque_achieved_b_nm‖` over the segment
///   when that channel is present, else `None`.
/// - `post_entry_peak_error_rad` is the max `θ` over samples strictly after
///   the first-entry time (the overshoot indicator; a well-damped response
///   keeps it `<= settle_tolerance_rad`). `None` when there is no entry;
///   `0.0` when no samples follow the entry.
///
/// Report aggregates are the max/mean over the slews that settled (`None`
/// when none did). Zero transitions yield an empty report.
pub fn assess_agility(
    view: &AdcsTelemetryView,
    config: &AgilityConfig,
) -> LeibnizResult<AgilityReport> {
    view.validate()?;
    config.validate()?;

    let times = &view.times_s;
    let n = times.len();
    let torque_present = !view.torque_achieved_b_nm.is_empty();
    let mut slews = Vec::with_capacity(view.mode_transitions.len());

    for (k, rec) in view.mode_transitions.iter().enumerate() {
        // Segment sample index range [seg_begin, seg_end): t in [T_k, T_{k+1}),
        // last segment through the final sample inclusive.
        let seg_begin = times.partition_point(|&t| t < rec.time_s);
        let seg_end = view
            .mode_transitions
            .get(k + 1)
            .map_or(n, |next| times.partition_point(|&t| t < next.time_s));

        let commanded_angle_rad = quat_angle(quat_error(rec.q_from_bi, rec.q_to_bi));

        let theta: Vec<f64> = (seg_begin..seg_end)
            .map(|i| quat_angle(quat_error(view.q_ref_bi[i], view.q_true_bi[i])))
            .collect();

        let entry_offset = theta
            .iter()
            .position(|&th| th <= config.settle_tolerance_rad);
        let time_to_first_entry_s = entry_offset.map(|e| times[seg_begin + e] - rec.time_s);

        let settle_time_s = settle_time(times, &theta, seg_begin, rec.time_s, config);

        let peak_rate_rad_s = (seg_begin..seg_end)
            .map(|i| norm3(view.omega_true_b_rad_s[i]))
            .fold(0.0_f64, f64::max);

        let peak_torque_nm = torque_present.then(|| {
            (seg_begin..seg_end)
                .map(|i| norm3(view.torque_achieved_b_nm[i]))
                .fold(0.0_f64, f64::max)
        });

        let post_entry_peak_error_rad = entry_offset.map(|e| {
            let t_entry = times[seg_begin + e];
            (seg_begin..seg_end)
                .filter(|&i| times[i] > t_entry)
                .map(|i| theta[i - seg_begin])
                .fold(0.0_f64, f64::max)
        });

        slews.push(SlewRecord {
            start_time_s: rec.time_s,
            from_mode: rec.from_mode.clone(),
            to_mode: rec.to_mode.clone(),
            commanded_angle_rad,
            time_to_first_entry_s,
            settle_time_s,
            peak_rate_rad_s,
            peak_torque_nm,
            post_entry_peak_error_rad,
        });
    }

    let settled: Vec<f64> = slews.iter().filter_map(|s| s.settle_time_s).collect();
    let max_settle_time_s = if settled.is_empty() {
        None
    } else {
        Some(settled.iter().copied().fold(f64::NEG_INFINITY, f64::max))
    };
    let mean_settle_time_s = if settled.is_empty() {
        None
    } else {
        Some(settled.iter().sum::<f64>() / settled.len() as f64)
    };

    Ok(AgilityReport {
        slews,
        max_settle_time_s,
        mean_settle_time_s,
    })
}

/// Settle time of one segment, relative to the transition time.
///
/// `theta[j]` is the attitude error of global sample `seg_begin + j`. Finds
/// the earliest sample time `t_s` from which every remaining segment sample
/// is within tolerance and requires `t_s + settle_hold_s <= segment end
/// time`; returns `t_s - t_transition`, or `None` when no such time exists.
fn settle_time(
    times: &[f64],
    theta: &[f64],
    seg_begin: usize,
    t_transition: f64,
    config: &AgilityConfig,
) -> Option<f64> {
    if theta.is_empty() {
        return None;
    }
    let seg_end_time = times[seg_begin + theta.len() - 1];
    // Relative index of the first sample after the last out-of-tolerance one.
    let first_settled = theta
        .iter()
        .rposition(|&th| th > config.settle_tolerance_rad)
        .map_or(0, |j| j + 1);
    if first_settled >= theta.len() {
        return None; // Last sample still violates the tolerance.
    }
    let t_s = times[seg_begin + first_settled];
    if t_s + config.settle_hold_s <= seg_end_time {
        Some(t_s - t_transition)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::adcs::telemetry::ModeTransitionRecord,
        math::numerics::quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
    };

    const AXIS_X: [f64; 3] = [1.0, 0.0, 0.0];

    fn config(tol: f64, hold: f64) -> AgilityConfig {
        AgilityConfig {
            settle_tolerance_rad: tol,
            settle_hold_s: hold,
        }
    }

    fn transition(time_s: f64, q_from: Quat, q_to: Quat) -> ModeTransitionRecord {
        ModeTransitionRecord {
            time_s,
            from_mode: "idle".to_string(),
            to_mode: "target".to_string(),
            q_from_bi: q_from,
            q_to_bi: q_to,
        }
    }

    fn grid(n: usize, dt: f64) -> Vec<f64> {
        (0..n).map(|i| i as f64 * dt).collect()
    }

    /// Synthetic view with `q_ref = identity` and `q_true` rotated about the
    /// body x-axis by the prescribed per-sample error angle.
    fn view_from_errors(times: Vec<f64>, theta: &[f64]) -> AdcsTelemetryView {
        let n = times.len();
        assert_eq!(theta.len(), n);
        let q_true: Vec<Quat> = theta
            .iter()
            .map(|&th| quat_from_axis_angle(AXIS_X, th).unwrap())
            .collect();
        AdcsTelemetryView {
            times_s: times,
            q_true_bi: q_true,
            q_ref_bi: vec![QUAT_IDENTITY; n],
            omega_true_b_rad_s: vec![[0.0; 3]; n],
            ..Default::default()
        }
    }

    #[test]
    fn assess_agility_zero_transitions_returns_empty_report() {
        let view = view_from_errors(grid(4, 1.0), &[0.0; 4]);
        let report = assess_agility(&view, &config(1.0e-3, 2.0)).unwrap();
        assert!(report.slews.is_empty());
        assert_eq!(report.max_settle_time_s, None);
        assert_eq!(report.mean_settle_time_s, None);
    }

    #[test]
    fn assess_agility_commanded_angle_matches_transition_quaternions_exactly() {
        let mut view = view_from_errors(grid(2, 1.0), &[0.0, 0.0]);
        let q_to = quat_from_axis_angle([0.0, 1.0, 0.0], 0.5).unwrap();
        view.mode_transitions
            .push(transition(0.0, QUAT_IDENTITY, q_to));

        let report = assess_agility(&view, &config(1.0e-3, 0.0)).unwrap();
        assert_eq!(report.slews.len(), 1);
        let err = (report.slews[0].commanded_angle_rad - 0.5).abs();
        assert!(err <= 1.0e-12, "commanded angle error {err:e} > 1e-12");
    }

    #[test]
    fn assess_agility_exponential_decay_matches_analytic_entry_and_settle() {
        // theta(t) = theta0 * exp(-t / tau), dt = 0.05 s over 60 s.
        let dt = 0.05;
        let n = 1201;
        let times = grid(n, dt);
        let theta0 = 0.1;
        let tau = 5.0;
        let tol = 1.0e-3;
        let theta: Vec<f64> = times.iter().map(|&t| theta0 * (-t / tau).exp()).collect();
        let mut view = view_from_errors(times.clone(), &theta);
        view.mode_transitions.push(transition(
            0.0,
            QUAT_IDENTITY,
            quat_from_axis_angle(AXIS_X, theta0).unwrap(),
        ));

        let report = assess_agility(&view, &config(tol, 2.0)).unwrap();
        let slew = &report.slews[0];

        // Analytic entry t* = tau * ln(theta0 / tol) ~ 23.0259 s; the metric
        // must land on the first grid time >= t*.
        let t_star = tau * (theta0 / tol).ln();
        let expected_entry = times.iter().copied().find(|&t| t >= t_star).unwrap();
        let entry = slew.time_to_first_entry_s.unwrap();
        assert!(
            (entry - expected_entry).abs() <= 1.0e-12,
            "entry {entry} vs expected grid time {expected_entry}",
        );

        // Monotonic decay: settle coincides with first entry.
        let settle = slew.settle_time_s.unwrap();
        assert!(
            (settle - entry).abs() <= 1.0e-12,
            "settle {settle} vs entry {entry}",
        );

        // No overshoot for a monotonic decay.
        assert!(slew.post_entry_peak_error_rad.unwrap() <= tol);
    }

    #[test]
    fn assess_agility_re_excursion_delays_settle_and_sets_post_entry_peak() {
        // Enters tolerance at t = 10, re-exceeds to 4e-3 at t = 15 for 1 s,
        // then stays at 1e-4. Grid dt = 0.5 s over [0, 30].
        let dt = 0.5;
        let n = 61;
        let times = grid(n, dt);
        let tol = 1.0e-3;
        let theta: Vec<f64> = times
            .iter()
            .map(|&t| {
                if t < 10.0 {
                    0.05
                } else if t < 15.0 {
                    1.0e-4
                } else if t < 16.0 {
                    4.0e-3
                } else {
                    1.0e-4
                }
            })
            .collect();
        let mut view = view_from_errors(times.clone(), &theta);
        view.mode_transitions.push(transition(
            0.0,
            QUAT_IDENTITY,
            quat_from_axis_angle(AXIS_X, 0.05).unwrap(),
        ));

        let report = assess_agility(&view, &config(tol, 2.0)).unwrap();
        let slew = &report.slews[0];

        let entry = slew.time_to_first_entry_s.unwrap();
        assert!((entry - 10.0).abs() <= 1.0e-12, "entry {entry} != 10.0");

        // Expected settle from the constructed series: the first grid time
        // after the last out-of-tolerance sample (i.e. after the excursion),
        // from which the 2 s hold passes.
        let last_bad = theta.iter().rposition(|&th| th > tol).unwrap();
        let expected_settle = times[last_bad + 1];
        assert_eq!(expected_settle, 16.0);
        let settle = slew.settle_time_s.unwrap();
        assert!(
            (settle - expected_settle).abs() <= 1.0e-12,
            "settle {settle} != {expected_settle}",
        );

        let post = slew.post_entry_peak_error_rad.unwrap();
        assert!(
            (post - 4.0e-3).abs() <= 1.0e-12,
            "post-entry peak {post} != 4e-3",
        );
    }

    #[test]
    fn assess_agility_never_settling_and_short_hold_yield_none() {
        // Constant error above tolerance: both Option times None.
        let n = 21;
        let times = grid(n, 1.0);
        let theta = vec![0.05; n];
        let mut view = view_from_errors(times, &theta);
        for (i, w) in view.omega_true_b_rad_s.iter_mut().enumerate() {
            *w = [0.001 * i as f64, 0.0, 0.0];
        }
        view.mode_transitions.push(transition(
            0.0,
            QUAT_IDENTITY,
            quat_from_axis_angle(AXIS_X, 0.05).unwrap(),
        ));

        let report = assess_agility(&view, &config(1.0e-3, 2.0)).unwrap();
        let slew = &report.slews[0];
        assert_eq!(slew.time_to_first_entry_s, None);
        assert_eq!(slew.settle_time_s, None);
        assert_eq!(slew.post_entry_peak_error_rad, None);
        let expected_peak_rate = 0.001 * (n - 1) as f64;
        assert!(
            (slew.peak_rate_rad_s - expected_peak_rate).abs() <= 1.0e-12,
            "peak rate {} != {expected_peak_rate}",
            slew.peak_rate_rad_s,
        );
        assert_eq!(report.max_settle_time_s, None);
        assert_eq!(report.mean_settle_time_s, None);

        // Enters tolerance at t = 9 but only 1 s of data remains: a 5 s hold
        // window cannot fit inside the segment -> settle None.
        let n = 11;
        let times = grid(n, 1.0);
        let theta: Vec<f64> = (0..n).map(|i| if i < 9 { 0.05 } else { 1.0e-4 }).collect();
        let mut view = view_from_errors(times, &theta);
        view.mode_transitions.push(transition(
            0.0,
            QUAT_IDENTITY,
            quat_from_axis_angle(AXIS_X, 0.05).unwrap(),
        ));

        let report = assess_agility(&view, &config(1.0e-3, 5.0)).unwrap();
        let slew = &report.slews[0];
        assert!((slew.time_to_first_entry_s.unwrap() - 9.0).abs() <= 1.0e-12);
        assert_eq!(slew.settle_time_s, None);
    }

    #[test]
    fn assess_agility_two_transitions_split_segments_without_leakage() {
        // Slew 1 owns t in [0, 10), slew 2 owns t in [10, 20]. The slew-2
        // segment starts with out-of-tolerance samples and a higher rate, so
        // any leakage across T_2 = 10 would change slew-1's settle time
        // (through-end check would fail) and its peak rate.
        let n = 21;
        let times = grid(n, 1.0);
        let theta: Vec<f64> = (0..n)
            .map(|i| match i {
                0..=4 => 0.05,
                5..=9 => 1.0e-4,
                10..=12 => 0.05,
                _ => 1.0e-4,
            })
            .collect();
        let mut view = view_from_errors(times, &theta);
        for (i, w) in view.omega_true_b_rad_s.iter_mut().enumerate() {
            *w = if i < 10 {
                [0.02, 0.0, 0.0]
            } else {
                [0.03, 0.0, 0.0]
            };
        }
        let q_a = QUAT_IDENTITY;
        let q_b = quat_from_axis_angle(AXIS_X, 0.2).unwrap();
        let q_c = quat_from_axis_angle(AXIS_X, 0.7).unwrap();
        view.mode_transitions.push(ModeTransitionRecord {
            time_s: 0.0,
            from_mode: "idle".to_string(),
            to_mode: "scan".to_string(),
            q_from_bi: q_a,
            q_to_bi: q_b,
        });
        view.mode_transitions.push(ModeTransitionRecord {
            time_s: 10.0,
            from_mode: "scan".to_string(),
            to_mode: "map".to_string(),
            q_from_bi: q_b,
            q_to_bi: q_c,
        });

        let report = assess_agility(&view, &config(1.0e-3, 2.0)).unwrap();
        assert_eq!(report.slews.len(), 2);
        let s1 = &report.slews[0];
        let s2 = &report.slews[1];

        assert!((s1.commanded_angle_rad - 0.2).abs() <= 1.0e-12);
        assert!((s2.commanded_angle_rad - 0.5).abs() <= 1.0e-12);

        // Slew 1 settles at t = 5 only because the t = 10..12 excursion
        // belongs to slew 2's segment.
        assert!((s1.time_to_first_entry_s.unwrap() - 5.0).abs() <= 1.0e-12);
        assert!((s1.settle_time_s.unwrap() - 5.0).abs() <= 1.0e-12);
        // Slew 2 metrics are relative to T_2 = 10.
        assert!((s2.time_to_first_entry_s.unwrap() - 3.0).abs() <= 1.0e-12);
        assert!((s2.settle_time_s.unwrap() - 3.0).abs() <= 1.0e-12);

        assert!((s1.peak_rate_rad_s - 0.02).abs() <= 1.0e-12);
        assert!((s2.peak_rate_rad_s - 0.03).abs() <= 1.0e-12);

        // Hand values: settle times {5, 3} -> max 5, mean 4.
        assert!((report.max_settle_time_s.unwrap() - 5.0).abs() <= 1.0e-12);
        assert!((report.mean_settle_time_s.unwrap() - 4.0).abs() <= 1.0e-12);
    }

    #[test]
    fn assess_agility_peak_torque_follows_channel_presence() {
        let n = 6;
        let times = grid(n, 1.0);
        let theta = vec![0.05; n];
        let mut view = view_from_errors(times, &theta);
        view.mode_transitions.push(transition(
            0.0,
            QUAT_IDENTITY,
            quat_from_axis_angle(AXIS_X, 0.05).unwrap(),
        ));

        // Achieved channel absent (empty Vec) -> None, even when the
        // commanded-torque channel is populated: peak_torque_nm is defined
        // on the ACHIEVED torque.
        view.torque_cmd_b_nm = vec![[0.05, 0.0, 0.0]; n];
        let report = assess_agility(&view, &config(1.0e-3, 1.0)).unwrap();
        assert_eq!(report.slews[0].peak_torque_nm, None);

        // Achieved channel present -> Some(max ||tau_achieved||). The
        // commanded channel carries LARGER values (saturated actuator), and
        // must not leak into the metric.
        view.torque_achieved_b_nm = (0..n).map(|i| [0.0, 0.002 * i as f64, 0.0]).collect();
        let report = assess_agility(&view, &config(1.0e-3, 1.0)).unwrap();
        let expected = 0.002 * (n - 1) as f64;
        let peak = report.slews[0].peak_torque_nm.unwrap();
        assert!(
            (peak - expected).abs() <= 1.0e-12,
            "peak torque {peak} != {expected} (achieved channel)",
        );
    }

    #[test]
    fn assess_agility_rejects_invalid_config() {
        let view = view_from_errors(grid(2, 1.0), &[0.0, 0.0]);
        for bad in [
            config(0.0, 1.0),
            config(-1.0e-3, 1.0),
            config(f64::NAN, 1.0),
            config(1.0e-3, -1.0),
            config(1.0e-3, f64::NAN),
        ] {
            assert!(matches!(
                assess_agility(&view, &bad),
                Err(LeibnizError::Validation(_)),
            ));
        }
    }
}
