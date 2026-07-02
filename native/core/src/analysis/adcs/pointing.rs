//! Pointing accuracy and stability metrics over the frozen
//! `AdcsTelemetryView` contract.
//!
//! Angles in rad, rates in rad/s; quaternions scalar-first Hamilton
//! body->inertial per `crate::math::numerics::quaternion`.
//!
//! All metrics are pure, deterministic post-processing over the telemetry
//! view: no RNG, no FSW types.

use super::telemetry::AdcsTelemetryView;
use crate::{
    math::numerics::{
        math::{cross3, dot3, norm3, normalize3, scale3, sub3},
        quaternion::{quat_error, quat_rotate, quat_rotation_vector},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Unit-norm tolerance for configured direction vectors.
const UNIT_TOL: f64 = 1.0e-9;

/// Reference against which pointing error is measured.
///
/// `ModeTarget` and `TargetBody` references arrive with the guidance mode
/// timeline in M11; until then the commanded-attitude channel and fixed
/// inertial directions cover the M0 metric needs.
#[derive(Debug, Clone, PartialEq)]
pub enum PointingReference {
    /// Error relative to the commanded attitude channel (`q_ref_bi`).
    CommandedAttitude,
    /// Error of the boresight relative to a fixed inertial direction
    /// (unit vector, inertial frame).
    InertialDirection([f64; 3]),
}

/// Stability (jitter/drift) assessment configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct StabilityConfig {
    /// Sliding window length in seconds.
    pub window_s: f64,
    /// Optional windowed rate-RMS requirement, rad/s.
    pub max_rate_rms_rad_s: Option<f64>,
    /// Optional windowed drift requirement, rad.
    pub max_drift_rad: Option<f64>,
}

/// Pointing assessment configuration.
#[derive(Debug, Clone, PartialEq)]
pub struct PointingConfig {
    /// Payload boresight, unit vector in the body frame.
    pub boresight_b: [f64; 3],
    /// Reference the error is measured against.
    pub reference: PointingReference,
    /// Optional accuracy requirement, rad.
    pub accuracy_requirement_rad: Option<f64>,
    /// Optional stability assessment.
    pub stability: Option<StabilityConfig>,
}

/// Per-sample pointing error decomposition (rad).
///
/// For the [`PointingReference::CommandedAttitude`] reference the
/// decomposition satisfies `total² = cross² + about²` (Pythagorean split of
/// the rotation vector along / across the boresight).
#[derive(Debug, Clone, PartialEq)]
pub struct PointingSample {
    pub time_s: f64,
    pub total_error_rad: f64,
    pub cross_boresight_rad: f64,
    pub about_boresight_rad: f64,
}

/// Worst sliding-window statistic (window start time and value).
#[derive(Debug, Clone, PartialEq)]
pub struct WorstWindow {
    pub start_time_s: f64,
    pub value: f64,
}

/// Aggregate pointing accuracy/stability report.
#[derive(Debug, Clone, PartialEq)]
pub struct PointingReport {
    pub mean_rad: f64,
    pub rms_rad: f64,
    pub max_rad: f64,
    pub p95_rad: f64,
    /// Fraction of time compliant with the accuracy requirement, if one was set.
    pub compliant_fraction: Option<f64>,
    /// Contiguous compliant intervals as (start_s, end_s).
    pub compliance_intervals_s: Vec<(f64, f64)>,
    /// Worst windowed rate RMS (rad/s), if stability was assessed.
    pub worst_rate_rms: Option<WorstWindow>,
    /// Worst windowed drift (rad), if stability was assessed.
    pub worst_drift: Option<WorstWindow>,
    pub accuracy_pass: Option<bool>,
    pub stability_pass: Option<bool>,
}

/// Check that `v` is finite and unit within [`UNIT_TOL`], returning it
/// re-normalized to machine precision.
fn unit_checked(v: [f64; 3], name: &str) -> LeibnizResult<[f64; 3]> {
    let ok = v.iter().all(|c| c.is_finite()) && (norm3(v) - 1.0).abs() <= UNIT_TOL;
    if !ok {
        return Err(LeibnizError::validation(format!(
            "pointing: {name} = {v:?} must be a finite unit vector within {UNIT_TOL:e}",
        )));
    }
    normalize3(v)
        .ok_or_else(|| LeibnizError::validation(format!("pointing: {name} = {v:?} is degenerate")))
}

/// Validate the configuration; returns the normalized body boresight and,
/// for [`PointingReference::InertialDirection`], the normalized inertial
/// target direction (`None` for the commanded-attitude reference).
fn validate_config(config: &PointingConfig) -> LeibnizResult<([f64; 3], Option<[f64; 3]>)> {
    let boresight_b = unit_checked(config.boresight_b, "boresight_b")?;
    let direction_i = match config.reference {
        PointingReference::CommandedAttitude => None,
        PointingReference::InertialDirection(direction) => {
            Some(unit_checked(direction, "reference inertial direction")?)
        }
    };
    if let Some(requirement) = config.accuracy_requirement_rad
        && (!requirement.is_finite() || requirement <= 0.0)
    {
        return Err(LeibnizError::validation(format!(
            "pointing: accuracy_requirement_rad = {requirement} must be finite and > 0",
        )));
    }
    if let Some(stability) = &config.stability
        && (!stability.window_s.is_finite() || stability.window_s <= 0.0)
    {
        return Err(LeibnizError::validation(format!(
            "pointing: stability window_s = {} must be finite and > 0",
            stability.window_s,
        )));
    }
    Ok((boresight_b, direction_i))
}

/// Error series against validated inputs (`b_hat` unit body boresight,
/// `d_hat` unit inertial target direction for the direction reference).
fn error_series(
    view: &AdcsTelemetryView,
    b_hat: [f64; 3],
    d_hat: Option<[f64; 3]>,
) -> Vec<PointingSample> {
    let mut samples = Vec::with_capacity(view.len());
    match d_hat {
        // Commanded attitude: rotation vector of dq = q_ref⁻¹ ⊗ q_true in
        // the (reference) body frame, split along/across the boresight.
        // total² = cross² + about² by construction.
        None => {
            for i in 0..view.len() {
                let dq = quat_error(view.q_ref_bi[i], view.q_true_bi[i]);
                let phi = quat_rotation_vector(dq);
                let along = dot3(phi, b_hat);
                samples.push(PointingSample {
                    time_s: view.times_s[i],
                    total_error_rad: norm3(phi),
                    cross_boresight_rad: norm3(sub3(phi, scale3(b_hat, along))),
                    about_boresight_rad: along.abs(),
                });
            }
        }
        // Inertial direction: angle between the true inertial boresight and
        // the target direction. Roll about the boresight is unobservable
        // from a direction target, so about == 0 and cross == total.
        Some(d_hat) => {
            for i in 0..view.len() {
                let u = quat_rotate(view.q_true_bi[i], b_hat);
                let total = norm3(cross3(u, d_hat)).atan2(dot3(u, d_hat));
                samples.push(PointingSample {
                    time_s: view.times_s[i],
                    total_error_rad: total,
                    cross_boresight_rad: total,
                    about_boresight_rad: 0.0,
                });
            }
        }
    }
    samples
}

/// Per-sample pointing error series for the configured reference.
///
/// Validates the view and the configuration, then evaluates one
/// [`PointingSample`] per telemetry sample:
///
/// - [`PointingReference::CommandedAttitude`]: `dq = quat_error(q_ref, q_true)`,
///   `φ = quat_rotation_vector(dq)` (body frame), `total = ‖φ‖`,
///   `about = |φ·b̂|`, `cross = ‖φ − (φ·b̂)b̂‖`, so `total² = cross² + about²`.
/// - [`PointingReference::InertialDirection`]: `total = cross` is the angle
///   between the inertial boresight `quat_rotate(q_true, b̂)` and the target
///   direction; `about = 0` (roll about the boresight is unobservable).
pub fn pointing_error_series(
    view: &AdcsTelemetryView,
    config: &PointingConfig,
) -> LeibnizResult<Vec<PointingSample>> {
    view.validate()?;
    let (b_hat, d_hat) = validate_config(config)?;
    Ok(error_series(view, b_hat, d_hat))
}

/// Aggregate pointing accuracy/stability assessment.
///
/// Statistics over `total_error_rad`: time-weighted (trapezoidal) mean and
/// RMS over the sample grid — exact for non-uniform sampling, reducing to
/// the arithmetic forms on uniform grids (a single-sample view falls back
/// to the sample value) — plus the max and the nearest-rank p95
/// (`index = ceil(0.95 n) - 1` into the ascending sort of the samples).
///
/// Compliance (when `accuracy_requirement_rad` is set): a sample is
/// compliant iff its total error is `<= requirement`; compliant time sums
/// the gaps whose BOTH endpoints are compliant, and the fraction divides by
/// the total span, clamped to `[0, 1]` against floating-point accumulation
/// noise (needs >= 2 samples). `accuracy_pass` is true iff EVERY sample is
/// compliant (sample-level, not a float comparison of the accumulated
/// fraction). Intervals are maximal runs of consecutive compliant samples
/// (single-sample runs have zero length).
///
/// Stability (when `stability` is set): sliding windows anchored at each
/// sample `i` with `t_i + window_s <= t_last` covering samples with
/// `t_j ∈ [t_i, t_i + window_s]`; windows with < 2 samples are skipped.
/// Window rate RMS is `sqrt(mean ‖ω_true − ω_ref‖²)` (time-weighted
/// trapezoidal mean over the window; `ω_ref` treated as zero when the
/// channel is absent). Window drift is measured RELATIVE to the reference,
/// mirroring the `ω_ref` subtraction in the rate RMS: for the
/// [`PointingReference::CommandedAttitude`] reference it is the angle
/// between the error boresight `quat_rotate(quat_error(q_ref, q_true), b̂)`
/// at the first and last window samples (perfect tracking of a commanded
/// motion profile therefore yields zero drift); for the
/// [`PointingReference::InertialDirection`] reference the target direction
/// is fixed, so the drift is the angle between the absolute inertial
/// boresight at the window endpoints. When no window qualifies, `worst_*`
/// and `stability_pass` are `None`.
pub fn assess_pointing(
    view: &AdcsTelemetryView,
    config: &PointingConfig,
) -> LeibnizResult<PointingReport> {
    view.validate()?;
    let (b_hat, d_hat) = validate_config(config)?;
    let series = error_series(view, b_hat, d_hat);
    let n = series.len();

    // Basic statistics over the total error (n >= 1 after validate()).
    // Time-weighted (trapezoidal) mean/RMS so non-uniform sample grids do
    // not bias the averages; a single sample falls back to its own value.
    let mut max_rad = f64::NEG_INFINITY;
    for sample in &series {
        max_rad = max_rad.max(sample.total_error_rad);
    }
    let (mean_rad, rms_rad) = if n >= 2 {
        let mut integral = 0.0;
        let mut integral_sq = 0.0;
        for i in 0..n - 1 {
            let dt = series[i + 1].time_s - series[i].time_s;
            let a = series[i].total_error_rad;
            let b = series[i + 1].total_error_rad;
            integral += 0.5 * (a + b) * dt;
            integral_sq += 0.5 * (a * a + b * b) * dt;
        }
        let span = series[n - 1].time_s - series[0].time_s;
        (integral / span, (integral_sq / span).sqrt())
    } else {
        (series[0].total_error_rad, series[0].total_error_rad)
    };
    let mut sorted: Vec<f64> = series.iter().map(|s| s.total_error_rad).collect();
    sorted.sort_by(f64::total_cmp);
    let p95_index = ((0.95 * n as f64).ceil() as usize)
        .saturating_sub(1)
        .min(n - 1);
    let p95_rad = sorted[p95_index];

    // Accuracy compliance.
    let mut compliant_fraction = None;
    let mut compliance_intervals_s = Vec::new();
    let mut accuracy_pass = None;
    if let Some(requirement) = config.accuracy_requirement_rad {
        let compliant: Vec<bool> = series
            .iter()
            .map(|s| s.total_error_rad <= requirement)
            .collect();
        let mut i = 0;
        while i < n {
            if compliant[i] {
                let start = i;
                while i + 1 < n && compliant[i + 1] {
                    i += 1;
                }
                compliance_intervals_s.push((series[start].time_s, series[i].time_s));
            }
            i += 1;
        }
        if n >= 2 {
            let mut compliant_time = 0.0;
            for i in 0..n - 1 {
                if compliant[i] && compliant[i + 1] {
                    compliant_time += series[i + 1].time_s - series[i].time_s;
                }
            }
            let span = series[n - 1].time_s - series[0].time_s;
            // The gap sum and the span are different floating-point
            // expressions, so their ratio can exceed 1.0 by an ulp on
            // non-uniform grids: clamp to keep the [0, 1] invariant.
            compliant_fraction = Some((compliant_time / span).min(1.0));
            // The pass verdict is sample-level (never a float equality on
            // the accumulated fraction, which is off by an ulp on general
            // grids even for fully compliant runs).
            accuracy_pass = Some(compliant.iter().all(|&c| c));
        }
    }

    // Sliding-window stability.
    let mut worst_rate_rms: Option<WorstWindow> = None;
    let mut worst_drift: Option<WorstWindow> = None;
    let mut stability_pass = None;
    if let Some(stability) = &config.stability {
        let times = &view.times_s;
        let t_last = times[n - 1];
        let omega_ref_present = !view.omega_ref_b_rad_s.is_empty();
        // Squared rate error at sample j (ω_ref treated as zero when absent).
        let rate_err_sq = |j: usize| -> f64 {
            let omega_ref = if omega_ref_present {
                view.omega_ref_b_rad_s[j]
            } else {
                [0.0; 3]
            };
            let omega_err = sub3(view.omega_true_b_rad_s[j], omega_ref);
            dot3(omega_err, omega_err)
        };
        // Boresight the drift metric tracks: relative to the reference.
        // CommandedAttitude: the error boresight (drift of the true
        // boresight relative to the commanded one, mirroring the ω_ref
        // subtraction in the rate RMS). InertialDirection: the absolute
        // inertial boresight (the reference direction is fixed).
        let drift_boresight = |j: usize| -> [f64; 3] {
            match d_hat {
                Some(_) => quat_rotate(view.q_true_bi[j], b_hat),
                None => quat_rotate(quat_error(view.q_ref_bi[j], view.q_true_bi[j]), b_hat),
            }
        };
        // End index grows monotonically with the anchor (times increase).
        let mut end = 0usize;
        for start in 0..n {
            let t_end = times[start] + stability.window_s;
            if t_end > t_last {
                break;
            }
            end = end.max(start);
            while end + 1 < n && times[end + 1] <= t_end {
                end += 1;
            }
            if end == start {
                continue; // fewer than 2 samples in the window
            }

            // Time-weighted (trapezoidal) mean of ‖ω_err‖² over the window,
            // exact for non-uniform sample grids.
            let mut window_integral = 0.0;
            for j in start..end {
                let dt = times[j + 1] - times[j];
                window_integral += 0.5 * (rate_err_sq(j) + rate_err_sq(j + 1)) * dt;
            }
            let rate_rms = (window_integral / (times[end] - times[start])).sqrt();

            let u0 = drift_boresight(start);
            let u1 = drift_boresight(end);
            let drift = norm3(cross3(u0, u1)).atan2(dot3(u0, u1));

            // Keep the earliest anchor on ties (strict > replacement).
            if worst_rate_rms.as_ref().is_none_or(|w| rate_rms > w.value) {
                worst_rate_rms = Some(WorstWindow {
                    start_time_s: times[start],
                    value: rate_rms,
                });
            }
            if worst_drift.as_ref().is_none_or(|w| drift > w.value) {
                worst_drift = Some(WorstWindow {
                    start_time_s: times[start],
                    value: drift,
                });
            }
        }
        if worst_rate_rms.is_some() || worst_drift.is_some() {
            let mut pass = true;
            if let (Some(bound), Some(worst)) = (stability.max_rate_rms_rad_s, &worst_rate_rms) {
                pass &= worst.value <= bound;
            }
            if let (Some(bound), Some(worst)) = (stability.max_drift_rad, &worst_drift) {
                pass &= worst.value <= bound;
            }
            stability_pass = Some(pass);
        }
    }

    Ok(PointingReport {
        mean_rad,
        rms_rad,
        max_rad,
        p95_rad,
        compliant_fraction,
        compliance_intervals_s,
        worst_rate_rms,
        worst_drift,
        accuracy_pass,
        stability_pass,
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::math::numerics::quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle};

    fn view_with(
        times_s: Vec<f64>,
        q_true_bi: Vec<Quat>,
        q_ref_bi: Vec<Quat>,
    ) -> AdcsTelemetryView {
        let n = times_s.len();
        AdcsTelemetryView {
            times_s,
            q_true_bi,
            q_ref_bi,
            omega_true_b_rad_s: vec![[0.0; 3]; n],
            ..Default::default()
        }
    }

    fn commanded_config(boresight_b: [f64; 3]) -> PointingConfig {
        PointingConfig {
            boresight_b,
            reference: PointingReference::CommandedAttitude,
            accuracy_requirement_rad: None,
            stability: None,
        }
    }

    fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
        assert!(
            (actual - expected).abs() <= tol,
            "{label}: actual {actual:e}, expected {expected:e}, |err| = {:e} > {tol:e}",
            (actual - expected).abs(),
        );
    }

    fn assert_decomposition_invariant(series: &[PointingSample], tol: f64) {
        for (i, s) in series.iter().enumerate() {
            let lhs = s.total_error_rad * s.total_error_rad;
            let rhs = s.cross_boresight_rad * s.cross_boresight_rad
                + s.about_boresight_rad * s.about_boresight_rad;
            assert!(
                (lhs - rhs).abs() <= tol,
                "sample {i}: total² = {lhs:e} vs cross² + about² = {rhs:e}, \
                 |err| = {:e} > {tol:e}",
                (lhs - rhs).abs(),
            );
        }
    }

    // Test 3: constant cross-boresight offset, exact closed form.
    #[test]
    fn constant_offset_series_and_stats_match_closed_form() {
        let n = 100;
        let angle = 2.0e-3;
        let q_true = quat_from_axis_angle([1.0, 0.0, 0.0], angle).unwrap();
        let view = view_with(
            (0..n).map(|i| i as f64).collect(),
            vec![q_true; n],
            vec![QUAT_IDENTITY; n],
        );
        let config = commanded_config([0.0, 0.0, 1.0]);

        let series = pointing_error_series(&view, &config).unwrap();
        assert_eq!(series.len(), n);
        for (i, s) in series.iter().enumerate() {
            assert_close(s.total_error_rad, angle, 1.0e-12, &format!("total[{i}]"));
            assert_close(
                s.cross_boresight_rad,
                angle,
                1.0e-12,
                &format!("cross[{i}]"),
            );
            assert_close(s.about_boresight_rad, 0.0, 1.0e-12, &format!("about[{i}]"));
        }
        assert_decomposition_invariant(&series, 1.0e-15);

        let report = assess_pointing(&view, &config).unwrap();
        assert_close(report.mean_rad, angle, 1.0e-12, "mean");
        assert_close(report.rms_rad, angle, 1.0e-12, "rms");
        assert_close(report.max_rad, angle, 1.0e-12, "max");
        assert_close(report.p95_rad, angle, 1.0e-12, "p95");
        assert_eq!(report.compliant_fraction, None);
        assert_eq!(report.accuracy_pass, None);
        assert_eq!(report.stability_pass, None);
    }

    // Test 4: pure roll about the boresight, exact closed form.
    #[test]
    fn pure_boresight_roll_is_entirely_about_component() {
        let n = 10;
        let angle = 5.0e-3;
        let q_true = quat_from_axis_angle([0.0, 0.0, 1.0], angle).unwrap();
        let view = view_with(
            (0..n).map(|i| i as f64).collect(),
            vec![q_true; n],
            vec![QUAT_IDENTITY; n],
        );
        let config = commanded_config([0.0, 0.0, 1.0]);

        let series = pointing_error_series(&view, &config).unwrap();
        for (i, s) in series.iter().enumerate() {
            assert_close(
                s.about_boresight_rad,
                angle,
                1.0e-12,
                &format!("about[{i}]"),
            );
            assert_close(s.cross_boresight_rad, 0.0, 1.0e-12, &format!("cross[{i}]"));
        }
        assert_decomposition_invariant(&series, 1.0e-15);
    }

    // Test 5: sampled rectified sinusoid vs analytic statistics.
    #[test]
    fn sampled_sinusoid_stats_match_analytic_values() {
        let amplitude = 1.0e-2;
        let period_s = 100.0;
        let n = 10_000;
        let dt = 5.0 * period_s / n as f64; // exactly 5 periods
        let mut times_s = Vec::with_capacity(n);
        let mut q_true = Vec::with_capacity(n);
        for k in 0..n {
            let t = k as f64 * dt;
            let theta = amplitude * (2.0 * PI * t / period_s).sin().abs();
            times_s.push(t);
            q_true.push(quat_from_axis_angle([1.0, 0.0, 0.0], theta).unwrap());
        }
        let view = view_with(times_s, q_true, vec![QUAT_IDENTITY; n]);
        let report = assess_pointing(&view, &commanded_config([0.0, 0.0, 1.0])).unwrap();

        let rms_expected = amplitude / 2.0_f64.sqrt();
        assert!(
            (report.rms_rad - rms_expected).abs() / rms_expected <= 1.0e-3,
            "rms {:e} vs {rms_expected:e}",
            report.rms_rad,
        );
        assert!(
            (report.max_rad - amplitude).abs() / amplitude <= 1.0e-3,
            "max {:e} vs {amplitude:e}",
            report.max_rad,
        );
        let p95_expected = amplitude * (0.95 * PI / 2.0).sin();
        assert!(
            (report.p95_rad - p95_expected).abs() / p95_expected <= 2.0e-3,
            "p95 {:e} vs {p95_expected:e}",
            report.p95_rad,
        );
    }

    // Test 6: compliance step with an exact fraction and single interval.
    #[test]
    fn compliance_step_yields_exact_fraction_and_interval() {
        let n = 101;
        let q_small = quat_from_axis_angle([1.0, 0.0, 0.0], 1.0e-3).unwrap();
        let q_large = quat_from_axis_angle([1.0, 0.0, 0.0], 5.0e-3).unwrap();
        let q_true: Vec<Quat> = (0..n)
            .map(|i| if i < 50 { q_small } else { q_large })
            .collect();
        let view = view_with(
            (0..n).map(|i| i as f64).collect(),
            q_true,
            vec![QUAT_IDENTITY; n],
        );
        let mut config = commanded_config([0.0, 0.0, 1.0]);
        config.accuracy_requirement_rad = Some(2.0e-3);

        let report = assess_pointing(&view, &config).unwrap();
        assert_eq!(report.compliant_fraction, Some(49.0 / 100.0));
        assert_eq!(report.compliance_intervals_s, vec![(0.0, 49.0)]);
        assert_eq!(report.accuracy_pass, Some(false));
    }

    // Test 7: inertial-direction reference — spin cone geometry.
    #[test]
    fn inertial_direction_errors_match_cone_geometry() {
        let n = 50;
        let d_hat = [0.0, 0.0, 1.0];
        let times_s: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let q_true: Vec<Quat> = times_s
            .iter()
            .map(|&t| quat_from_axis_angle([0.0, 0.0, 1.0], 0.1 * t).unwrap())
            .collect();
        let view = view_with(times_s, q_true, vec![QUAT_IDENTITY; n]);

        // Boresight aligned with the spin/target axis: zero error throughout.
        let config = PointingConfig {
            boresight_b: [0.0, 0.0, 1.0],
            reference: PointingReference::InertialDirection(d_hat),
            accuracy_requirement_rad: None,
            stability: None,
        };
        let series = pointing_error_series(&view, &config).unwrap();
        for (i, s) in series.iter().enumerate() {
            assert_close(
                s.total_error_rad,
                0.0,
                1.0e-12,
                &format!("aligned total[{i}]"),
            );
            assert_eq!(s.about_boresight_rad, 0.0);
            assert_eq!(s.cross_boresight_rad, s.total_error_rad);
        }

        // Boresight offset by 3e-3 rad from the spin/target axis: the spin
        // sweeps a cone of constant half-angle 3e-3 around d_hat.
        let offset: f64 = 3.0e-3;
        let config = PointingConfig {
            boresight_b: [offset.sin(), 0.0, offset.cos()],
            reference: PointingReference::InertialDirection(d_hat),
            accuracy_requirement_rad: None,
            stability: None,
        };
        let series = pointing_error_series(&view, &config).unwrap();
        for (i, s) in series.iter().enumerate() {
            assert_close(
                s.total_error_rad,
                offset,
                1.0e-12,
                &format!("offset total[{i}]"),
            );
        }
    }

    // Test 8: constant-rate stability windows, exact closed forms. The
    // reference channel is held at identity while the true attitude drifts
    // away about body x, so the error boresight sweeps at rate omega and the
    // windowed drift closed form is omega * window.
    #[test]
    fn constant_rate_stability_windows_match_closed_form() {
        let omega = 1.0e-3; // rad/s about body x
        let n = 101; // 1 s sampling over 100 s
        let window_s = 10.0;
        let times_s: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let q_true: Vec<Quat> = times_s
            .iter()
            .map(|&t| quat_from_axis_angle([1.0, 0.0, 0.0], omega * t).unwrap())
            .collect();
        let mut view = view_with(times_s, q_true, vec![QUAT_IDENTITY; n]);
        view.omega_true_b_rad_s = vec![[omega, 0.0, 0.0]; n];

        let mut config = commanded_config([0.0, 0.0, 1.0]);
        config.stability = Some(StabilityConfig {
            window_s,
            max_rate_rms_rad_s: Some(2.0e-3),
            max_drift_rad: Some(2.0e-2),
        });

        let report = assess_pointing(&view, &config).unwrap();
        let worst_rate = report.worst_rate_rms.expect("rate windows evaluated");
        let worst_drift = report.worst_drift.expect("drift windows evaluated");
        assert_close(worst_rate.value, omega, 1.0e-12, "worst rate RMS");
        assert_close(worst_drift.value, omega * window_s, 1.0e-9, "worst drift");
        // The window sums are bitwise identical across anchors, so the
        // earliest anchor wins the strict-> tie break for the rate RMS.
        // (Drift anchors may differ by ulps between windows, so only the
        // anchor range is checked there.)
        assert_eq!(worst_rate.start_time_s, 0.0);
        assert!(
            (0.0..=90.0).contains(&worst_drift.start_time_s),
            "drift anchor {} outside valid anchor range",
            worst_drift.start_time_s,
        );
        assert_eq!(report.stability_pass, Some(true));

        // Tighten the drift bound below the achieved drift: fail.
        config.stability = Some(StabilityConfig {
            window_s,
            max_rate_rms_rad_s: Some(2.0e-3),
            max_drift_rad: Some(5.0e-3),
        });
        let report = assess_pointing(&view, &config).unwrap();
        assert_eq!(report.stability_pass, Some(false));
    }

    // Drift is measured relative to the commanded reference: a perfectly
    // tracked commanded-motion profile (q_true == q_ref rotating at orbital
    // rate, omega_true == omega_ref) must report zero drift and zero rate
    // RMS, passing arbitrarily tight stability bounds. Guards against
    // grading the guidance profile instead of the pointing stability.
    #[test]
    fn perfect_tracking_of_commanded_motion_has_zero_drift_and_rate_rms() {
        let omega = 1.1e-3; // rad/s, orbital-rate-like commanded motion
        let n = 101;
        let times_s: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let q_cmd: Vec<Quat> = times_s
            .iter()
            .map(|&t| quat_from_axis_angle([1.0, 0.0, 0.0], omega * t).unwrap())
            .collect();
        let mut view = view_with(times_s, q_cmd.clone(), q_cmd);
        view.omega_true_b_rad_s = vec![[omega, 0.0, 0.0]; n];
        view.omega_ref_b_rad_s = vec![[omega, 0.0, 0.0]; n];

        let mut config = commanded_config([0.0, 0.0, 1.0]);
        config.stability = Some(StabilityConfig {
            window_s: 10.0,
            max_rate_rms_rad_s: Some(1.0e-9),
            max_drift_rad: Some(1.0e-9),
        });

        let report = assess_pointing(&view, &config).unwrap();
        let worst_rate = report.worst_rate_rms.expect("rate windows evaluated");
        let worst_drift = report.worst_drift.expect("drift windows evaluated");
        assert_close(worst_rate.value, 0.0, 1.0e-12, "perfect-tracking rate RMS");
        assert_close(worst_drift.value, 0.0, 1.0e-10, "perfect-tracking drift");
        assert_eq!(report.stability_pass, Some(true));
    }

    // For the inertial-direction reference the target direction is fixed, so
    // the drift IS the absolute inertial boresight motion.
    #[test]
    fn inertial_direction_reference_drift_is_absolute_boresight_motion() {
        let omega = 1.0e-3; // rad/s about body x
        let window_s = 10.0;
        let n = 101;
        let times_s: Vec<f64> = (0..n).map(|i| i as f64).collect();
        let q_true: Vec<Quat> = times_s
            .iter()
            .map(|&t| quat_from_axis_angle([1.0, 0.0, 0.0], omega * t).unwrap())
            .collect();
        let mut view = view_with(times_s, q_true.clone(), q_true);
        view.omega_true_b_rad_s = vec![[omega, 0.0, 0.0]; n];

        let config = PointingConfig {
            boresight_b: [0.0, 0.0, 1.0],
            reference: PointingReference::InertialDirection([0.0, 0.0, 1.0]),
            accuracy_requirement_rad: None,
            stability: Some(StabilityConfig {
                window_s,
                max_rate_rms_rad_s: None,
                max_drift_rad: None,
            }),
        };
        let report = assess_pointing(&view, &config).unwrap();
        let worst_drift = report.worst_drift.expect("drift windows evaluated");
        assert_close(
            worst_drift.value,
            omega * window_s,
            1.0e-9,
            "inertial-direction absolute drift",
        );
    }

    // Non-uniform sample grid: mean/RMS and the window rate RMS must be
    // time-weighted (trapezoidal), not biased arithmetic sample means.
    #[test]
    fn non_uniform_grid_statistics_are_time_weighted() {
        // times [0, 1, 10]: theta = 1e-3 on [0, 1], ramping to 3e-3 at 10 s.
        let theta = [1.0e-3, 1.0e-3, 3.0e-3];
        let times_s = vec![0.0, 1.0, 10.0];
        let q_true: Vec<Quat> = theta
            .iter()
            .map(|&th| quat_from_axis_angle([1.0, 0.0, 0.0], th).unwrap())
            .collect();
        let mut view = view_with(times_s, q_true, vec![QUAT_IDENTITY; 3]);
        view.omega_true_b_rad_s = [1.0e-3, 1.0e-3, 3.0e-3].map(|w| [w, 0.0, 0.0]).to_vec();

        let mut config = commanded_config([0.0, 0.0, 1.0]);
        config.stability = Some(StabilityConfig {
            window_s: 10.0,
            max_rate_rms_rad_s: None,
            max_drift_rad: None,
        });
        let report = assess_pointing(&view, &config).unwrap();

        // Trapezoid: mean = (0.5*(1+1)*1 + 0.5*(1+3)*9) * 1e-3 / 10 = 1.9e-3;
        // an unweighted sample mean would give 5/3 * 1e-3 instead.
        assert_close(report.mean_rad, 1.9e-3, 1.0e-12, "time-weighted mean");
        // Trapezoid of theta^2: (0.5*(1+1)*1 + 0.5*(1+9)*9) * 1e-6 / 10 = 4.6e-6.
        assert_close(
            report.rms_rad,
            4.6e-6_f64.sqrt(),
            1.0e-12,
            "time-weighted rms",
        );

        // The single qualifying window [0, 10] gets the same trapezoidal
        // weighting for the rate RMS.
        let worst_rate = report.worst_rate_rms.expect("rate window evaluated");
        assert_close(
            worst_rate.value,
            4.6e-6_f64.sqrt(),
            1.0e-12,
            "time-weighted window rate RMS",
        );
        // Error-boresight drift between t = 0 and t = 10: 3e-3 - 1e-3.
        let worst_drift = report.worst_drift.expect("drift window evaluated");
        assert_close(worst_drift.value, 2.0e-3, 1.0e-9, "window drift");
    }

    // A fully compliant run on an irregular (accumulated-tick) grid must
    // report accuracy_pass = Some(true) with a fraction inside [0, 1]:
    // the verdict is sample-level, never a float equality on the
    // accumulated time fraction. Both grids below make the gap sum and the
    // span differ in the last ulp (ratio 0.9999999999999998 for the first,
    // 1.0000000000000002 for the second), so a `fraction == 1.0` pass check
    // and an unclamped fraction would each fail one of them.
    #[test]
    fn fully_compliant_non_uniform_grid_passes_accuracy_exactly() {
        for (n, dt) in [(771_usize, 0.7_f64), (1385, 0.1)] {
            let mut times_s = Vec::with_capacity(n);
            let mut t = 72.651; // accumulated ticks from a non-zero epoch
            for _ in 0..n {
                times_s.push(t);
                t += dt;
            }
            let q_true = quat_from_axis_angle([1.0, 0.0, 0.0], 1.0e-4).unwrap();
            let view = view_with(times_s, vec![q_true; n], vec![QUAT_IDENTITY; n]);

            let mut config = commanded_config([0.0, 0.0, 1.0]);
            config.accuracy_requirement_rad = Some(1.0e-3); // every sample compliant

            let report = assess_pointing(&view, &config).unwrap();
            assert_eq!(
                report.accuracy_pass,
                Some(true),
                "grid (n = {n}, dt = {dt}): fully compliant run must pass",
            );
            let fraction = report.compliant_fraction.expect("fraction computed");
            assert!(
                (0.0..=1.0).contains(&fraction),
                "grid (n = {n}, dt = {dt}): compliant_fraction {fraction} outside [0, 1]",
            );
            assert!(
                fraction >= 1.0 - 1.0e-12,
                "grid (n = {n}, dt = {dt}): compliant_fraction {fraction} not ~1 \
                 for a fully compliant run",
            );
        }
    }

    // Test 9: error paths.
    #[test]
    fn invalid_configs_and_views_are_rejected() {
        let n = 3;
        let view = view_with(
            (0..n).map(|i| i as f64).collect(),
            vec![QUAT_IDENTITY; n],
            vec![QUAT_IDENTITY; n],
        );

        // Non-unit boresight.
        let config = commanded_config([0.0, 0.0, 2.0]);
        assert!(matches!(
            pointing_error_series(&view, &config),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            assess_pointing(&view, &config),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-unit inertial direction.
        let config = PointingConfig {
            boresight_b: [0.0, 0.0, 1.0],
            reference: PointingReference::InertialDirection([0.0, 0.5, 0.0]),
            accuracy_requirement_rad: None,
            stability: None,
        };
        assert!(matches!(
            pointing_error_series(&view, &config),
            Err(LeibnizError::Validation(_)),
        ));

        // window_s == 0.
        let mut config = commanded_config([0.0, 0.0, 1.0]);
        config.stability = Some(StabilityConfig {
            window_s: 0.0,
            max_rate_rms_rad_s: None,
            max_drift_rad: None,
        });
        assert!(matches!(
            assess_pointing(&view, &config),
            Err(LeibnizError::Validation(_)),
        ));

        // Empty view.
        let config = commanded_config([0.0, 0.0, 1.0]);
        assert!(matches!(
            assess_pointing(&AdcsTelemetryView::default(), &config),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            pointing_error_series(&AdcsTelemetryView::default(), &config),
            Err(LeibnizError::Validation(_)),
        ));
    }
}
