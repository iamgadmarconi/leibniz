//! Wheel momentum/torque/power budgets and desaturation summaries over the
//! frozen `AdcsTelemetryView` contract.
//!
//! Units: momentum N·m·s, torque N·m, power W, inertia kg·m².
//!
//! RCS (thruster) budget metrics — on-time, propellant/Δv usage — are
//! deferred to M3+, when RCS channels exist in the telemetry contract; the
//! M0 view carries only wheel and desaturation data.

use super::telemetry::{AdcsTelemetryView, DesatEventRecord};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Wheel electrical power model parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct WheelPowerParams {
    /// Electromechanical efficiency in (0, 1].
    pub efficiency: f64,
    /// Idle power draw per wheel, W.
    pub idle_w: f64,
}

/// Per-wheel budget limits and power model (indices parallel the wheel
/// columns of the telemetry view; empty Vec == limit not specified).
///
/// Deliberately plain numbers rather than `mission::attitude` specs: the
/// M4+ service layer will map `ReactionWheelSpec` into this config, keeping
/// the M0 metric packages decoupled from hardware-spec types.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WheelBudgetConfig {
    /// Per-wheel momentum capacity, N·m·s.
    pub max_momentum_nms: Vec<f64>,
    /// Per-wheel torque capacity, N·m.
    pub max_torque_nm: Vec<f64>,
    /// Per-wheel rotor inertia, kg·m².
    pub wheel_inertia_kg_m2: Vec<f64>,
    /// Optional power model.
    pub power: Option<WheelPowerParams>,
}

impl WheelBudgetConfig {
    /// Structural validation against the view's wheel count: every limit Vec
    /// is either empty (capability unknown) or exactly `wheel_count` long
    /// with finite positive entries; power parameters, when given, must have
    /// efficiency in (0, 1] and a finite non-negative idle draw.
    fn validate(&self, wheel_count: usize) -> LeibnizResult<()> {
        validate_limit_vec("max_momentum_nms", &self.max_momentum_nms, wheel_count)?;
        validate_limit_vec("max_torque_nm", &self.max_torque_nm, wheel_count)?;
        validate_limit_vec(
            "wheel_inertia_kg_m2",
            &self.wheel_inertia_kg_m2,
            wheel_count,
        )?;
        if let Some(power) = &self.power {
            if !(power.efficiency.is_finite() && power.efficiency > 0.0 && power.efficiency <= 1.0)
            {
                return Err(LeibnizError::validation(format!(
                    "WheelBudgetConfig: power.efficiency must be finite and in (0, 1], got {}",
                    power.efficiency,
                )));
            }
            if !(power.idle_w.is_finite() && power.idle_w >= 0.0) {
                return Err(LeibnizError::validation(format!(
                    "WheelBudgetConfig: power.idle_w must be finite and >= 0, got {}",
                    power.idle_w,
                )));
            }
        }
        Ok(())
    }
}

fn validate_limit_vec(name: &str, values: &[f64], wheel_count: usize) -> LeibnizResult<()> {
    if values.is_empty() {
        return Ok(());
    }
    if values.len() != wheel_count {
        return Err(LeibnizError::validation(format!(
            "WheelBudgetConfig: {name} must be empty or exactly wheel_count ({wheel_count}) \
             long, got length {}",
            values.len(),
        )));
    }
    for (wheel, &value) in values.iter().enumerate() {
        if !(value.is_finite() && value > 0.0) {
            return Err(LeibnizError::validation(format!(
                "WheelBudgetConfig: {name}[{wheel}] must be finite and > 0, got {value}",
            )));
        }
    }
    Ok(())
}

/// Budget report for a single wheel.
#[derive(Debug, Clone, PartialEq)]
pub struct WheelBudgetReport {
    pub peak_momentum_nms: f64,
    /// Peak momentum as a fraction of capacity, if a capacity was given.
    pub peak_momentum_fraction: Option<f64>,
    pub torque_rms_nm: f64,
    pub torque_peak_nm: f64,
    /// Total time spent at/above momentum capacity, s.
    pub saturated_time_s: f64,
    /// Number of distinct saturation episodes.
    pub saturation_events: usize,
    pub mean_power_w: Option<f64>,
    pub peak_power_w: Option<f64>,
}

/// Summary of momentum desaturation activity.
#[derive(Debug, Clone, PartialEq)]
pub struct DesatSummary {
    pub count: usize,
    /// Mean interval between desaturation events, s (None for < 2 events).
    pub mean_interval_s: Option<f64>,
    /// Total momentum removed across events, N·m·s.
    pub total_delta_momentum_nms: f64,
}

/// Aggregate wheel/desat budget report.
#[derive(Debug, Clone, PartialEq)]
pub struct BudgetReport {
    pub per_wheel: Vec<WheelBudgetReport>,
    pub desat: DesatSummary,
    /// Peak RSS of the wheel momentum vector across samples, N·m·s.
    pub total_momentum_rss_peak_nms: f64,
}

/// Assess wheel momentum/torque/power budgets and desaturation cadence.
///
/// Requires the `wheel_momentum_nms` channel when `wheel_count > 0`
/// (validation error otherwise). The `wheel_torque_nm` channel may be absent,
/// in which case the torque metrics are `0.0` and power is `None`.
///
/// Per wheel `w` over samples `i` (`h` = momentum, `τ` = torque):
///
/// - `peak_momentum_nms = max |h|`; `peak_momentum_fraction` divides by
///   `max_momentum_nms[w]` when capacities were given, else `None`.
/// - `torque_rms_nm = sqrt(mean τ²)` using the time-weighted (trapezoidal)
///   mean over `times_s`, which is exact for the non-uniform sample grids
///   the telemetry contract allows (a single-sample view falls back to
///   `|τ_0|`); `torque_peak_nm = max |τ|`.
/// - Saturation against `max_momentum_nms[w]` (when given, else `0.0`/`0`
///   events): a sample is saturated iff `|h| >= cap`; `saturated_time_s` is
///   the sum of `t_{i+1} - t_i` over consecutive sample pairs with both
///   endpoints saturated, and `saturation_events` counts maximal runs of
///   saturated samples.
/// - Power (only when `config.power` is `Some`, `wheel_inertia_kg_m2` is
///   non-empty, and the torque channel is present): wheel speed
///   `ω_w = h / inertia[w]` (rad/s), `P = |τ · ω_w| / efficiency + idle_w`;
///   mean is the time-weighted (trapezoidal) mean over `times_s` (single
///   sample: the sample value), peak the max.
/// - `total_momentum_rss_peak_nms = max_i sqrt(Σ_w h²)` — an axis-agnostic
///   RSS aggregate: the M0 telemetry carries no wheel spin axes, so the true
///   vector momentum arrives with the M3 dynamics work.
/// - Desat summary: event count, mean interval between consecutive event
///   start times (`None` for < 2 events), and `Σ |delta_momentum_nms|`.
pub fn assess_budgets(
    view: &AdcsTelemetryView,
    config: &WheelBudgetConfig,
) -> LeibnizResult<BudgetReport> {
    view.validate()?;
    let wheel_count = view.wheel_count;
    config.validate(wheel_count)?;
    if wheel_count > 0 && view.wheel_momentum_nms.is_empty() {
        return Err(LeibnizError::validation(
            "assess_budgets: wheel_momentum_nms channel is required when wheel_count > 0",
        ));
    }

    let n = view.len();
    let momentum_present = !view.wheel_momentum_nms.is_empty();

    let per_wheel = (0..wheel_count)
        .map(|wheel| assess_wheel(view, config, wheel))
        .collect();

    let total_momentum_rss_peak_nms = if wheel_count > 0 && momentum_present {
        (0..n)
            .map(|i| {
                (0..wheel_count)
                    .map(|w| {
                        let h = view.wheel_momentum_at(i, w);
                        h * h
                    })
                    .sum::<f64>()
                    .sqrt()
            })
            .fold(0.0_f64, f64::max)
    } else {
        0.0
    };

    Ok(BudgetReport {
        per_wheel,
        desat: summarize_desat(&view.desat_events),
        total_momentum_rss_peak_nms,
    })
}

/// Budget metrics for a single wheel column of the view.
fn assess_wheel(
    view: &AdcsTelemetryView,
    config: &WheelBudgetConfig,
    wheel: usize,
) -> WheelBudgetReport {
    let n = view.len();
    let torque_present = !view.wheel_torque_nm.is_empty();

    let peak_momentum_nms = (0..n)
        .map(|i| view.wheel_momentum_at(i, wheel).abs())
        .fold(0.0_f64, f64::max);
    let peak_momentum_fraction = (!config.max_momentum_nms.is_empty())
        .then(|| peak_momentum_nms / config.max_momentum_nms[wheel]);

    // Time-weighted (trapezoidal) mean of τ² for the RMS: exact for the
    // non-uniform sample grids the telemetry contract allows.
    let (torque_rms_nm, torque_peak_nm) = if torque_present && n > 0 {
        let mut peak = 0.0_f64;
        for i in 0..n {
            peak = peak.max(view.wheel_torque_at(i, wheel).abs());
        }
        let rms = if n >= 2 {
            let mut integral_sq = 0.0;
            for i in 0..n - 1 {
                let a = view.wheel_torque_at(i, wheel);
                let b = view.wheel_torque_at(i + 1, wheel);
                integral_sq += 0.5 * (a * a + b * b) * (view.times_s[i + 1] - view.times_s[i]);
            }
            (integral_sq / (view.times_s[n - 1] - view.times_s[0])).sqrt()
        } else {
            view.wheel_torque_at(0, wheel).abs()
        };
        (rms, peak)
    } else {
        (0.0, 0.0)
    };

    let mut saturated_time_s = 0.0;
    let mut saturation_events = 0_usize;
    if !config.max_momentum_nms.is_empty() {
        let cap = config.max_momentum_nms[wheel];
        let mut prev_saturated = false;
        for i in 0..n {
            let saturated = view.wheel_momentum_at(i, wheel).abs() >= cap;
            if saturated {
                if !prev_saturated {
                    saturation_events += 1;
                } else {
                    saturated_time_s += view.times_s[i] - view.times_s[i - 1];
                }
            }
            prev_saturated = saturated;
        }
    }

    let mut mean_power_w = None;
    let mut peak_power_w = None;
    if let Some(power) = &config.power
        && !config.wheel_inertia_kg_m2.is_empty()
        && torque_present
        && n > 0
    {
        let inertia = config.wheel_inertia_kg_m2[wheel];
        let power_at = |i: usize| -> f64 {
            let omega_wheel = view.wheel_momentum_at(i, wheel) / inertia;
            (view.wheel_torque_at(i, wheel) * omega_wheel).abs() / power.efficiency + power.idle_w
        };
        let mut peak = f64::NEG_INFINITY;
        for i in 0..n {
            peak = peak.max(power_at(i));
        }
        // Time-weighted (trapezoidal) mean: exact for non-uniform grids.
        let mean = if n >= 2 {
            let mut integral = 0.0;
            for i in 0..n - 1 {
                integral +=
                    0.5 * (power_at(i) + power_at(i + 1)) * (view.times_s[i + 1] - view.times_s[i]);
            }
            integral / (view.times_s[n - 1] - view.times_s[0])
        } else {
            power_at(0)
        };
        mean_power_w = Some(mean);
        peak_power_w = Some(peak);
    }

    WheelBudgetReport {
        peak_momentum_nms,
        peak_momentum_fraction,
        torque_rms_nm,
        torque_peak_nm,
        saturated_time_s,
        saturation_events,
        mean_power_w,
        peak_power_w,
    }
}

/// Desaturation cadence summary over the event log.
fn summarize_desat(events: &[DesatEventRecord]) -> DesatSummary {
    let count = events.len();
    let mean_interval_s = if count >= 2 {
        let sum: f64 = events
            .windows(2)
            .map(|pair| pair[1].start_time_s - pair[0].start_time_s)
            .sum();
        Some(sum / (count - 1) as f64)
    } else {
        None
    };
    let total_delta_momentum_nms = events.iter().map(|e| e.delta_momentum_nms.abs()).sum();
    DesatSummary {
        count,
        mean_interval_s,
        total_delta_momentum_nms,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::math::numerics::quaternion::QUAT_IDENTITY;

    fn grid(n: usize, dt: f64) -> Vec<f64> {
        (0..n).map(|i| i as f64 * dt).collect()
    }

    /// Minimal valid view: identity attitudes, zero rates, `wheel_count`
    /// wheels with all wheel channels left absent (to be filled per test).
    fn base_view(times: Vec<f64>, wheel_count: usize) -> AdcsTelemetryView {
        let n = times.len();
        AdcsTelemetryView {
            times_s: times,
            q_true_bi: vec![QUAT_IDENTITY; n],
            q_ref_bi: vec![QUAT_IDENTITY; n],
            omega_true_b_rad_s: vec![[0.0; 3]; n],
            wheel_count,
            ..Default::default()
        }
    }

    #[test]
    fn assess_budgets_sinusoid_momentum_peak_and_fraction() {
        // h(t) = H sin(2 pi t / T) with integer samples per quarter period so
        // a grid point hits the crest exactly.
        let amplitude = 0.8;
        let period = 4.0;
        let dt = 0.25;
        let n = 17; // one full period, endpoints included
        let times = grid(n, dt);
        let mut view = base_view(times.clone(), 1);
        view.wheel_momentum_nms = times
            .iter()
            .map(|&t| amplitude * (2.0 * PI * t / period).sin())
            .collect();

        let config = WheelBudgetConfig {
            max_momentum_nms: vec![1.0],
            ..Default::default()
        };
        let report = assess_budgets(&view, &config).unwrap();
        let wheel = &report.per_wheel[0];
        assert!(
            (wheel.peak_momentum_nms - amplitude).abs() <= 1.0e-12,
            "peak momentum {} != {amplitude}",
            wheel.peak_momentum_nms,
        );
        assert!(
            (wheel.peak_momentum_fraction.unwrap() - 0.8).abs() <= 1.0e-12,
            "fraction {:?} != 0.8",
            wheel.peak_momentum_fraction,
        );
        // Never reaches the 1.0 N·m·s cap.
        assert_eq!(wheel.saturation_events, 0);
        assert_eq!(wheel.saturated_time_s, 0.0);

        // Capacity unknown (empty cap vec) -> fraction None.
        let report = assess_budgets(&view, &WheelBudgetConfig::default()).unwrap();
        assert_eq!(report.per_wheel[0].peak_momentum_fraction, None);
    }

    #[test]
    fn assess_budgets_torque_rms_matches_sinusoid_closed_form() {
        // tau(t) = A sin(2 pi t / T), 10_000 samples over exactly 5 periods
        // (endpoint excluded so no period is double-counted).
        let amplitude = 0.02;
        let period = 2.0;
        let total = 10.0;
        let n = 10_000;
        let dt = total / n as f64;
        let times = grid(n, dt);
        let mut view = base_view(times.clone(), 1);
        view.wheel_momentum_nms = vec![0.0; n];
        view.wheel_torque_nm = times
            .iter()
            .map(|&t| amplitude * (2.0 * PI * t / period).sin())
            .collect();

        let report = assess_budgets(&view, &WheelBudgetConfig::default()).unwrap();
        let wheel = &report.per_wheel[0];
        let expected_rms = amplitude / 2.0_f64.sqrt();
        assert!(
            (wheel.torque_rms_nm - expected_rms).abs() / expected_rms <= 1.0e-3,
            "rms {} vs A/sqrt(2) = {expected_rms}",
            wheel.torque_rms_nm,
        );
        assert!(
            (wheel.torque_peak_nm - amplitude).abs() / amplitude <= 1.0e-3,
            "peak {} vs A = {amplitude}",
            wheel.torque_peak_nm,
        );
    }

    #[test]
    fn assess_budgets_non_uniform_grid_metrics_are_time_weighted() {
        // Dense sampling on [0, 1] (torque 1 N·m), sparse to t = 10 where the
        // torque ramps to 3 N·m: time-weighted (trapezoidal) statistics must
        // not be skewed toward the densely sampled interval.
        let times = vec![0.0, 1.0, 10.0];
        let mut view = base_view(times, 1);
        view.wheel_momentum_nms = vec![1.0, 1.0, 2.0];
        view.wheel_torque_nm = vec![1.0, 1.0, 3.0];

        let config = WheelBudgetConfig {
            wheel_inertia_kg_m2: vec![1.0],
            power: Some(WheelPowerParams {
                efficiency: 1.0,
                idle_w: 0.0,
            }),
            ..Default::default()
        };
        let report = assess_budgets(&view, &config).unwrap();
        let wheel = &report.per_wheel[0];

        // Trapezoid of tau^2: (0.5*(1+1)*1 + 0.5*(1+9)*9) / 10 = 4.6; an
        // unweighted sample mean would give (1 + 1 + 9)/3 = 11/3 instead.
        let expected_rms = 4.6_f64.sqrt();
        assert!(
            (wheel.torque_rms_nm - expected_rms).abs() <= 1.0e-12,
            "time-weighted rms {} != {expected_rms}",
            wheel.torque_rms_nm,
        );
        assert!((wheel.torque_peak_nm - 3.0).abs() <= 1.0e-12);

        // P_i = |tau_i * h_i / inertia| = [1, 1, 6] W; trapezoid mean =
        // (0.5*(1+1)*1 + 0.5*(1+6)*9) / 10 = 3.25 W (sample mean: 8/3).
        let mean = wheel.mean_power_w.unwrap();
        assert!(
            (mean - 3.25).abs() <= 1.0e-12,
            "time-weighted mean power {mean} != 3.25",
        );
        assert!((wheel.peak_power_w.unwrap() - 6.0).abs() <= 1.0e-12);
    }

    #[test]
    fn assess_budgets_absent_torque_channel_zeroes_torque_metrics_and_power() {
        let n = 11;
        let mut view = base_view(grid(n, 1.0), 1);
        view.wheel_momentum_nms = (0..n).map(|i| i as f64 * 0.1).collect();

        // Power params and inertia are given, but the torque channel is
        // absent -> torque metrics 0.0 and power None.
        let config = WheelBudgetConfig {
            wheel_inertia_kg_m2: vec![0.01],
            power: Some(WheelPowerParams {
                efficiency: 0.5,
                idle_w: 2.0,
            }),
            ..Default::default()
        };
        let report = assess_budgets(&view, &config).unwrap();
        let wheel = &report.per_wheel[0];
        assert_eq!(wheel.torque_rms_nm, 0.0);
        assert_eq!(wheel.torque_peak_nm, 0.0);
        assert_eq!(wheel.mean_power_w, None);
        assert_eq!(wheel.peak_power_w, None);
    }

    #[test]
    fn assess_budgets_counts_saturation_runs_and_time() {
        // Two saturated windows of 10 samples each on a dt = 1 grid:
        // 2 events, 9 gaps per run -> 18 s total.
        let n = 60;
        let mut view = base_view(grid(n, 1.0), 1);
        view.wheel_momentum_nms = (0..n)
            .map(|i| {
                if (5..15).contains(&i) || (30..40).contains(&i) {
                    1.5
                } else {
                    0.0
                }
            })
            .collect();

        let config = WheelBudgetConfig {
            max_momentum_nms: vec![1.0],
            ..Default::default()
        };
        let report = assess_budgets(&view, &config).unwrap();
        let wheel = &report.per_wheel[0];
        assert_eq!(wheel.saturation_events, 2);
        assert_eq!(wheel.saturated_time_s, 18.0);
    }

    #[test]
    fn assess_budgets_summarizes_desat_events() {
        let n = 13;
        let mut view = base_view(grid(n, 50.0), 1); // t in [0, 600]
        view.wheel_momentum_nms = vec![0.0; n];
        view.desat_events = vec![
            DesatEventRecord {
                start_time_s: 100.0,
                end_time_s: 110.0,
                delta_momentum_nms: -0.4,
            },
            DesatEventRecord {
                start_time_s: 300.0,
                end_time_s: 310.0,
                delta_momentum_nms: 0.5,
            },
            DesatEventRecord {
                start_time_s: 500.0,
                end_time_s: 510.0,
                delta_momentum_nms: -0.6,
            },
        ];

        let report = assess_budgets(&view, &WheelBudgetConfig::default()).unwrap();
        assert_eq!(report.desat.count, 3);
        assert_eq!(report.desat.mean_interval_s, Some(200.0));
        assert!(
            (report.desat.total_delta_momentum_nms - 1.5).abs() <= 1.0e-12,
            "total delta {} != 1.5",
            report.desat.total_delta_momentum_nms,
        );

        // Fewer than two events -> no interval.
        view.desat_events.truncate(1);
        let report = assess_budgets(&view, &WheelBudgetConfig::default()).unwrap();
        assert_eq!(report.desat.count, 1);
        assert_eq!(report.desat.mean_interval_s, None);

        // An out-of-order desat log is rejected by contract validation
        // instead of silently producing a negative mean interval.
        view.desat_events = [500.0, 100.0, 300.0]
            .iter()
            .map(|&start_time_s| DesatEventRecord {
                start_time_s,
                end_time_s: start_time_s + 10.0,
                delta_momentum_nms: 0.1,
            })
            .collect();
        assert!(matches!(
            assess_budgets(&view, &WheelBudgetConfig::default()),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn assess_budgets_power_matches_linear_ramp_closed_form() {
        // Constant tau = 0.01 N·m, h ramps 0 -> 1 N·m·s over 100 s, rotor
        // inertia 0.01 kg·m² -> wheel speed 0 -> 100 rad/s. With eta = 0.5
        // and idle 2 W: P(t) = |0.01 * (h/0.01)| / 0.5 + 2 = 2 + 0.02 t.
        let n = 101;
        let mut view = base_view(grid(n, 1.0), 1);
        view.wheel_momentum_nms = (0..n).map(|i| i as f64 / 100.0).collect();
        view.wheel_torque_nm = vec![0.01; n];

        let config = WheelBudgetConfig {
            wheel_inertia_kg_m2: vec![0.01],
            power: Some(WheelPowerParams {
                efficiency: 0.5,
                idle_w: 2.0,
            }),
            ..Default::default()
        };
        let report = assess_budgets(&view, &config).unwrap();
        let wheel = &report.per_wheel[0];

        // P(t) = 2 + 0.02 t is linear, so the time-weighted (trapezoidal)
        // mean over [0, 100] equals the analytic sample mean: 3 W.
        let expected_mean = (0..n).map(|i| 2.0 + 0.02 * i as f64).sum::<f64>() / n as f64;
        assert!((expected_mean - 3.0).abs() <= 1.0e-12);
        let mean = wheel.mean_power_w.unwrap();
        assert!(
            (mean - expected_mean).abs() <= 1.0e-12,
            "mean power {mean} != {expected_mean}",
        );
        let peak = wheel.peak_power_w.unwrap();
        assert!((peak - 4.0).abs() <= 1.0e-12, "peak power {peak} != 4.0");

        // No power model -> power metrics None.
        let no_power = WheelBudgetConfig {
            wheel_inertia_kg_m2: vec![0.01],
            ..Default::default()
        };
        let report = assess_budgets(&view, &no_power).unwrap();
        assert_eq!(report.per_wheel[0].mean_power_w, None);
        assert_eq!(report.per_wheel[0].peak_power_w, None);
    }

    #[test]
    fn assess_budgets_validates_config_and_required_channels() {
        let mut view = base_view(grid(3, 1.0), 2);
        view.wheel_momentum_nms = vec![3.0, 4.0, 3.0, 4.0, 3.0, 4.0];

        // Limit vec of length 1 for wheel_count 2 is rejected.
        let bad_len = WheelBudgetConfig {
            max_momentum_nms: vec![1.0],
            ..Default::default()
        };
        assert!(matches!(
            assess_budgets(&view, &bad_len),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-positive limit entries are rejected.
        let bad_entry = WheelBudgetConfig {
            max_momentum_nms: vec![1.0, 0.0],
            ..Default::default()
        };
        assert!(matches!(
            assess_budgets(&view, &bad_entry),
            Err(LeibnizError::Validation(_)),
        ));

        // Power efficiency outside (0, 1] is rejected.
        let bad_power = WheelBudgetConfig {
            power: Some(WheelPowerParams {
                efficiency: 1.5,
                idle_w: 0.0,
            }),
            ..Default::default()
        };
        assert!(matches!(
            assess_budgets(&view, &bad_power),
            Err(LeibnizError::Validation(_)),
        ));

        // wheel_count > 0 without a momentum channel is rejected.
        let view_missing = base_view(grid(3, 1.0), 2);
        assert!(matches!(
            assess_budgets(&view_missing, &WheelBudgetConfig::default()),
            Err(LeibnizError::Validation(_)),
        ));

        // RSS aggregate: two wheels at constant h = [3, 4] -> peak RSS 5.
        let report = assess_budgets(&view, &WheelBudgetConfig::default()).unwrap();
        assert!(
            (report.total_momentum_rss_peak_nms - 5.0).abs() <= 1.0e-12,
            "rss peak {} != 5.0",
            report.total_momentum_rss_peak_nms,
        );
        assert!((report.per_wheel[0].peak_momentum_nms - 3.0).abs() <= 1.0e-12);
        assert!((report.per_wheel[1].peak_momentum_nms - 4.0).abs() <= 1.0e-12);
    }
}
