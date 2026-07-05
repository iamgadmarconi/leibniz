//! Onboard data-generation profiles (C6).
//!
//! FROZEN conventions: rates are bit/s; profile times are seconds
//! RELATIVE to the simulation start (the service anchors the run to
//! absolute TDB `et` seconds); fully deterministic — no RNG anywhere in
//! the data-flow layer (bit-identical replay is a test invariant).

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Deterministic onboard data-generation profile (rates bit/s; times
/// seconds relative to the simulation start).
///
/// Closed enum (registry idiom): every `match` over it is wildcard-free,
/// so adding a variant breaks compilation at each match site until it
/// gets an arm.
#[derive(Debug, Clone, PartialEq)]
pub enum DataGenerationProfile {
    /// Constant generation rate for the whole run.
    ConstantRate {
        /// Generation rate, bit/s.
        rate_bps: f64,
    },
    /// Periodic on/off duty cycle: `rate_bps` during the on fraction of
    /// each period, zero otherwise.
    DutyCycled {
        /// On-phase generation rate, bit/s.
        rate_bps: f64,
        /// Cycle period, seconds.
        period_s: f64,
        /// Fraction of each period spent generating.
        duty_fraction: f64,
    },
    /// Piecewise-constant rate timeline.
    PiecewiseTimeline {
        /// `(t_s since sim start, rate_bps)` step points.
        steps: Vec<(f64, f64)>,
    },
}

impl DataGenerationProfile {
    /// Validate the profile parameters.
    ///
    /// Per-variant rules (every rejection names the variant, field,
    /// value, and bound):
    /// - `ConstantRate`: `rate_bps` finite and at least `0.0`.
    /// - `DutyCycled`: `rate_bps` finite and at least `0.0`; `period_s`
    ///   finite and strictly positive; `duty_fraction` finite, strictly
    ///   greater than `0.0`, and at most `1.0`.
    /// - `PiecewiseTimeline`: non-empty; knot times finite and strictly
    ///   increasing (the first knot MAY be greater than `0.0`); rates
    ///   finite and at least `0.0`.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::ConstantRate { rate_bps } => {
                validate_rate("ConstantRate", "rate_bps", *rate_bps)?;
                Ok(())
            }
            Self::DutyCycled {
                rate_bps,
                period_s,
                duty_fraction,
            } => {
                validate_rate("DutyCycled", "rate_bps", *rate_bps)?;
                if !period_s.is_finite() || *period_s <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "DutyCycled period_s must be finite and > 0, got {period_s}"
                    )));
                }
                if !duty_fraction.is_finite() || *duty_fraction <= 0.0 || *duty_fraction > 1.0 {
                    return Err(LeibnizError::validation(format!(
                        "DutyCycled duty_fraction must be finite, > 0, and <= 1, \
                         got {duty_fraction}"
                    )));
                }
                Ok(())
            }
            Self::PiecewiseTimeline { steps } => {
                if steps.is_empty() {
                    return Err(LeibnizError::validation(
                        "PiecewiseTimeline steps must be non-empty (got 0 knots)".to_string(),
                    ));
                }
                for (index, &(t_s, rate_bps)) in steps.iter().enumerate() {
                    if !t_s.is_finite() {
                        return Err(LeibnizError::validation(format!(
                            "PiecewiseTimeline steps[{index}] t_s must be finite, got {t_s}"
                        )));
                    }
                    validate_rate(
                        "PiecewiseTimeline",
                        &format!("steps[{index}] rate_bps"),
                        rate_bps,
                    )?;
                    if index > 0 && t_s <= steps[index - 1].0 {
                        return Err(LeibnizError::validation(format!(
                            "PiecewiseTimeline steps[{index}] t_s must be strictly \
                             increasing, got {t_s} after {}",
                            steps[index - 1].0
                        )));
                    }
                }
                Ok(())
            }
        }
    }

    /// Generation rate at `t_s` seconds since the simulation start, bit/s.
    ///
    /// Pure and never panics; fail-soft (environment-model hot-path
    /// convention): a non-finite `t_s` returns `0.0`.
    ///
    /// Boundary semantics (frozen):
    /// - `ConstantRate` returns `rate_bps` for every finite `t_s`.
    /// - `DutyCycled` is anchored at `t_s = 0.0` (simulation start): ON
    ///   (returns `rate_bps`) iff `t_s.rem_euclid(period_s)` is STRICTLY
    ///   less than `duty_fraction * period_s`, else `0.0`. So `t_s`
    ///   exactly at the ON-to-OFF boundary is OFF (strict comparison),
    ///   `t_s` exactly at a period boundary is ON (remainder `0.0`), and
    ///   `duty_fraction = 1.0` is always ON.
    /// - `PiecewiseTimeline` is a zero-order hold: returns the rate of
    ///   the LAST knot whose time is at most `t_s`; returns `0.0` for
    ///   `t_s` strictly before the first knot; the last knot's rate
    ///   holds forever after.
    pub fn rate_bps(&self, t_s: f64) -> f64 {
        if !t_s.is_finite() {
            return 0.0;
        }
        match self {
            Self::ConstantRate { rate_bps } => *rate_bps,
            Self::DutyCycled {
                rate_bps,
                period_s,
                duty_fraction,
            } => {
                let phase_s = t_s.rem_euclid(*period_s);
                if phase_s < duty_fraction * period_s {
                    *rate_bps
                } else {
                    0.0
                }
            }
            Self::PiecewiseTimeline { steps } => {
                // Knot times are strictly increasing (validated), so the
                // ZOH knot is found by binary search: O(log knots) per
                // call instead of a from-zero rescan (the march calls
                // this once per sample).
                let idx = steps.partition_point(|&(knot_t_s, _)| knot_t_s <= t_s);
                if idx == 0 { 0.0 } else { steps[idx - 1].1 }
            }
        }
    }
}

/// Shared rate rule: finite and at least `0.0`, error naming the variant
/// and field.
fn validate_rate(variant: &str, field: &str, rate_bps: f64) -> LeibnizResult<()> {
    if !rate_bps.is_finite() || rate_bps < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{variant} {field} must be finite and >= 0, got {rate_bps}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn duty(rate_bps: f64, period_s: f64, duty_fraction: f64) -> DataGenerationProfile {
        DataGenerationProfile::DutyCycled {
            rate_bps,
            period_s,
            duty_fraction,
        }
    }

    #[test]
    fn profile_rate_closed_forms_and_boundaries() {
        // ConstantRate: same rate at t = 0.0 and t = 1e9 (exact).
        let constant = DataGenerationProfile::ConstantRate { rate_bps: 512.0 };
        assert_eq!(constant.rate_bps(0.0), 512.0);
        assert_eq!(constant.rate_bps(1e9), 512.0);

        // DutyCycled: 100 s period, duty 0.25 -> ON boundary at 25 s.
        let cycled = duty(2048.0, 100.0, 0.25);
        assert_eq!(cycled.rate_bps(0.0), 2048.0, "ON at t = 0");
        assert_eq!(
            cycled.rate_bps(100.0),
            2048.0,
            "ON at period boundary (rem 0)"
        );
        assert_eq!(cycled.rate_bps(24.999), 2048.0, "ON just inside the window");
        assert_eq!(
            cycled.rate_bps(25.0),
            0.0,
            "OFF exactly at duty*period (strict)"
        );
        assert_eq!(
            cycled.rate_bps(99.999),
            0.0,
            "OFF just before the period wraps"
        );
        assert_eq!(
            cycled.rate_bps(125.0),
            0.0,
            "OFF at duty boundary of the next cycle"
        );

        // duty_fraction 1.0 is always ON (rem_euclid stays below period).
        let always_on = duty(64.0, 30.0, 1.0);
        for t_s in [0.0, 15.0, 29.999, 30.0, 12345.0] {
            assert_eq!(
                always_on.rate_bps(t_s),
                64.0,
                "duty 1.0 must be ON at t = {t_s}"
            );
        }

        // PiecewiseTimeline: ZOH with first knot after 0.
        let timeline = DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(10.0, 100.0), (20.0, 0.0), (30.0, 300.0)],
        };
        assert_eq!(
            timeline.rate_bps(0.0),
            0.0,
            "zero strictly before the first knot"
        );
        assert_eq!(
            timeline.rate_bps(9.999),
            0.0,
            "zero strictly before the first knot"
        );
        assert_eq!(
            timeline.rate_bps(10.0),
            100.0,
            "new rate exactly AT the knot"
        );
        assert_eq!(timeline.rate_bps(19.999), 100.0, "held until the next knot");
        assert_eq!(timeline.rate_bps(20.0), 0.0, "new rate exactly AT the knot");
        assert_eq!(
            timeline.rate_bps(30.0),
            300.0,
            "new rate exactly AT the knot"
        );
        assert_eq!(timeline.rate_bps(1e12), 300.0, "last rate held forever");

        // Non-finite t returns 0.0 for all three variants (fail-soft).
        for t_s in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(constant.rate_bps(t_s), 0.0);
            assert_eq!(cycled.rate_bps(t_s), 0.0);
            assert_eq!(timeline.rate_bps(t_s), 0.0);
        }
    }

    #[test]
    fn profile_validation_rejections() {
        fn expect_rejects(profile: &DataGenerationProfile, needles: &[&str]) {
            let err = profile
                .validate()
                .expect_err("profile should be rejected")
                .to_string();
            for needle in needles {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }

        // ConstantRate accept/reject sweep.
        assert!(
            DataGenerationProfile::ConstantRate { rate_bps: 0.0 }
                .validate()
                .is_ok()
        );
        assert!(
            DataGenerationProfile::ConstantRate { rate_bps: 1e9 }
                .validate()
                .is_ok()
        );
        expect_rejects(
            &DataGenerationProfile::ConstantRate { rate_bps: -1.0 },
            &["ConstantRate", "rate_bps"],
        );
        expect_rejects(
            &DataGenerationProfile::ConstantRate { rate_bps: f64::NAN },
            &["ConstantRate", "rate_bps"],
        );
        expect_rejects(
            &DataGenerationProfile::ConstantRate {
                rate_bps: f64::INFINITY,
            },
            &["ConstantRate", "rate_bps"],
        );

        // DutyCycled accept/reject sweep.
        assert!(duty(100.0, 60.0, 0.5).validate().is_ok());
        assert!(duty(0.0, 60.0, 1.0).validate().is_ok(), "duty 1.0 accepted");
        expect_rejects(&duty(f64::NAN, 60.0, 0.5), &["DutyCycled", "rate_bps"]);
        expect_rejects(&duty(-2.0, 60.0, 0.5), &["DutyCycled", "rate_bps"]);
        expect_rejects(&duty(100.0, 0.0, 0.5), &["DutyCycled", "period_s"]);
        expect_rejects(&duty(100.0, -1.0, 0.5), &["DutyCycled", "period_s"]);
        expect_rejects(
            &duty(100.0, f64::INFINITY, 0.5),
            &["DutyCycled", "period_s"],
        );
        expect_rejects(&duty(100.0, 60.0, 0.0), &["DutyCycled", "duty_fraction"]);
        expect_rejects(
            &duty(100.0, 60.0, 1.000_000_1),
            &["DutyCycled", "duty_fraction"],
        );
        expect_rejects(
            &duty(100.0, 60.0, f64::NAN),
            &["DutyCycled", "duty_fraction"],
        );

        // PiecewiseTimeline accept/reject sweep.
        let good = DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(5.0, 10.0), (6.0, 0.0)],
        };
        assert!(good.validate().is_ok(), "first knot > 0 is accepted");
        expect_rejects(
            &DataGenerationProfile::PiecewiseTimeline { steps: vec![] },
            &["PiecewiseTimeline", "non-empty"],
        );
        expect_rejects(
            &DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(0.0, 1.0), (0.0, 2.0)],
            },
            &["PiecewiseTimeline", "strictly", "t_s"],
        );
        expect_rejects(
            &DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(1.0, 1.0), (0.5, 2.0)],
            },
            &["PiecewiseTimeline", "strictly", "t_s"],
        );
        expect_rejects(
            &DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(f64::NAN, 1.0)],
            },
            &["PiecewiseTimeline", "t_s", "finite"],
        );
        expect_rejects(
            &DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(0.0, -1.0)],
            },
            &["PiecewiseTimeline", "rate_bps"],
        );
        expect_rejects(
            &DataGenerationProfile::PiecewiseTimeline {
                steps: vec![(0.0, f64::NAN)],
            },
            &["PiecewiseTimeline", "rate_bps"],
        );
    }
}
