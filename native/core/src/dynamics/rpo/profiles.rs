//! Approach profiles (M9): piecewise closing-rate-vs-range corridor
//! profiles (ISS/Gates-style), owned by the rpo-guidance-core package;
//! shapes frozen by the M9 scaffold.
//!
//! FROZEN conventions: ranges km, closing rates km/s (negative closes on
//! the target, matching the glideslope sign convention).

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Piecewise-linear closing-rate-vs-range approach profile.
///
/// Knots are `(range_km, closing_rate_km_s)` pairs, strictly decreasing in
/// range; the profile is interpolated linearly in range between knots and
/// clamped to the end knots outside the covered range span. Internal
/// representation is owned by the rpo-guidance-core package.
#[derive(Debug, Clone, PartialEq)]
pub struct ApproachProfile {
    /// Profile knots `(range_km, closing_rate_km_s)`.
    knots: Vec<(f64, f64)>,
}

impl ApproachProfile {
    /// New approach profile from `(range_km, closing_rate_km_s)` knots.
    ///
    /// Structural requirements: at least two knots; ranges finite,
    /// positive, and strictly decreasing (largest range first); closing
    /// rates finite and strictly negative (negative closes on the target,
    /// the frozen glideslope sign convention).
    pub fn new(knots: Vec<(f64, f64)>) -> LeibnizResult<Self> {
        let profile = Self { knots };
        profile.validate()?;
        Ok(profile)
    }

    /// Structural validation of the knot list (see [`ApproachProfile::new`]).
    fn validate(&self) -> LeibnizResult<()> {
        if self.knots.len() < 2 {
            return Err(LeibnizError::validation(format!(
                "approach profile requires at least 2 knots; got {}",
                self.knots.len()
            )));
        }
        for (index, &(range_km, rate_km_s)) in self.knots.iter().enumerate() {
            if !range_km.is_finite() || range_km <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "approach profile knot {index} requires a finite positive range; \
                     got range_km = {range_km}"
                )));
            }
            if !rate_km_s.is_finite() || rate_km_s >= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "approach profile knot {index} requires a finite strictly negative \
                     closing rate (negative closes); got closing_rate_km_s = {rate_km_s}"
                )));
            }
            if index > 0 && range_km >= self.knots[index - 1].0 {
                return Err(LeibnizError::validation(format!(
                    "approach profile knots must be strictly decreasing in range; \
                     knot {index} range {range_km} does not decrease from {}",
                    self.knots[index - 1].0
                )));
            }
        }
        Ok(())
    }

    /// Commanded closing rate at the given range, km/s (negative closes).
    ///
    /// Linear interpolation in range between the bracketing knots; clamped
    /// to the end-knot rates outside the covered range span. A non-finite
    /// or non-positive range clamps to the smallest-range (last) knot's
    /// rate, the slowest commanded closing rate.
    pub fn closing_rate_at(&self, range_km: f64) -> f64 {
        // Knots are validated strictly decreasing: first = largest range.
        let (first_range, first_rate) = self.knots[0];
        let (last_range, last_rate) = self.knots[self.knots.len() - 1];
        if !range_km.is_finite() || range_km <= 0.0 || range_km <= last_range {
            return last_rate;
        }
        if range_km >= first_range {
            return first_rate;
        }
        // Find the bracketing pair: knots[i].0 > range_km >= knots[i+1].0.
        for window in self.knots.windows(2) {
            let (upper_range, upper_rate) = window[0];
            let (lower_range, lower_rate) = window[1];
            if range_km >= lower_range {
                let span = upper_range - lower_range;
                let fraction = (range_km - lower_range) / span;
                return lower_rate + fraction * (upper_rate - lower_rate);
            }
        }
        // Unreachable: the clamps above cover both ends of the span.
        last_rate
    }

    /// The profile knots `(range_km, closing_rate_km_s)`.
    pub fn knots(&self) -> &[(f64, f64)] {
        &self.knots
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::errors::LeibnizError;

    fn test_profile() -> ApproachProfile {
        ApproachProfile::new(vec![(2.0, -2e-3), (1.0, -1e-3), (0.1, -1e-4)]).expect("valid profile")
    }

    #[test]
    fn interpolates_between_bracketing_knots() {
        let profile = test_profile();
        assert!((profile.closing_rate_at(1.5) - (-1.5e-3)).abs() < 1e-18);
        assert!((profile.closing_rate_at(1.0) - (-1e-3)).abs() < 1e-18);
        let expected_half = -1e-4 + ((0.5 - 0.1) / 0.9) * (-1e-3 + 1e-4);
        assert!((profile.closing_rate_at(0.5) - expected_half).abs() < 1e-18);
    }

    #[test]
    fn clamps_outside_knot_span_and_on_degenerate_ranges() {
        let profile = test_profile();
        assert_eq!(profile.closing_rate_at(5.0), -2e-3);
        assert_eq!(profile.closing_rate_at(2.0), -2e-3);
        assert_eq!(profile.closing_rate_at(0.1), -1e-4);
        assert_eq!(profile.closing_rate_at(0.05), -1e-4);
        assert_eq!(profile.closing_rate_at(0.0), -1e-4);
        assert_eq!(profile.closing_rate_at(-1.0), -1e-4);
        assert_eq!(profile.closing_rate_at(f64::NAN), -1e-4);
        assert_eq!(profile.closing_rate_at(f64::INFINITY), -1e-4);
    }

    #[test]
    fn rejects_structurally_invalid_knots() {
        // Single knot.
        assert!(matches!(
            ApproachProfile::new(vec![(1.0, -1e-3)]),
            Err(LeibnizError::Validation(_))
        ));
        // Unsorted (increasing) ranges.
        assert!(matches!(
            ApproachProfile::new(vec![(0.1, -1e-4), (1.0, -1e-3)]),
            Err(LeibnizError::Validation(_))
        ));
        // Duplicate range.
        assert!(matches!(
            ApproachProfile::new(vec![(1.0, -1e-3), (1.0, -1e-4)]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-negative (opening) rate.
        assert!(matches!(
            ApproachProfile::new(vec![(2.0, 1e-3), (1.0, -1e-4)]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            ApproachProfile::new(vec![(2.0, -1e-3), (1.0, 0.0)]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-finite entries.
        assert!(matches!(
            ApproachProfile::new(vec![(f64::NAN, -1e-3), (1.0, -1e-4)]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            ApproachProfile::new(vec![(2.0, -1e-3), (1.0, f64::NEG_INFINITY)]),
            Err(LeibnizError::Validation(_))
        ));
        // Non-positive range.
        assert!(matches!(
            ApproachProfile::new(vec![(2.0, -1e-3), (0.0, -1e-4)]),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn knots_accessor_round_trips() {
        let knots = vec![(2.0, -2e-3), (1.0, -1e-3)];
        let profile = ApproachProfile::new(knots.clone()).expect("valid profile");
        assert_eq!(profile.knots(), knots.as_slice());
    }
}
