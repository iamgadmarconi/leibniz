//! Antenna gain patterns (single home, closed enum — shape is frozen).
//!
//! Frozen antenna-frame convention: off-boresight angles are measured from
//! the antenna `boresight_b` body-frame unit vector; gains are dBi. dB math
//! lives only in `comms/link/units.rs`.

use core::f64::consts::PI;

use crate::{
    comms::{
        input_budget::CommsInputBudget,
        link::units::{SPEED_OF_LIGHT_M_S, db},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Closed set of antenna gain-pattern models (Strategy; shape frozen at C0).
#[derive(Debug, Clone, PartialEq)]
pub enum GainPattern {
    /// Unit gain (0 dBi) in all directions.
    Isotropic,
    /// Gaussian main-lobe approximation: exactly -3 dB at half the
    /// half-power beamwidth off boresight.
    Gaussian {
        peak_gain_dbi: f64,
        half_power_beamwidth_rad: f64,
    },
    /// Parabolic reflector: peak gain from `eta * (pi * D / lambda)^2`.
    Parabolic {
        diameter_m: f64,
        aperture_efficiency: f64,
    },
    /// Tabulated pattern: `(off_boresight_rad, gain_dbi)` sample points.
    Tabulated { points: Vec<(f64, f64)> },
}

impl GainPattern {
    /// Number of externally retained interpolation knots (zero for analytic
    /// patterns). Used by the aggregate RF-chain budget before validation
    /// scans any pattern payload.
    pub const fn retained_point_count(&self) -> usize {
        match self {
            Self::Tabulated { points } => points.len(),
            _ => 0,
        }
    }

    /// Validate pattern parameters.
    ///
    /// Tabulated patterns must start at exactly 0 rad, be strictly
    /// increasing in angle, and cover out to at least PI (180 deg).
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            GainPattern::Isotropic => Ok(()),
            GainPattern::Gaussian {
                peak_gain_dbi,
                half_power_beamwidth_rad,
            } => {
                if !peak_gain_dbi.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "gain pattern peak_gain_dbi must be finite, got {peak_gain_dbi}"
                    )));
                }
                if !half_power_beamwidth_rad.is_finite()
                    || *half_power_beamwidth_rad <= 0.0
                    || *half_power_beamwidth_rad > PI
                {
                    return Err(LeibnizError::validation(format!(
                        "gain pattern half_power_beamwidth_rad must be finite, \
                         strictly positive and at most PI, got {half_power_beamwidth_rad}"
                    )));
                }
                Ok(())
            }
            GainPattern::Parabolic {
                diameter_m,
                aperture_efficiency,
            } => {
                if !diameter_m.is_finite() || *diameter_m <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "gain pattern diameter_m must be finite and strictly positive, \
                         got {diameter_m}"
                    )));
                }
                if !aperture_efficiency.is_finite()
                    || *aperture_efficiency <= 0.0
                    || *aperture_efficiency > 1.0
                {
                    return Err(LeibnizError::validation(format!(
                        "gain pattern aperture_efficiency must be finite, strictly greater \
                         than 0 and at most 1, got {aperture_efficiency}"
                    )));
                }
                Ok(())
            }
            GainPattern::Tabulated { points } => {
                CommsInputBudget.validate_gain_pattern_points(points.len())?;
                if points.len() < 2 {
                    return Err(LeibnizError::validation(format!(
                        "tabulated gain pattern needs at least 2 points, got {}",
                        points.len()
                    )));
                }
                for (i, (angle, gain)) in points.iter().enumerate() {
                    if !angle.is_finite() || !gain.is_finite() {
                        return Err(LeibnizError::validation(format!(
                            "tabulated gain pattern point {i} must be finite, \
                             got ({angle}, {gain})"
                        )));
                    }
                }
                if points[0].0 != 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "tabulated gain pattern first angle must be exactly 0.0 rad, got {}",
                        points[0].0
                    )));
                }
                for pair in points.windows(2) {
                    if pair[1].0 <= pair[0].0 {
                        return Err(LeibnizError::validation(format!(
                            "tabulated gain pattern angles must be strictly increasing, \
                             got {} then {}",
                            pair[0].0, pair[1].0
                        )));
                    }
                }
                let last_angle = points[points.len() - 1].0;
                if last_angle < PI {
                    return Err(LeibnizError::validation(format!(
                        "tabulated gain pattern must cover to at least PI rad (180 deg), \
                         last angle is {last_angle}"
                    )));
                }
                Ok(())
            }
        }
    }

    /// Gain in dBi at the given off-boresight angle and carrier frequency.
    ///
    /// The angle must be finite and lie in `[0, PI]`; the carrier frequency
    /// must be finite and strictly positive. The pattern is structurally
    /// validated on every public call because enum variants can be constructed
    /// directly. Successful gain values are always finite, including for
    /// extreme-but-finite pattern parameters whose intermediate arithmetic
    /// would otherwise overflow.
    pub fn gain_dbi(&self, off_boresight_rad: f64, frequency_hz: f64) -> LeibnizResult<f64> {
        self.validate()?;
        if !off_boresight_rad.is_finite() || !(0.0..=PI).contains(&off_boresight_rad) {
            return Err(LeibnizError::validation(format!(
                "gain pattern off_boresight_rad must be finite and in [0, PI], got {off_boresight_rad}"
            )));
        }
        if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "gain pattern frequency_hz must be finite and strictly positive, got {frequency_hz}"
            )));
        }

        let theta = off_boresight_rad;
        let gain_dbi = match self {
            GainPattern::Isotropic => 0.0,
            GainPattern::Gaussian {
                peak_gain_dbi,
                half_power_beamwidth_rad,
            } => {
                // At theta = hpbw/2 this is exactly peak - 3.0 dB in IEEE
                // arithmetic (12.0 * 0.25 = 3.0 exact) — frozen test oracle.
                peak_gain_dbi - 12.0 * (theta / half_power_beamwidth_rad).powi(2)
            }
            GainPattern::Parabolic {
                diameter_m,
                aperture_efficiency,
            } => {
                let lambda_m = SPEED_OF_LIGHT_M_S / frequency_hz;
                let peak_dbi = db(aperture_efficiency * (PI * diameter_m / lambda_m).powi(2));
                // Standard 70 lambda-over-D half-power beamwidth approximation.
                let hpbw_rad = 70.0_f64.to_radians() * lambda_m / diameter_m;
                peak_dbi - 12.0 * (theta / hpbw_rad).powi(2)
            }
            GainPattern::Tabulated { points } => {
                // Theta lies within [first, last] for any
                // validated table (first == 0, last >= PI). Knot angles
                // return the stored gain exactly, with no arithmetic.
                if let Some((_, gain)) = points.iter().find(|(angle, _)| theta == *angle) {
                    *gain
                } else if let Some(pair) = points
                    .windows(2)
                    .find(|pair| theta > pair[0].0 && theta < pair[1].0)
                {
                    let (a0, g0) = pair[0];
                    let (a1, g1) = pair[1];
                    g0 + (g1 - g0) * (theta - a0) / (a1 - a0)
                } else {
                    return Err(LeibnizError::runtime(format!(
                        "validated tabulated gain pattern does not cover angle {theta} rad"
                    )));
                }
            }
        };
        if !gain_dbi.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "gain pattern evaluation produced non-finite gain {gain_dbi} dBi at angle {theta} rad and frequency {frequency_hz} Hz"
            )));
        }
        Ok(gain_dbi)
    }

    /// Validate the pattern over the executable angular domain for one carrier.
    ///
    /// Endpoint probes catch Gaussian and parabolic overflow before a link
    /// service starts sampling. Per-sample evaluation remains authoritative for
    /// tabulated interpolation because its exact arithmetic depends on the
    /// queried angle.
    pub(crate) fn validate_for_frequency(&self, frequency_hz: f64) -> LeibnizResult<()> {
        self.gain_dbi(0.0, frequency_hz)?;
        self.gain_dbi(PI, frequency_hz)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// MILESTONE KEY TEST: exactly -3 dB at half the HPBW.
    #[test]
    fn gaussian_minus_3db_at_half_hpbw_exact() {
        let hpbw = 2.0_f64.to_radians();
        let pattern = GainPattern::Gaussian {
            peak_gain_dbi: 30.0,
            half_power_beamwidth_rad: hpbw,
        };
        assert_eq!(
            pattern
                .gain_dbi(hpbw / 2.0, 8.4e9)
                .expect("valid Gaussian gain"),
            27.0
        );

        let pattern = GainPattern::Gaussian {
            peak_gain_dbi: 0.0,
            half_power_beamwidth_rad: 0.5,
        };
        assert_eq!(
            pattern.gain_dbi(0.25, 8.4e9).expect("valid Gaussian gain"),
            -3.0
        );
    }

    /// MILESTONE KEY TEST: peak gain matches eta*(pi*D/lambda)^2 in dB.
    #[test]
    fn parabolic_peak_gain_closed_form() {
        let cases = [(70.0, 0.55, 8.42e9), (1.0, 0.6, 2.2e9)];
        for (diameter_m, eta, f_hz) in cases {
            let pattern = GainPattern::Parabolic {
                diameter_m,
                aperture_efficiency: eta,
            };
            let lambda = SPEED_OF_LIGHT_M_S / f_hz;
            let expected = 10.0 * (eta * (PI * diameter_m / lambda).powi(2)).log10();
            let got = pattern.gain_dbi(0.0, f_hz).expect("valid parabolic gain");
            assert!(
                (got - expected).abs() <= 1e-12,
                "D={diameter_m} eta={eta} f={f_hz}: got {got}, expected {expected}"
            );
        }
    }

    #[test]
    fn parabolic_rolloff_monotone_and_failsafe() {
        let pattern = GainPattern::Parabolic {
            diameter_m: 3.0,
            aperture_efficiency: 0.6,
        };
        let f = 8.4e9;
        let thetas = [0.0, 0.001, 0.01, 0.1];
        for pair in thetas.windows(2) {
            assert!(
                pattern.gain_dbi(pair[1], f).expect("valid parabolic gain")
                    < pattern.gain_dbi(pair[0], f).expect("valid parabolic gain"),
                "gain must strictly decrease from theta {} to {}",
                pair[0],
                pair[1]
            );
        }
        assert!(pattern.gain_dbi(0.1, 0.0).is_err());
        assert!(pattern.gain_dbi(0.1, -1.0).is_err());
        assert!(pattern.gain_dbi(0.1, f64::NAN).is_err());
    }

    /// MILESTONE KEY TEST: knot angles return stored gains bit-exactly.
    #[test]
    fn tabulated_endpoints_exact() {
        let pattern = GainPattern::Tabulated {
            points: vec![(0.0, 20.0), (0.1, 15.0), (PI, -10.0)],
        };
        pattern.validate().unwrap();
        let f = 8.4e9;
        assert_eq!(pattern.gain_dbi(0.0, f).expect("valid gain"), 20.0);
        assert_eq!(pattern.gain_dbi(0.1, f).expect("valid gain"), 15.0);
        assert_eq!(pattern.gain_dbi(PI, f).expect("valid gain"), -10.0);
        assert!((pattern.gain_dbi(0.05, f).expect("valid gain") - 17.5).abs() <= 1e-12);
        assert!(pattern.gain_dbi(4.0, f).is_err());
    }

    #[test]
    fn tabulated_validate_rejections() {
        let too_few = GainPattern::Tabulated {
            points: vec![(0.0, 1.0)],
        };
        assert!(too_few.validate().is_err());

        let bad_first = GainPattern::Tabulated {
            points: vec![(0.1, 1.0), (PI, 0.0)],
        };
        assert!(bad_first.validate().is_err());

        let non_increasing = GainPattern::Tabulated {
            points: vec![(0.0, 1.0), (0.5, 0.0), (0.5, -1.0), (PI, -2.0)],
        };
        assert!(non_increasing.validate().is_err());

        let short_coverage = GainPattern::Tabulated {
            points: vec![(0.0, 1.0), (3.0, 0.0)],
        };
        assert!(short_coverage.validate().is_err());

        let nan_gain = GainPattern::Tabulated {
            points: vec![(0.0, f64::NAN), (PI, 0.0)],
        };
        assert!(nan_gain.validate().is_err());
    }

    #[test]
    fn tabulated_point_budget_precedes_payload_scan() {
        let at_limit = GainPattern::Tabulated {
            points: vec![(f64::NAN, f64::NAN); crate::comms::MAX_GAIN_PATTERN_POINTS],
        };
        let error = at_limit
            .validate()
            .expect_err("invalid values at the count limit should reach payload validation");
        assert!(error.to_string().contains("must be finite"));

        let above_limit = GainPattern::Tabulated {
            points: vec![(f64::NAN, f64::NAN); crate::comms::MAX_GAIN_PATTERN_POINTS + 1],
        };
        let error = above_limit
            .validate()
            .expect_err("point limit + 1 must fail before payload validation");
        assert!(error.to_string().contains("supported limit"));
    }

    #[test]
    fn gaussian_and_parabolic_validate_rejections() {
        let gaussians = [
            GainPattern::Gaussian {
                peak_gain_dbi: 10.0,
                half_power_beamwidth_rad: 0.0,
            },
            GainPattern::Gaussian {
                peak_gain_dbi: 10.0,
                half_power_beamwidth_rad: f64::NAN,
            },
            GainPattern::Gaussian {
                peak_gain_dbi: 10.0,
                half_power_beamwidth_rad: PI + 0.1,
            },
        ];
        for pattern in &gaussians {
            assert!(
                pattern.validate().is_err(),
                "{pattern:?} should be rejected"
            );
        }

        let parabolics = [
            GainPattern::Parabolic {
                diameter_m: 0.0,
                aperture_efficiency: 0.6,
            },
            GainPattern::Parabolic {
                diameter_m: 3.0,
                aperture_efficiency: 0.0,
            },
            GainPattern::Parabolic {
                diameter_m: 3.0,
                aperture_efficiency: 1.1,
            },
        ];
        for pattern in &parabolics {
            assert!(
                pattern.validate().is_err(),
                "{pattern:?} should be rejected"
            );
        }

        assert!(GainPattern::Isotropic.validate().is_ok());
    }

    #[test]
    fn out_of_domain_theta_is_rejected() {
        let f = 8.4e9;
        let patterns = [
            GainPattern::Isotropic,
            GainPattern::Gaussian {
                peak_gain_dbi: 20.0,
                half_power_beamwidth_rad: 0.1,
            },
            GainPattern::Parabolic {
                diameter_m: 3.0,
                aperture_efficiency: 0.6,
            },
            GainPattern::Tabulated {
                points: vec![(0.0, 20.0), (0.1, 15.0), (PI, -10.0)],
            },
        ];
        for pattern in &patterns {
            for x in [0.05, 0.3, 1.0] {
                assert!(pattern.gain_dbi(-x, f).is_err());
                assert!(pattern.gain_dbi(x, f).is_ok());
            }
        }
        for theta in [0.0, 1.0, PI] {
            assert_eq!(
                GainPattern::Isotropic
                    .gain_dbi(theta, f)
                    .expect("valid isotropic gain"),
                0.0
            );
        }
    }
}
