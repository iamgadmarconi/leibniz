//! Antenna gain patterns (single home, closed enum — shape is frozen).
//!
//! Frozen antenna-frame convention: off-boresight angles are measured from
//! the antenna `boresight_b` body-frame unit vector; gains are dBi. dB math
//! lives only in `comms/link/units.rs`.

use core::f64::consts::PI;

use crate::{
    comms::link::units::{SPEED_OF_LIGHT_M_S, db},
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
    /// Pure and never panics. The angle is folded to `|theta|` and clamped
    /// to `[0, PI]`. A non-finite angle returns negative infinity
    /// (fail-safe: no gain means the link cannot close, matching the
    /// access fail-safe convention). The parabolic model uses the standard
    /// 70·lambda/D half-power-beamwidth approximation and returns negative
    /// infinity for a non-finite or non-positive frequency.
    pub fn gain_dbi(&self, off_boresight_rad: f64, frequency_hz: f64) -> f64 {
        if !off_boresight_rad.is_finite() {
            return f64::NEG_INFINITY;
        }
        let theta = off_boresight_rad.abs().clamp(0.0, PI);
        match self {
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
                if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
                    return f64::NEG_INFINITY;
                }
                let lambda_m = SPEED_OF_LIGHT_M_S / frequency_hz;
                let peak_dbi = db(aperture_efficiency * (PI * diameter_m / lambda_m).powi(2));
                // Standard 70 lambda-over-D half-power beamwidth approximation.
                let hpbw_rad = 70.0_f64.to_radians() * lambda_m / diameter_m;
                peak_dbi - 12.0 * (theta / hpbw_rad).powi(2)
            }
            GainPattern::Tabulated { points } => {
                // After clamping, theta lies within [first, last] for any
                // validated table (first == 0, last >= PI). Knot angles
                // return the stored gain exactly, with no arithmetic.
                for &(angle, gain) in points {
                    if theta == angle {
                        return gain;
                    }
                }
                for pair in points.windows(2) {
                    let (a0, g0) = pair[0];
                    let (a1, g1) = pair[1];
                    if theta > a0 && theta < a1 {
                        return g0 + (g1 - g0) * (theta - a0) / (a1 - a0);
                    }
                }
                // Unreachable for validated tables; fail-safe otherwise.
                f64::NEG_INFINITY
            }
        }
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
        assert_eq!(pattern.gain_dbi(hpbw / 2.0, 8.4e9), 27.0);

        let pattern = GainPattern::Gaussian {
            peak_gain_dbi: 0.0,
            half_power_beamwidth_rad: 0.5,
        };
        assert_eq!(pattern.gain_dbi(0.25, 8.4e9), -3.0);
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
            let got = pattern.gain_dbi(0.0, f_hz);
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
                pattern.gain_dbi(pair[1], f) < pattern.gain_dbi(pair[0], f),
                "gain must strictly decrease from theta {} to {}",
                pair[0],
                pair[1]
            );
        }
        assert_eq!(pattern.gain_dbi(0.1, 0.0), f64::NEG_INFINITY);
        assert_eq!(pattern.gain_dbi(0.1, -1.0), f64::NEG_INFINITY);
        assert_eq!(pattern.gain_dbi(0.1, f64::NAN), f64::NEG_INFINITY);
    }

    /// MILESTONE KEY TEST: knot angles return stored gains bit-exactly.
    #[test]
    fn tabulated_endpoints_exact() {
        let pattern = GainPattern::Tabulated {
            points: vec![(0.0, 20.0), (0.1, 15.0), (PI, -10.0)],
        };
        pattern.validate().unwrap();
        let f = 8.4e9;
        assert_eq!(pattern.gain_dbi(0.0, f), 20.0);
        assert_eq!(pattern.gain_dbi(0.1, f), 15.0);
        assert_eq!(pattern.gain_dbi(PI, f), -10.0);
        assert!((pattern.gain_dbi(0.05, f) - 17.5).abs() <= 1e-12);
        // Beyond the table: clamped to PI, returns the last knot exactly.
        assert_eq!(pattern.gain_dbi(4.0, f), -10.0);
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
    fn negative_theta_symmetric() {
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
                assert_eq!(
                    pattern.gain_dbi(-x, f),
                    pattern.gain_dbi(x, f),
                    "{pattern:?} not symmetric at {x}"
                );
            }
        }
        for theta in [0.0, 1.0, PI] {
            assert_eq!(GainPattern::Isotropic.gain_dbi(theta, f), 0.0);
        }
    }
}
