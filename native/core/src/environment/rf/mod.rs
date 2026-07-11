//! Atmospheric RF propagation model home (C3).
//!
//! FROZEN conventions: this module is the SINGLE HOME for RF propagation
//! models — atmospheric attenuation lives ONLY here (plan mandate).
//! Inputs are Hz (carrier frequency) and rad (station-local elevation);
//! outputs are dB. Successful attenuation is always finite and at least 0.0. The
//! analytic slant-path scaling has a documented 5 degree elevation
//! validity floor ([`ELEVATION_VALIDITY_FLOOR_RAD`]); cosecant scaling
//! is clamped flat below it. Evaluation is fallible and rejects invalid
//! dynamic inputs; `validate` fails loudly at build time, and
//! `RfPropagationConfig::validate_carrier_frequency_hz` fails loudly at
//! the request boundary when the carrier lies outside the selected
//! model's stated frequency-validity windows. The raw analytic kernels are
//! private implementation details so callers cannot bypass those contracts.
//! All models are deterministic (no RNG).
//! Mirrors `environment/magnetics`
//! (Send + Sync trait, closed pure-data config enum, `build_*` factory
//! with a wildcard-free match).

mod free_space;
mod gaseous;
mod itu;
mod rain;

pub use free_space::FreeSpaceOnlyModel;
pub use itu::ItuAnalyticModel;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Documented validity floor of the analytic slant-path scaling, rad
/// (5 degrees): the cosecant elevation scaling is clamped flat below
/// this elevation, so results there are extrapolations outside the
/// analytic models' stated validity.
///
/// VALIDITY NOTE: the floor is NOT a claim that everything at or above
/// 5 degrees sits inside every source's stated validity. ITU-R P.618's
/// rain path geometry is stated down to 5 degrees, but P.676-3 states
/// its cosecant gaseous slant formula for elevations of 10 degrees and
/// above — so between 5 and 10 degrees the GASEOUS term is already an
/// extrapolation. One shared floor is kept across both terms because
/// the access engine's Brent refinement needs a single continuous
/// attenuation-vs-elevation function.
pub const ELEVATION_VALIDITY_FLOOR_RAD: f64 = 5.0 * core::f64::consts::PI / 180.0;

/// Strategy for atmospheric RF attenuation along a slant path.
///
/// `attenuation_db` returns the total atmospheric loss in dB at carrier
/// `frequency_hz` (Hz) and station-local elevation `elevation_rad`
/// (rad). Contract: the method is pure and fallible. Invalid or unsupported
/// inputs return an error; successful values are finite and non-negative.
/// Outputs are continuous for valid finite elevations so Brent-refined access
/// root finding stays well posed.
pub trait RfPropagationModel: Send + Sync {
    fn model_id(&self) -> &'static str;
    fn attenuation_db(&self, frequency_hz: f64, elevation_rad: f64) -> LeibnizResult<f64>;
}

fn validate_evaluation_inputs(frequency_hz: f64, elevation_rad: f64) -> LeibnizResult<()> {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "rf propagation frequency must be finite and positive, got {frequency_hz}",
        )));
    }
    if !elevation_rad.is_finite() {
        return Err(LeibnizError::validation(format!(
            "rf propagation elevation must be finite, got {elevation_rad}",
        )));
    }
    Ok(())
}

/// Rain-attenuation polarization selector (coefficient family).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RainPolarization {
    Horizontal,
    Vertical,
    Circular,
}

/// Pure-data RF propagation model configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RfPropagationConfig {
    /// No atmosphere: attenuation exactly 0.0 dB for every input
    /// (reproduces the C1 free-space chain bit-identically).
    FreeSpaceOnly,
    /// Analytic gaseous (dry air plus water vapor) plus rain composition.
    ItuAnalytic {
        water_vapor_density_g_m3: f64,
        rain_rate_mm_h: f64,
        rain_exceedance_percent: f64,
        rain_height_km: f64,
        rain_polarization: RainPolarization,
    },
}

/// Inclusive validation window for `water_vapor_density_g_m3` (g/m^3).
const WATER_VAPOR_DENSITY_G_M3_WINDOW: (f64, f64) = (0.0, 50.0);
/// Inclusive validation window for `rain_rate_mm_h` (mm/h).
const RAIN_RATE_MM_H_WINDOW: (f64, f64) = (0.0, 500.0);
/// Inclusive validation window for `rain_exceedance_percent` (percent
/// of an average year). NOTE: the P.618/CCIR closed-form exceedance
/// scaling is stated for 0.001 to 1.0 percent only; values in
/// (1.0, 5.0] are accepted as a documented extrapolation of the closed
/// form (see `rain::rain_exceedance_scale`).
const RAIN_EXCEEDANCE_PERCENT_WINDOW: (f64, f64) = (0.001, 5.0);
/// Inclusive validation window for `rain_height_km` (km).
const RAIN_HEIGHT_KM_WINDOW: (f64, f64) = (0.0, 20.0);

impl RfPropagationConfig {
    /// Validate the configuration (loud, at build time). Every numeric field must be finite and
    /// inside its inclusive window.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            RfPropagationConfig::FreeSpaceOnly => Ok(()),
            RfPropagationConfig::ItuAnalytic {
                water_vapor_density_g_m3,
                rain_rate_mm_h,
                rain_exceedance_percent,
                rain_height_km,
                rain_polarization: _,
            } => {
                check_window(
                    "water_vapor_density_g_m3",
                    *water_vapor_density_g_m3,
                    WATER_VAPOR_DENSITY_G_M3_WINDOW,
                )?;
                check_window("rain_rate_mm_h", *rain_rate_mm_h, RAIN_RATE_MM_H_WINDOW)?;
                check_window(
                    "rain_exceedance_percent",
                    *rain_exceedance_percent,
                    RAIN_EXCEEDANCE_PERCENT_WINDOW,
                )?;
                check_window("rain_height_km", *rain_height_km, RAIN_HEIGHT_KM_WINDOW)?;
                Ok(())
            }
        }
    }

    /// Validate a carrier frequency (Hz) against the selected model's
    /// stated frequency-validity windows (loud, at the request boundary
    /// where the carrier is known).
    ///
    /// `FreeSpaceOnly` imposes no frequency-validity window (no
    /// atmospheric fit involved; the link budget itself validates the
    /// carrier as finite and positive). `ItuAnalytic` requires the carrier
    /// inside the gaseous P.676-3 Annex 2 window
    /// [`gaseous::FREQUENCY_VALIDITY_MIN_GHZ`,
    /// `gaseous::FREQUENCY_VALIDITY_MAX_GHZ`] = [1, 57] GHz, and — when
    /// the rain term is active (`rain_rate_mm_h > 0`) — also inside the
    /// rain P.838-3 window [`rain::RAIN_FREQUENCY_VALIDITY_MIN_GHZ`,
    /// `rain::RAIN_FREQUENCY_VALIDITY_MAX_GHZ`] = [1, 40] GHz. Without
    /// this rejection a V/W-band carrier would silently evaluate at the
    /// 57 GHz oxygen-complex shoulder (wrong by tens of dB) and a Q/V
    /// carrier's rain term at the 40 GHz coefficients.
    pub fn validate_carrier_frequency_hz(&self, carrier_frequency_hz: f64) -> LeibnizResult<()> {
        match self {
            RfPropagationConfig::FreeSpaceOnly => Ok(()),
            RfPropagationConfig::ItuAnalytic { rain_rate_mm_h, .. } => {
                if !carrier_frequency_hz.is_finite() || carrier_frequency_hz <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "rf propagation carrier frequency must be finite and > 0 Hz, got \
                         {carrier_frequency_hz}",
                    )));
                }
                // Same named Hz-to-GHz conversion direction as the rain
                // module (division by the exactly representable 1.0e9).
                let carrier_ghz = carrier_frequency_hz / 1.0e9;
                let (gas_min, gas_max) = (
                    gaseous::FREQUENCY_VALIDITY_MIN_GHZ,
                    gaseous::FREQUENCY_VALIDITY_MAX_GHZ,
                );
                if carrier_ghz < gas_min || carrier_ghz > gas_max {
                    return Err(LeibnizError::validation(format!(
                        "rf propagation carrier frequency {carrier_ghz} GHz is outside the \
                         itu_analytic gaseous model validity window [{gas_min}, {gas_max}] GHz \
                         (ITU-R P.676-3 Annex 2 fit)",
                    )));
                }
                let (rain_min, rain_max) = (
                    rain::RAIN_FREQUENCY_VALIDITY_MIN_GHZ,
                    rain::RAIN_FREQUENCY_VALIDITY_MAX_GHZ,
                );
                if *rain_rate_mm_h > 0.0 && (carrier_ghz < rain_min || carrier_ghz > rain_max) {
                    return Err(LeibnizError::validation(format!(
                        "rf propagation carrier frequency {carrier_ghz} GHz is outside the \
                         itu_analytic rain model validity window [{rain_min}, {rain_max}] GHz \
                         (ITU-R P.838-3 coefficient table). Set rain_rate_mm_h to 0 to disable the \
                         rain term for carriers above {rain_max} GHz",
                    )));
                }
                Ok(())
            }
        }
    }
}

/// Inclusive-window check shared by the `ItuAnalytic` numeric fields
/// (magnetics error style: field name, both bounds, got value).
fn check_window(field: &str, value: f64, (min, max): (f64, f64)) -> LeibnizResult<()> {
    if !value.is_finite() || value < min || value > max {
        return Err(LeibnizError::validation(format!(
            "rf propagation config: {field} must be finite and within \
             [{min}, {max}] (got {value})",
        )));
    }
    Ok(())
}

/// Build an RF propagation model from a validated pure-data config.
pub fn build_rf_propagation(
    config: &RfPropagationConfig,
) -> LeibnizResult<Box<dyn RfPropagationModel>> {
    config.validate()?;
    match config {
        RfPropagationConfig::FreeSpaceOnly => Ok(Box::new(FreeSpaceOnlyModel)),
        RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3,
            rain_rate_mm_h,
            rain_exceedance_percent,
            rain_height_km,
            rain_polarization,
        } => Ok(Box::new(ItuAnalyticModel::new(
            *water_vapor_density_g_m3,
            *rain_rate_mm_h,
            *rain_exceedance_percent,
            *rain_height_km,
            *rain_polarization,
        )?)),
    }
}

// Compile-time Send + Sync assertion (always checked, not just during
// tests), matching the idiom in `comms/constraints/link_closure.rs`.
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<FreeSpaceOnlyModel>();
    assert_send_sync::<ItuAnalyticModel>();
};

#[cfg(test)]
mod tests {
    use super::*;

    /// One validated numeric field of the `ItuAnalytic` variant: its
    /// name, inclusive window, and a constructor that plants a probe
    /// value in that field while every other field stays valid.
    struct WindowCase {
        field: &'static str,
        lo: f64,
        hi: f64,
        make: fn(f64) -> RfPropagationConfig,
    }

    fn valid_itu() -> RfPropagationConfig {
        RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: 7.5,
            rain_rate_mm_h: 25.0,
            rain_exceedance_percent: 0.1,
            rain_height_km: 5.0,
            rain_polarization: RainPolarization::Circular,
        }
    }

    fn window_cases() -> [WindowCase; 4] {
        [
            WindowCase {
                field: "water_vapor_density_g_m3",
                lo: 0.0,
                hi: 50.0,
                make: |v| RfPropagationConfig::ItuAnalytic {
                    water_vapor_density_g_m3: v,
                    rain_rate_mm_h: 25.0,
                    rain_exceedance_percent: 0.1,
                    rain_height_km: 5.0,
                    rain_polarization: RainPolarization::Circular,
                },
            },
            WindowCase {
                field: "rain_rate_mm_h",
                lo: 0.0,
                hi: 500.0,
                make: |v| RfPropagationConfig::ItuAnalytic {
                    water_vapor_density_g_m3: 7.5,
                    rain_rate_mm_h: v,
                    rain_exceedance_percent: 0.1,
                    rain_height_km: 5.0,
                    rain_polarization: RainPolarization::Circular,
                },
            },
            WindowCase {
                field: "rain_exceedance_percent",
                lo: 0.001,
                hi: 5.0,
                make: |v| RfPropagationConfig::ItuAnalytic {
                    water_vapor_density_g_m3: 7.5,
                    rain_rate_mm_h: 25.0,
                    rain_exceedance_percent: v,
                    rain_height_km: 5.0,
                    rain_polarization: RainPolarization::Circular,
                },
            },
            WindowCase {
                field: "rain_height_km",
                lo: 0.0,
                hi: 20.0,
                make: |v| RfPropagationConfig::ItuAnalytic {
                    water_vapor_density_g_m3: 7.5,
                    rain_rate_mm_h: 25.0,
                    rain_exceedance_percent: 0.1,
                    rain_height_km: v,
                    rain_polarization: RainPolarization::Circular,
                },
            },
        ]
    }

    #[test]
    fn config_validate_accepts_and_rejects() {
        assert!(RfPropagationConfig::FreeSpaceOnly.validate().is_ok());

        for case in window_cases() {
            // Accept: both inclusive window endpoints and an interior value.
            for good in [case.lo, case.hi, 0.5 * (case.lo + case.hi)] {
                assert!(
                    (case.make)(good).validate().is_ok(),
                    "{} = {good} must be accepted",
                    case.field,
                );
            }
            // Reject: just outside each endpoint and every non-finite value,
            // with a validation error naming the field.
            for bad in [
                case.lo.next_down(),
                case.hi.next_up(),
                f64::NAN,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ] {
                match (case.make)(bad).validate() {
                    Err(LeibnizError::Validation(msg)) => assert!(
                        msg.contains(case.field),
                        "message {msg:?} must name field {}",
                        case.field,
                    ),
                    other => panic!(
                        "{} = {bad} must be rejected with a validation error, got {other:?}",
                        case.field,
                    ),
                }
            }
        }
    }

    /// Carrier-frequency validity check at the boundary where the carrier
    /// is known): FreeSpaceOnly accepts everything finite and positive;
    /// ItuAnalytic enforces the gaseous [1, 57] GHz window always and
    /// the rain [1, 40] GHz window only while the rain term is active.
    #[test]
    fn carrier_frequency_window_check() {
        let free = RfPropagationConfig::FreeSpaceOnly;
        let itu_with_rain = valid_itu(); // rain_rate_mm_h = 25.0
        let itu_no_rain = RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: 7.5,
            rain_rate_mm_h: 0.0,
            rain_exceedance_percent: 0.1,
            rain_height_km: 5.0,
            rain_polarization: RainPolarization::Circular,
        };

        // FreeSpaceOnly: no atmospheric fit, every positive finite
        // carrier is fine (94 GHz W-band included).
        for f_hz in [0.5e9, 8.425e9, 45.0e9, 94.0e9] {
            assert!(free.validate_carrier_frequency_hz(f_hz).is_ok());
        }

        // In-window carriers (both edges inclusive) accepted by both
        // ItuAnalytic variants.
        for f_hz in [1.0e9, 8.425e9, 40.0e9] {
            assert!(itu_with_rain.validate_carrier_frequency_hz(f_hz).is_ok());
            assert!(itu_no_rain.validate_carrier_frequency_hz(f_hz).is_ok());
        }

        // Gaseous-only carriers in (40, 57] GHz: accepted without rain,
        // rejected (naming the rain window) with rain active.
        for f_hz in [45.0e9, 57.0e9] {
            assert!(itu_no_rain.validate_carrier_frequency_hz(f_hz).is_ok());
            match itu_with_rain.validate_carrier_frequency_hz(f_hz) {
                Err(LeibnizError::Validation(msg)) => assert!(
                    msg.contains("rain model validity window [1, 40] GHz"),
                    "message {msg:?} must name the rain window",
                ),
                other => panic!("carrier {f_hz} Hz with rain must be rejected, got {other:?}"),
            }
        }

        // Outside the gaseous window entirely: rejected by both
        // ItuAnalytic variants naming the gaseous window (the 94 GHz
        // case would otherwise silently evaluate at the 57 GHz oxygen
        // shoulder, off by tens of dB).
        for f_hz in [0.5e9, 57.001e9, 94.0e9] {
            for config in [&itu_with_rain, &itu_no_rain] {
                match config.validate_carrier_frequency_hz(f_hz) {
                    Err(LeibnizError::Validation(msg)) => assert!(
                        msg.contains("gaseous model validity window [1, 57] GHz"),
                        "message {msg:?} must name the gaseous window",
                    ),
                    other => panic!("carrier {f_hz} Hz must be rejected, got {other:?}"),
                }
            }
        }

        // Degenerate carriers rejected loudly for ItuAnalytic.
        for bad in [0.0, -1.0e9, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                itu_with_rain.validate_carrier_frequency_hz(bad).is_err(),
                "degenerate carrier {bad} must be rejected",
            );
        }
    }

    #[test]
    fn factory_dispatch() {
        let free_space = build_rf_propagation(&RfPropagationConfig::FreeSpaceOnly).unwrap();
        assert_eq!(free_space.model_id(), "free_space_only");

        let itu = build_rf_propagation(&valid_itu()).unwrap();
        assert_eq!(itu.model_id(), "itu_analytic");

        // An invalid config makes the factory return the validation error,
        // never a built model.
        let invalid = RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: -1.0,
            rain_rate_mm_h: 25.0,
            rain_exceedance_percent: 0.1,
            rain_height_km: 5.0,
            rain_polarization: RainPolarization::Circular,
        };
        let err = build_rf_propagation(&invalid).map(|_| ()).unwrap_err();
        match err {
            LeibnizError::Validation(msg) => assert!(
                msg.contains("water_vapor_density_g_m3"),
                "message {msg:?} must name the field",
            ),
            other => panic!("expected a validation error, got {other:?}"),
        }
    }

    #[test]
    fn raw_rf_kernels_are_not_public_bypass_surfaces() {
        let source = include_str!("mod.rs");
        for module in ["gaseous", "rain"] {
            assert!(source.contains(&format!("mod {module};")));
            assert!(!source.contains(&format!("pub mod {module};")));
        }

        let gaseous_source = include_str!("gaseous.rs");
        let rain_source = include_str!("rain.rs");
        for signature in [
            "pub fn gaseous_specific_attenuation_dry_db_km",
            "pub fn gaseous_specific_attenuation_water_db_km",
            "pub fn gaseous_zenith_attenuation_db",
        ] {
            assert!(!gaseous_source.contains(signature));
        }
        for signature in [
            "pub fn rain_coefficients",
            "pub fn rain_specific_attenuation_db_km",
            "pub fn rain_exceedance_scale",
            "pub fn rain_effective_path_km",
        ] {
            assert!(!rain_source.contains(signature));
        }
    }
}
