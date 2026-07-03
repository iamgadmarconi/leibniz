//! Analytic ITU-style atmospheric attenuation model (C3): gaseous (dry
//! air plus water vapor) plus rain composition.
//!
//! FROZEN conventions: Hz/rad in, dB out; attenuation always finite and
//! at least 0.0; fail-soft eval (never panics, never emits NaN), loud
//! `validate` at build time; results below the 5 degree elevation
//! validity floor (`ELEVATION_VALIDITY_FLOOR_RAD` in `environment/rf`)
//! are extrapolations. The gaseous term delegates to the P.676-style
//! math in `environment/rf/gaseous`; the rain term delegates to the
//! P.618/P.838-style math in `environment/rf/rain`.

use super::{RainPolarization, RfPropagationConfig, RfPropagationModel};
use crate::runtime::errors::LeibnizResult;

/// Analytic gaseous plus rain slant-path attenuation model.
///
/// Total attenuation is the sum of the gaseous slant term
/// (`gaseous::gaseous_slant_attenuation_db`, ITU-R P.676 style) and the
/// rain slant term (`rain::rain_slant_attenuation_db`, ITU-R P.618 style)
/// evaluated with the frozen parameters held by this model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ItuAnalyticModel {
    water_vapor_density_g_m3: f64,
    rain_rate_mm_h: f64,
    rain_exceedance_percent: f64,
    rain_height_km: f64,
    rain_polarization: RainPolarization,
}

impl ItuAnalyticModel {
    /// Construct the model from the `ItuAnalytic` config fields.
    ///
    /// Re-validates by constructing the `RfPropagationConfig::ItuAnalytic`
    /// variant and calling `validate` (single-validation-source idiom,
    /// mirroring `DipoleFieldModel::new`).
    pub fn new(
        water_vapor_density_g_m3: f64,
        rain_rate_mm_h: f64,
        rain_exceedance_percent: f64,
        rain_height_km: f64,
        rain_polarization: RainPolarization,
    ) -> LeibnizResult<Self> {
        // Same checks as RfPropagationConfig::validate (single source).
        RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3,
            rain_rate_mm_h,
            rain_exceedance_percent,
            rain_height_km,
            rain_polarization,
        }
        .validate()?;
        Ok(Self {
            water_vapor_density_g_m3,
            rain_rate_mm_h,
            rain_exceedance_percent,
            rain_height_km,
            rain_polarization,
        })
    }
}

impl RfPropagationModel for ItuAnalyticModel {
    fn model_id(&self) -> &'static str {
        "itu_analytic"
    }

    /// Total atmospheric attenuation, dB: gaseous slant term plus rain
    /// slant term (see the struct docs for the P.676/P.618 delegation).
    ///
    /// Fail-soft: non-finite or non-positive `frequency_hz`, or
    /// non-finite `elevation_rad`, returns exactly 0.0; a defensive
    /// final clamp maps any non-finite or negative composite total to
    /// 0.0. Attenuation is therefore never negative, which keeps
    /// atmosphere-degraded contacts a subset of free-space contacts.
    fn attenuation_db(&self, frequency_hz: f64, elevation_rad: f64) -> f64 {
        if !frequency_hz.is_finite() || frequency_hz <= 0.0 || !elevation_rad.is_finite() {
            return 0.0;
        }
        let total = super::gaseous::gaseous_slant_attenuation_db(
            frequency_hz,
            elevation_rad,
            self.water_vapor_density_g_m3,
        ) + super::rain::rain_slant_attenuation_db(
            frequency_hz,
            elevation_rad,
            self.rain_rate_mm_h,
            self.rain_height_km,
            self.rain_exceedance_percent,
            self.rain_polarization,
        );
        if !total.is_finite() || total < 0.0 {
            return 0.0;
        }
        total
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::{
        environment::rf::{ELEVATION_VALIDITY_FLOOR_RAD, gaseous, rain},
        runtime::errors::LeibnizError,
    };

    const WATER_VAPOR_DENSITY_G_M3: f64 = 7.5;
    const RAIN_RATE_MM_H: f64 = 25.0;
    const RAIN_EXCEEDANCE_PERCENT: f64 = 0.1;
    const RAIN_HEIGHT_KM: f64 = 5.0;
    const RAIN_POLARIZATION: RainPolarization = RainPolarization::Circular;

    fn model() -> ItuAnalyticModel {
        ItuAnalyticModel::new(
            WATER_VAPOR_DENSITY_G_M3,
            RAIN_RATE_MM_H,
            RAIN_EXCEEDANCE_PERCENT,
            RAIN_HEIGHT_KM,
            RAIN_POLARIZATION,
        )
        .unwrap()
    }

    /// The model output bit-equals the direct sum of the pub sibling-module
    /// slant terms with identical arguments — regardless of whether the
    /// siblings are stubs or finished models.
    #[test]
    fn itu_composition_identity() {
        let model = model();
        let pairs_hz_rad = [
            (2.2e9, FRAC_PI_2),
            (8.4e9, 0.5),
            (26.0e9, 0.2),
            (32.0e9, ELEVATION_VALIDITY_FLOOR_RAD),
            (60.0e9, 0.03),
        ];
        for (frequency_hz, elevation_rad) in pairs_hz_rad {
            let expected = gaseous::gaseous_slant_attenuation_db(
                frequency_hz,
                elevation_rad,
                WATER_VAPOR_DENSITY_G_M3,
            ) + rain::rain_slant_attenuation_db(
                frequency_hz,
                elevation_rad,
                RAIN_RATE_MM_H,
                RAIN_HEIGHT_KM,
                RAIN_EXCEEDANCE_PERCENT,
                RAIN_POLARIZATION,
            );
            let got = model.attenuation_db(frequency_hz, elevation_rad);
            assert_eq!(
                got.to_bits(),
                expected.to_bits(),
                "composition identity at f = {frequency_hz} Hz, el = {elevation_rad} rad: \
                 got {got}, expected {expected}",
            );
        }
    }

    #[test]
    fn itu_fail_soft_and_invariant() {
        let model = model();
        let frequencies_hz = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -8.4e9,
            0.0,
            2.2e9,
            8.4e9,
            32.0e9,
        ];
        let elevations_rad = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -0.2,
            0.0,
            0.05,
            0.5,
            FRAC_PI_2,
        ];
        for &frequency_hz in &frequencies_hz {
            for &elevation_rad in &elevations_rad {
                let attenuation_db = model.attenuation_db(frequency_hz, elevation_rad);
                assert!(
                    attenuation_db.is_finite(),
                    "attenuation at f = {frequency_hz} Hz, el = {elevation_rad} rad \
                     must be finite (never NaN), got {attenuation_db}",
                );
                assert!(
                    attenuation_db >= 0.0,
                    "attenuation at f = {frequency_hz} Hz, el = {elevation_rad} rad \
                     must be at least 0.0, got {attenuation_db}",
                );
                let degenerate =
                    !frequency_hz.is_finite() || frequency_hz <= 0.0 || !elevation_rad.is_finite();
                if degenerate {
                    assert_eq!(
                        attenuation_db.to_bits(),
                        0.0f64.to_bits(),
                        "degenerate input f = {frequency_hz} Hz, el = {elevation_rad} rad \
                         must return exactly +0.0",
                    );
                }
            }
        }
    }

    /// `ItuAnalyticModel::new` rejects each out-of-window field with the
    /// same message substrings as config validate (single validation
    /// source proven).
    #[test]
    fn itu_new_revalidates() {
        type Build = fn(f64) -> LeibnizResult<ItuAnalyticModel>;
        let cases: [(&str, Build, f64, f64); 4] = [
            (
                "water_vapor_density_g_m3",
                |v| {
                    ItuAnalyticModel::new(
                        v,
                        RAIN_RATE_MM_H,
                        RAIN_EXCEEDANCE_PERCENT,
                        RAIN_HEIGHT_KM,
                        RAIN_POLARIZATION,
                    )
                },
                -0.001,
                50.001,
            ),
            (
                "rain_rate_mm_h",
                |v| {
                    ItuAnalyticModel::new(
                        WATER_VAPOR_DENSITY_G_M3,
                        v,
                        RAIN_EXCEEDANCE_PERCENT,
                        RAIN_HEIGHT_KM,
                        RAIN_POLARIZATION,
                    )
                },
                -0.001,
                500.001,
            ),
            (
                "rain_exceedance_percent",
                |v| {
                    ItuAnalyticModel::new(
                        WATER_VAPOR_DENSITY_G_M3,
                        RAIN_RATE_MM_H,
                        v,
                        RAIN_HEIGHT_KM,
                        RAIN_POLARIZATION,
                    )
                },
                0.0009,
                5.001,
            ),
            (
                "rain_height_km",
                |v| {
                    ItuAnalyticModel::new(
                        WATER_VAPOR_DENSITY_G_M3,
                        RAIN_RATE_MM_H,
                        RAIN_EXCEEDANCE_PERCENT,
                        v,
                        RAIN_POLARIZATION,
                    )
                },
                -0.001,
                20.001,
            ),
        ];
        for (field, build, low, high) in cases {
            for bad in [low, high, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                match build(bad) {
                    Err(LeibnizError::Validation(msg)) => assert!(
                        msg.contains(field),
                        "message {msg:?} must name field {field}",
                    ),
                    Err(other) => {
                        panic!("{field} = {bad} must give a validation error, got {other:?}")
                    }
                    Ok(_) => panic!("{field} = {bad} must be rejected by new"),
                }
            }
        }
    }
}
