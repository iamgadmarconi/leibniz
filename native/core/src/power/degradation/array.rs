//! P9 solar-array degradation factor math (owner: package
//! p9-degradation-core).
//!
//! FROZEN conventions: elapsed mission life in Julian years
//! (`super::years_since` single home); the returned factor is a
//! dimensionless multiplier, always in the half-open interval (0, 1].
//! Pure deterministic math — no RNG, no service plumbing.
//!
//! # DOCUMENTED MODEL STATEMENT: the factor applies ON THE CURRENT AXIS
//!
//! The degradation factor `f` returned by
//! [`ArrayDegradationModel::factor_at_years`] multiplies the array's
//! CURRENT axis — `Isc` and `Imp`. In the P1 simplified explicit IV
//! model (`power/electrical/array.rs` module doc) the cell current at a
//! fixed voltage is LINEAR in irradiance
//! (`isc_a_at(g, t) = (isc_a + alpha * (t - t_ref)) * g / g_ref`, and
//! the exponential voltage-shape bracket carries no irradiance
//! dependence) while `Voc` carries no irradiance dependence at all.
//! Therefore multiplying `Isc` and `Imp` by the factor `f` is
//! ALGEBRAICALLY IDENTICAL to multiplying the effective irradiance `g`
//! by `f`: `I(v, f * g, t) = f * I(v, g, t)` at every voltage. The P9
//! march (package p9-march) implements array degradation exactly this
//! way — as a `g` multiplication — which scales the MPP current and the
//! MPP power by exactly `f` and leaves the MPP voltage unchanged. The
//! milestone key test in `power_degradation_models_p9.rs` asserts this
//! equivalence numerically against the P1 [`SolarArrayModel`] MPP.
//!
//! [`SolarArrayModel`]: crate::power::electrical::SolarArrayModel

use crate::{
    analysis::LeibnizResult,
    mission::power::{ArrayDegradationSpec, degradation::validate_array_degradation},
};

/// Solar-array degradation model lowered from an
/// [`ArrayDegradationSpec`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArrayDegradationModel {
    spec: ArrayDegradationSpec,
}

impl ArrayDegradationModel {
    /// Lower a validated spec into the factor model — the P9 array
    /// spec-to-model lowering single home. Re-validates defensively
    /// through the single validation home
    /// `mission::power::degradation::validate_array_degradation`
    /// (defense in depth, byte-identical messages through either
    /// constructor path — the `SolarArrayModel::from_specs` idiom).
    pub fn from_spec(spec: &ArrayDegradationSpec) -> LeibnizResult<Self> {
        validate_array_degradation(*spec)?;
        Ok(Self { spec: *spec })
    }

    /// Array power factor at `years` of elapsed mission life
    /// (dimensionless multiplier on the current axis — see the module
    /// doc), always in the half-open interval (0, 1].
    ///
    /// FROZEN formulas (fail-soft guard first: non-finite or negative
    /// `years` yields the years-0 factor — NaN must never leak into
    /// the hot path):
    ///
    /// - [`ArrayDegradationSpec::AnnualRate`]:
    ///   `(1.0 - rate_per_year).powf(years)`. A rate of exactly `0.0`
    ///   gives exactly `1.0` for EVERY `years` value: `1.0.powf(x)` is
    ///   exactly `1.0` in IEEE 754 for every finite `x`.
    /// - [`ArrayDegradationSpec::BolEol`]: `years <= 0.0` gives
    ///   `bol_factor` bit-exactly; `years >= eol_years` gives
    ///   `eol_factor` bit-exactly (HOLD beyond end-of-life — no
    ///   extrapolation, a documented modeling choice); otherwise the
    ///   frozen op order
    ///   `bol_factor + (eol_factor - bol_factor) * (years / eol_years)`.
    pub fn factor_at_years(&self, years: f64) -> f64 {
        // Fail-soft: non-finite or negative years is treated as
        // begin-of-life (years 0).
        let years = if years.is_finite() && years > 0.0 {
            years
        } else {
            0.0
        };
        match self.spec {
            ArrayDegradationSpec::AnnualRate { rate_per_year } => {
                (1.0 - rate_per_year).powf(years)
            }
            ArrayDegradationSpec::BolEol {
                bol_factor,
                eol_factor,
                eol_years,
            } => {
                if years <= 0.0 {
                    bol_factor
                } else if years >= eol_years {
                    eol_factor
                } else {
                    bol_factor + (eol_factor - bol_factor) * (years / eol_years)
                }
            }
        }
    }
}
