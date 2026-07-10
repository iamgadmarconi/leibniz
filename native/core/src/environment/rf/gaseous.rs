//! Gaseous (dry air plus water vapor) attenuation home (C3).
//!
//! FROZEN conventions: Hz in, dB (or dB/km) out; attenuation always
//! finite and at least 0.0; fail-soft (never panics, never emits NaN);
//! results below the 5 degree elevation validity floor
//! (`ELEVATION_VALIDITY_FLOOR_RAD` in `environment/rf`) are
//! extrapolations outside the analytic model's stated validity.
//!
//! Model: simplified analytic approximations from ITU-R Recommendation
//! P.676-3, Annex 2 ("Approximate estimation of gaseous attenuation in
//! the frequency range 1-350 GHz"), also reproduced in Ippolito,
//! *Satellite Communications Systems Engineering* (Wiley, 2008), ch. 8.
//! Specific attenuations (dB/km) are integrated to zenith totals (dB)
//! with equivalent heights, then scaled to slant paths with a cosecant
//! (flat-slab) law floored at the 5 degree elevation validity floor:
//! the flat-slab model diverges at the horizon, so below the floor the
//! value is clamped flat to the floor value, keeping the function
//! continuous in elevation — which the downstream Brent root refinement
//! in the access engine requires.
//!
//! VALIDITY NOTE: P.676-3 states the cosecant slant-path formula for
//! elevations of 10 degrees and above, so results between the 5 degree
//! floor and 10 degrees are already extrapolations of the GASEOUS term
//! (the 5 degree floor matches the stated lower edge of the P.618 rain
//! geometry in `environment/rf/rain`, and is kept identical across both
//! modules for the continuity contract, not as a P.676 validity claim).
//! The carrier-frequency validity window is `[1, 57]` GHz (pub consts
//! below): eval flat-clamps outside it (fail-soft), while
//! `RfPropagationConfig::validate_carrier_frequency_hz` in
//! `environment/rf` rejects out-of-window carriers loudly at the
//! request boundary, where the carrier is known.
//!
//! Fail-soft contract (environment eval convention, like eclipse
//! returning 1.0 fully lit): every public function returns exactly 0.0
//! for degenerate input (non-finite or non-positive frequency,
//! non-finite or negative water-vapor density, non-finite elevation)
//! and clamps pathological-but-guard-passing overflow to a finite
//! non-negative value, so outputs are always finite and at least 0.0.

use super::ELEVATION_VALIDITY_FLOOR_RAD;

/// UNITS NOTE — named unit-conversion point: public boundaries take Hz
/// (FROZEN units convention); the P.676-style analytic fits below are
/// parameterized in GHz.
const HZ_TO_GHZ: f64 = 1.0e-9;

/// Lower edge, GHz, of the flat frequency-validity clamp: the simplified
/// dry-air/water-vapor fits (ITU-R P.676-3 Annex 2; Ippolito ch. 8) are
/// stated for frequencies above about 1 GHz. Visible to the parent so the request-boundary
/// carrier check (`RfPropagationConfig::validate_carrier_frequency_hz`)
/// shares the single source of truth.
pub(super) const FREQUENCY_VALIDITY_MIN_GHZ: f64 = 1.0;

/// Upper edge, GHz, of the flat frequency-validity clamp: the dry-air
/// approximation (ITU-R P.676-3 Annex 2; Ippolito ch. 8) is valid below
/// the 60 GHz oxygen absorption complex; 57 GHz is the fit's stated
/// upper edge. Frequencies outside the window clamp flat at both edges
/// (internal defensive behavior); the request boundary rejects them loudly. Visible to
/// the carrier check shares the single source of truth.
pub(super) const FREQUENCY_VALIDITY_MAX_GHZ: f64 = 57.0;

/// Dry-air equivalent height, km, for the zenith integration
/// (frequencies below the 57 GHz oxygen-complex edge). Source: ITU-R
/// P.676-3 Annex 2 (h_o = 6 km); Ippolito ch. 8.
const H_DRY_KM: f64 = 6.0;

/// Guarded Hz-to-GHz conversion: `None` for non-finite or non-strictly-
/// positive frequencies (the fail-soft "return exactly 0.0" cases),
/// otherwise the frequency in GHz flat-clamped into the model validity
/// window [`FREQUENCY_VALIDITY_MIN_GHZ`, `FREQUENCY_VALIDITY_MAX_GHZ`].
fn clamped_frequency_ghz(frequency_hz: f64) -> Option<f64> {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
        return None;
    }
    Some((frequency_hz * HZ_TO_GHZ).clamp(FREQUENCY_VALIDITY_MIN_GHZ, FREQUENCY_VALIDITY_MAX_GHZ))
}

/// Fail-soft output clamp. The analytic kernels are finite and strictly
/// positive on the physical domain, so this is a bit-exact identity
/// there (the bit-equality guarantees are unaffected). It only engages
/// for pathological guard-passing inputs: overflow of the water term
/// under absurd finite densities clamps to `f64::MAX`, and a negative
/// cosecant from a non-physical elevation above pi clamps to 0.0.
/// Outputs are therefore always finite, at least 0.0, and never NaN.
fn fail_soft_db(value: f64) -> f64 {
    if value.is_nan() || value < 0.0 {
        0.0
    } else if value.is_infinite() {
        // +INFINITY here (negatives were handled above).
        f64::MAX
    } else {
        value
    }
}

/// Dry-air specific attenuation kernel, dB/km; `f_ghz` must already be
/// clamped into the validity window.
///
/// gamma_o(f) = (7.19e-3 + 6.09/(f^2 + 0.227)
///               + 4.81/((f - 57)^2 + 1.50)) * f^2 * 1e-3
///
/// All coefficients from ITU-R P.676-3 Annex 2 (dry air, f below
/// 57 GHz); reproduced in Ippolito, *Satellite Communications Systems
/// Engineering*, ch. 8.
fn dry_specific_attenuation_db_km(f_ghz: f64) -> f64 {
    let f = f_ghz;
    (7.19e-3 + 6.09 / (f * f + 0.227) + 4.81 / ((f - 57.0) * (f - 57.0) + 1.50)) * f * f * 1.0e-3
}

/// Water-vapor specific attenuation kernel, dB/km; `f_ghz` must already
/// be clamped into the validity window and `rho_g_m3` must be finite
/// and non-negative.
///
/// gamma_w(f, rho) = (0.050 + 0.0021 rho + 3.6/((f - 22.2)^2 + 8.5)
///                    + 10.6/((f - 183.3)^2 + 9.0)
///                    + 8.9/((f - 325.4)^2 + 26.3)) * f^2 * rho * 1e-4
///
/// Resonance-line centers (22.2, 183.3, 325.4 GHz) and all coefficients
/// from ITU-R P.676-3 Annex 2 (water vapor, f below 350 GHz);
/// reproduced in Ippolito, *Satellite Communications Systems
/// Engineering*, ch. 8.
fn water_specific_attenuation_db_km(f_ghz: f64, rho_g_m3: f64) -> f64 {
    let f = f_ghz;
    (0.050
        + 0.0021 * rho_g_m3
        + 3.6 / ((f - 22.2) * (f - 22.2) + 8.5)
        + 10.6 / ((f - 183.3) * (f - 183.3) + 9.0)
        + 8.9 / ((f - 325.4) * (f - 325.4) + 26.3))
        * f
        * f
        * rho_g_m3
        * 1.0e-4
}

/// Water-vapor equivalent height, km (clear-air value); `f_ghz` must
/// already be clamped into the validity window.
///
/// h_w(f) = 1.6 * (1 + 3.0/((f - 22.2)^2 + 5.0))
///
/// Coefficients from ITU-R P.676-3 Annex 2 (clear-air equivalent
/// height, 22.2 GHz line enhancement); reproduced in Ippolito, ch. 8.
fn water_vapor_equivalent_height_km(f_ghz: f64) -> f64 {
    let f = f_ghz;
    1.6 * (1.0 + 3.0 / ((f - 22.2) * (f - 22.2) + 5.0))
}

/// Guarded zenith attenuation, dB: `None` for the degenerate frequency /
/// water-vapor-density cases (the public fns map that to exactly 0.0).
///
/// A_zenith = gamma_o * H_DRY + gamma_w * h_w
fn zenith_attenuation_db_checked(frequency_hz: f64, water_vapor_density_g_m3: f64) -> Option<f64> {
    let f_ghz = clamped_frequency_ghz(frequency_hz)?;
    let rho = water_vapor_density_g_m3;
    if !rho.is_finite() || rho < 0.0 {
        return None;
    }
    let dry_db = dry_specific_attenuation_db_km(f_ghz) * H_DRY_KM;
    // rho == 0.0 is valid dry-only air: the water term is exactly 0.0
    // (this also normalizes a -0.0 density to a +0.0 term).
    let water_db = if rho == 0.0 {
        0.0
    } else {
        water_specific_attenuation_db_km(f_ghz, rho) * water_vapor_equivalent_height_km(f_ghz)
    };
    Some(dry_db + water_db)
}

/// Dry-air specific attenuation, dB/km, at carrier `frequency_hz` (Hz).
///
/// Fail-soft: exactly 0.0 for non-finite or non-strictly-positive
/// frequency; otherwise finite and at least 0.0.
#[cfg(test)]
fn gaseous_specific_attenuation_dry_db_km(frequency_hz: f64) -> f64 {
    match clamped_frequency_ghz(frequency_hz) {
        Some(f_ghz) => fail_soft_db(dry_specific_attenuation_db_km(f_ghz)),
        None => 0.0,
    }
}

/// Water-vapor specific attenuation, dB/km, at carrier `frequency_hz`
/// (Hz) and surface water-vapor density `water_vapor_density_g_m3`
/// (g/m^3).
///
/// Fail-soft: exactly 0.0 for non-finite or non-strictly-positive
/// frequency and for non-finite or negative density (density 0.0 is
/// valid dry-only air and also yields exactly 0.0); otherwise finite
/// and at least 0.0.
#[cfg(test)]
fn gaseous_specific_attenuation_water_db_km(
    frequency_hz: f64,
    water_vapor_density_g_m3: f64,
) -> f64 {
    let Some(f_ghz) = clamped_frequency_ghz(frequency_hz) else {
        return 0.0;
    };
    let rho = water_vapor_density_g_m3;
    if !rho.is_finite() || rho < 0.0 {
        return 0.0;
    }
    if rho == 0.0 {
        // Dry-only air: exactly 0.0 (also normalizes -0.0 to +0.0).
        return 0.0;
    }
    fail_soft_db(water_specific_attenuation_db_km(f_ghz, rho))
}

/// Total zenith (90 degree elevation) gaseous attenuation, dB:
/// equivalent-height integration A = gamma_o * H_DRY + gamma_w * h_w
/// (ITU-R P.676-3 Annex 2; Ippolito ch. 8).
///
/// Fail-soft: exactly 0.0 for non-finite or non-strictly-positive
/// frequency and for non-finite or negative density; otherwise finite
/// and at least 0.0.
#[cfg(test)]
fn gaseous_zenith_attenuation_db(frequency_hz: f64, water_vapor_density_g_m3: f64) -> f64 {
    match zenith_attenuation_db_checked(frequency_hz, water_vapor_density_g_m3) {
        Some(zenith_db) => fail_soft_db(zenith_db),
        None => 0.0,
    }
}

/// Slant-path gaseous attenuation, dB, at station-local elevation
/// `elevation_rad` (rad): cosecant (flat-slab) scaling of the zenith
/// value, A_slant = A_zenith / sin(max(elevation, floor)).
///
/// The validity floor is 5 degrees ([`ELEVATION_VALIDITY_FLOOR_RAD`]):
/// the flat-slab model diverges at the horizon, so below the floor the
/// value is clamped flat (bit-exactly) to the floor value. This keeps
/// the function continuous in elevation, which the downstream Brent
/// root refinement in the access engine requires.
///
/// Fail-soft: exactly 0.0 for non-finite elevation, non-finite or
/// non-strictly-positive frequency, or non-finite or negative density;
/// otherwise finite and at least 0.0.
pub(super) fn gaseous_slant_attenuation_db(
    frequency_hz: f64,
    elevation_rad: f64,
    water_vapor_density_g_m3: f64,
) -> f64 {
    if !elevation_rad.is_finite() {
        return 0.0;
    }
    let Some(zenith_db) = zenith_attenuation_db_checked(frequency_hz, water_vapor_density_g_m3)
    else {
        return 0.0;
    };
    let el_eff_rad = elevation_rad.max(ELEVATION_VALIDITY_FLOOR_RAD);
    fail_soft_db(zenith_db / el_eff_rad.sin())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;

    /// Named inverse of the implementation's HZ_TO_GHZ for building test
    /// inputs (exact for the grid values used here).
    const GHZ_TO_HZ: f64 = 1.0e9;

    fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, label: &str) {
        if expected == 0.0 {
            // Exact 0.0 comparison when the expected value is 0.
            assert!(
                actual.to_bits() == 0.0_f64.to_bits(),
                "{label}: actual {actual:e}, expected exactly 0.0",
            );
            return;
        }
        let err = (actual - expected).abs();
        assert!(
            err <= rel_tol * expected.abs(),
            "{label}: actual {actual:e}, expected {expected:e}, |err| = {err:e} > rel {rel_tol:e}",
        );
    }

    // Independent raw-f64 oracles: the frozen ITU-R P.676-3 Annex 2 /
    // Ippolito ch. 8 formulas recomputed here with literal coefficients
    // (deliberately not calling the implementation helpers).

    fn oracle_gamma_o(f: f64) -> f64 {
        (7.19e-3 + 6.09 / (f * f + 0.227) + 4.81 / ((f - 57.0) * (f - 57.0) + 1.50))
            * f
            * f
            * 1.0e-3
    }

    fn oracle_gamma_w(f: f64, rho: f64) -> f64 {
        (0.050
            + 0.0021 * rho
            + 3.6 / ((f - 22.2) * (f - 22.2) + 8.5)
            + 10.6 / ((f - 183.3) * (f - 183.3) + 9.0)
            + 8.9 / ((f - 325.4) * (f - 325.4) + 26.3))
            * f
            * f
            * rho
            * 1.0e-4
    }

    #[test]
    fn closed_form_recompute() {
        let freqs_ghz = [1.0, 2.295, 8.42, 22.235, 31.0, 45.0, 57.0];
        let rhos = [0.0, 7.5, 20.0];
        for f_ghz in freqs_ghz {
            let frequency_hz = f_ghz * GHZ_TO_HZ;
            assert_rel_close(
                gaseous_specific_attenuation_dry_db_km(frequency_hz),
                oracle_gamma_o(f_ghz),
                1.0e-12,
                &format!("gamma_o({f_ghz} GHz)"),
            );
            for rho in rhos {
                assert_rel_close(
                    gaseous_specific_attenuation_water_db_km(frequency_hz, rho),
                    oracle_gamma_w(f_ghz, rho),
                    1.0e-12,
                    &format!("gamma_w({f_ghz} GHz, rho {rho})"),
                );
            }
        }
        // Magnitude sanity anchor from the work-package spec.
        assert_rel_close(
            gaseous_specific_attenuation_dry_db_km(8.42 * GHZ_TO_HZ),
            6.7e-3,
            5.0e-2,
            "gamma_o(8.42 GHz) magnitude",
        );
    }

    /// MILESTONE KEY TEST — zenith totals bracket published reference
    /// values at the 0.1 dB class (the C3 plan oracle): every bracket is
    /// at most 0.12 dB wide, so a transcription error shifting the total
    /// by 0.1 dB or more fails here (and by any amount at all fails the
    /// independent pinned-value test below).
    #[test]
    fn published_reference_anchors() {
        // S-band, DSN 810-005 (module 105, atmospheric attenuation)
        // class: about 0.03 to 0.04 dB zenith at Goldstone-like humidity.
        let s_band_db = gaseous_zenith_attenuation_db(2.295 * GHZ_TO_HZ, 7.5);
        assert!(
            (0.030..=0.042).contains(&s_band_db),
            "S-band 2.295 GHz zenith {s_band_db} dB outside [0.030, 0.042]",
        );
        // X-band, DSN 810-005 class: about 0.05 dB zenith.
        let x_band_db = gaseous_zenith_attenuation_db(8.420 * GHZ_TO_HZ, 7.5);
        assert!(
            (0.040..=0.056).contains(&x_band_db),
            "X-band 8.420 GHz zenith {x_band_db} dB outside [0.040, 0.056]",
        );
        // 22.235 GHz water-vapor resonance line, literature class (e.g.
        // Ippolito ch. 8) 0.5 to 0.6 dB zenith at rho 7.5 g/m^3; the
        // bracket is 0.12 dB wide around that class (0.1 dB class).
        let k_band_db = gaseous_zenith_attenuation_db(22.235 * GHZ_TO_HZ, 7.5);
        assert!(
            (0.48..=0.60).contains(&k_band_db),
            "22.235 GHz zenith {k_band_db} dB outside [0.48, 0.60]",
        );
    }

    /// MILESTONE KEY TEST — zenith totals equal INDEPENDENTLY pinned
    /// reference values (1e-12 relative). The literals below were
    /// produced by an out-of-crate recompute (Python/IEEE-754 double) of
    /// the published ITU-R P.676-3 Annex 2 / Ippolito ch. 8 formulas —
    /// they are fixed decimal constants, NOT derived by calling the
    /// implementation or its helpers — so ANY mistyped coefficient in
    /// the dry/water kernels or the equivalent heights (e.g. 10.6 in the
    /// 183.3 GHz water term) fails this test even when the shift is far
    /// below the 0.1 dB bracket resolution of the published anchors.
    #[test]
    fn zenith_pinned_independent_values() {
        // (f GHz, rho g/m^3, zenith dB pinned from the independent
        // recompute of the published formulas)
        let pins = [
            (2.295, 7.5, 0.03578616223910116),
            (8.42, 7.5, 0.04763325159379208),
            (22.235, 7.5, 0.534464363342136),
            (31.0, 20.0, 0.5474292149474369),
            (45.0, 7.5, 0.7045224243291064),
            (57.0, 7.5, 62.95905360104405),
        ];
        for (f_ghz, rho, expected_db) in pins {
            assert_rel_close(
                gaseous_zenith_attenuation_db(f_ghz * GHZ_TO_HZ, rho),
                expected_db,
                1.0e-12,
                &format!("pinned zenith at {f_ghz} GHz, rho {rho}"),
            );
        }
    }

    #[test]
    fn water_line_peak() {
        let at_line = gaseous_specific_attenuation_water_db_km(22.2 * GHZ_TO_HZ, 7.5);
        let below = gaseous_specific_attenuation_water_db_km(15.0 * GHZ_TO_HZ, 7.5);
        let above = gaseous_specific_attenuation_water_db_km(28.0 * GHZ_TO_HZ, 7.5);
        assert!(
            at_line > below,
            "gamma_w(22.2 GHz) = {at_line} not > gamma_w(15 GHz) = {below}",
        );
        assert!(
            at_line > above,
            "gamma_w(22.2 GHz) = {at_line} not > gamma_w(28 GHz) = {above}",
        );
    }

    /// MILESTONE KEY TEST — cosecant scaling is exact against the zenith
    /// value and the sub-floor clamp is flat and bit-exact.
    #[test]
    fn secant_scaling_exact_vs_zenith() {
        let frequency_hz = 8.42 * GHZ_TO_HZ;
        let rho = 7.5;
        let zenith_db = gaseous_zenith_attenuation_db(frequency_hz, rho);
        assert!(zenith_db > 0.0);

        // sin(pi/2) is exactly 1.0 in f64, so the division is a bit
        // identity: slant at zenith bit-equals the zenith value.
        let at_zenith_db = gaseous_slant_attenuation_db(frequency_hz, FRAC_PI_2, rho);
        assert_eq!(
            at_zenith_db.to_bits(),
            zenith_db.to_bits(),
            "slant at pi/2 must bit-equal zenith",
        );

        // slant * sin(el) recovers zenith to 1e-12 relative.
        for el_deg in [10.0_f64, 30.0, 60.0] {
            let el_rad = el_deg.to_radians();
            let slant_db = gaseous_slant_attenuation_db(frequency_hz, el_rad, rho);
            assert_rel_close(
                slant_db * el_rad.sin(),
                zenith_db,
                1.0e-12,
                &format!("slant * sin at {el_deg} deg"),
            );
        }

        // Below the validity floor the clamp is flat and exact: the value
        // bit-equals the value at exactly the floor.
        let at_floor_db =
            gaseous_slant_attenuation_db(frequency_hz, ELEVATION_VALIDITY_FLOOR_RAD, rho);
        for el_rad in [
            0.0,
            -20.0_f64.to_radians(),
            1.0_f64.to_radians(),
            ELEVATION_VALIDITY_FLOOR_RAD - 1.0e-12,
        ] {
            let below_floor_db = gaseous_slant_attenuation_db(frequency_hz, el_rad, rho);
            assert_eq!(
                below_floor_db.to_bits(),
                at_floor_db.to_bits(),
                "slant at el {el_rad} rad must bit-equal the floor value",
            );
        }

        // Continuity across the floor (required by the downstream Brent
        // root refinement in the access engine).
        let just_above_db =
            gaseous_slant_attenuation_db(frequency_hz, ELEVATION_VALIDITY_FLOOR_RAD + 1.0e-9, rho);
        assert!(
            (just_above_db - at_floor_db).abs() <= 1.0e-6,
            "discontinuity at the floor: {just_above_db} vs {at_floor_db}",
        );
    }

    #[test]
    fn frequency_clamp_flat() {
        let rho = 7.5;
        // Below the window: 0.5 GHz clamps flat onto the 1 GHz edge.
        assert_eq!(
            gaseous_specific_attenuation_dry_db_km(0.5 * GHZ_TO_HZ).to_bits(),
            gaseous_specific_attenuation_dry_db_km(1.0 * GHZ_TO_HZ).to_bits(),
        );
        assert_eq!(
            gaseous_specific_attenuation_water_db_km(0.5 * GHZ_TO_HZ, rho).to_bits(),
            gaseous_specific_attenuation_water_db_km(1.0 * GHZ_TO_HZ, rho).to_bits(),
        );
        assert_eq!(
            gaseous_zenith_attenuation_db(0.5 * GHZ_TO_HZ, rho).to_bits(),
            gaseous_zenith_attenuation_db(1.0 * GHZ_TO_HZ, rho).to_bits(),
        );
        // Above the window: 60 GHz clamps flat onto the 57 GHz edge.
        assert_eq!(
            gaseous_specific_attenuation_dry_db_km(60.0 * GHZ_TO_HZ).to_bits(),
            gaseous_specific_attenuation_dry_db_km(57.0 * GHZ_TO_HZ).to_bits(),
        );
        assert_eq!(
            gaseous_specific_attenuation_water_db_km(60.0 * GHZ_TO_HZ, rho).to_bits(),
            gaseous_specific_attenuation_water_db_km(57.0 * GHZ_TO_HZ, rho).to_bits(),
        );
        assert_eq!(
            gaseous_zenith_attenuation_db(60.0 * GHZ_TO_HZ, rho).to_bits(),
            gaseous_zenith_attenuation_db(57.0 * GHZ_TO_HZ, rho).to_bits(),
        );
    }

    #[test]
    fn rho_monotone() {
        let frequency_hz = 8.42 * GHZ_TO_HZ;
        let mut prev = f64::NEG_INFINITY;
        for rho in [0.0, 2.5, 7.5, 15.0, 30.0] {
            let zenith_db = gaseous_zenith_attenuation_db(frequency_hz, rho);
            assert!(
                zenith_db > prev,
                "zenith at rho {rho} = {zenith_db} not strictly above {prev}",
            );
            prev = zenith_db;
        }
    }

    #[test]
    fn fail_soft_never_nan() {
        let adversarial = [
            0.0,
            -0.0,
            1.0,
            -1.0,
            1.0e-300,
            1.0e300,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        let mut freqs = adversarial.to_vec();
        freqs.extend([2.295 * GHZ_TO_HZ, 8.42 * GHZ_TO_HZ, 22.235 * GHZ_TO_HZ]);
        let mut els = adversarial.to_vec();
        els.extend([
            FRAC_PI_2,
            30.0_f64.to_radians(),
            ELEVATION_VALIDITY_FLOOR_RAD,
        ]);
        let mut rhos = adversarial.to_vec();
        rhos.extend([7.5, 20.0]);

        let assert_fail_soft = |value: f64, label: &str| {
            assert!(
                value.is_finite() && value >= 0.0,
                "{label} = {value} must be finite and at least 0.0",
            );
        };

        for &frequency_hz in &freqs {
            assert_fail_soft(
                gaseous_specific_attenuation_dry_db_km(frequency_hz),
                &format!("dry(f {frequency_hz})"),
            );
            for &rho in &rhos {
                assert_fail_soft(
                    gaseous_specific_attenuation_water_db_km(frequency_hz, rho),
                    &format!("water(f {frequency_hz}, rho {rho})"),
                );
                assert_fail_soft(
                    gaseous_zenith_attenuation_db(frequency_hz, rho),
                    &format!("zenith(f {frequency_hz}, rho {rho})"),
                );
                for &el_rad in &els {
                    assert_fail_soft(
                        gaseous_slant_attenuation_db(frequency_hz, el_rad, rho),
                        &format!("slant(f {frequency_hz}, el {el_rad}, rho {rho})"),
                    );
                }
            }
        }

        // Degenerate frequency (non-finite or not strictly positive)
        // returns exactly 0.0 (bit-equality) from every function.
        let zero_bits = 0.0_f64.to_bits();
        for bad_hz in [0.0, -0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                gaseous_specific_attenuation_dry_db_km(bad_hz).to_bits(),
                zero_bits,
                "dry(f {bad_hz}) must be exactly 0.0",
            );
            assert_eq!(
                gaseous_specific_attenuation_water_db_km(bad_hz, 7.5).to_bits(),
                zero_bits,
                "water(f {bad_hz}) must be exactly 0.0",
            );
            assert_eq!(
                gaseous_zenith_attenuation_db(bad_hz, 7.5).to_bits(),
                zero_bits,
                "zenith(f {bad_hz}) must be exactly 0.0",
            );
            assert_eq!(
                gaseous_slant_attenuation_db(bad_hz, FRAC_PI_2, 7.5).to_bits(),
                zero_bits,
                "slant(f {bad_hz}) must be exactly 0.0",
            );
        }
        // Degenerate density (non-finite or negative; 0.0 is valid
        // dry-only) returns exactly 0.0 from the water-bearing functions
        // (zenith keeps its dry term only for valid 0.0 density, so only
        // truly degenerate densities are checked here).
        for bad_rho in [-1.0, -1.0e300, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                gaseous_specific_attenuation_water_db_km(8.42 * GHZ_TO_HZ, bad_rho).to_bits(),
                zero_bits,
                "water(rho {bad_rho}) must be exactly 0.0",
            );
            assert_eq!(
                gaseous_zenith_attenuation_db(8.42 * GHZ_TO_HZ, bad_rho).to_bits(),
                zero_bits,
                "zenith(rho {bad_rho}) must be exactly 0.0",
            );
            assert_eq!(
                gaseous_slant_attenuation_db(8.42 * GHZ_TO_HZ, FRAC_PI_2, bad_rho).to_bits(),
                zero_bits,
                "slant(rho {bad_rho}) must be exactly 0.0",
            );
        }
        // Valid 0.0 density: dry-only water term is exactly 0.0.
        assert_eq!(
            gaseous_specific_attenuation_water_db_km(8.42 * GHZ_TO_HZ, 0.0).to_bits(),
            zero_bits,
        );
        // Degenerate (non-finite) elevation returns exactly 0.0 from the
        // slant function.
        for bad_el in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                gaseous_slant_attenuation_db(8.42 * GHZ_TO_HZ, bad_el, 7.5).to_bits(),
                zero_bits,
                "slant(el {bad_el}) must be exactly 0.0",
            );
        }
    }
}
