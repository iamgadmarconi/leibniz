//! Rain attenuation home (C3).
//!
//! Classic analytic ITU-R rain attenuation, legacy closed form:
//! specific attenuation `gamma_R = k * R^alpha` with the regression
//! coefficients of ITU-R Recommendation P.838-3, an effective slant
//! path through the rain layer with the horizontal path-reduction
//! factor, and the closed-form exceedance-probability scaling of
//! ITU-R Recommendation P.618 (see also Ippolito, "Radiowave
//! Propagation in Satellite Communications").
//!
//! FROZEN conventions: Hz in, dB (or dB/km) out; path lengths in km;
//! attenuation always finite and at least 0.0; fail-soft (never
//! panics, never emits NaN); results below the 5 degree elevation
//! validity floor (`ELEVATION_VALIDITY_FLOOR_RAD` in `environment/rf`,
//! same flat clamp as the gaseous module) are extrapolations outside
//! the analytic model's stated validity. No file I/O: every
//! coefficient is embedded with a source comment (plan mandate).

use super::{ELEVATION_VALIDITY_FLOOR_RAD, RainPolarization};

/// Lower edge, GHz, of the rain-coefficient table's flat frequency
/// clamp (first table row). Visible to the parent so the request-boundary carrier check
/// (`RfPropagationConfig::validate_carrier_frequency_hz`) shares the
/// single source of truth.
pub(super) const RAIN_FREQUENCY_VALIDITY_MIN_GHZ: f64 = 1.0;

/// Upper edge, GHz, of the rain-coefficient table's flat frequency
/// clamp (last table row). Eval flat-clamps outside the window
/// (fail-soft); the request boundary rejects out-of-window carriers
/// loudly when the rain term is active. Visible to the parent so the carrier check shares
/// the single source of truth.
pub(super) const RAIN_FREQUENCY_VALIDITY_MAX_GHZ: f64 = 40.0;

/// Regression coefficients for rain specific attenuation, rows of
/// `(f_ghz, k_h, alpha_h, k_v, alpha_v)`.
///
/// Every row is transcribed from ITU-R Recommendation P.838-3
/// ("Specific attenuation model for rain for use in prediction
/// methods"), regression coefficients for rain specific attenuation.
/// Documented validity window: [`RAIN_FREQUENCY_VALIDITY_MIN_GHZ`] to
/// [`RAIN_FREQUENCY_VALIDITY_MAX_GHZ`] (flat clamp at the edges).
static RAIN_COEFFICIENT_TABLE: [(f64, f64, f64, f64, f64); 13] = [
    // ITU-R P.838-3, 1 GHz
    (1.0, 0.0000259, 0.9691, 0.0000308, 0.8592),
    // ITU-R P.838-3, 2 GHz
    (2.0, 0.0000847, 1.0664, 0.0000998, 0.9490),
    // ITU-R P.838-3, 4 GHz
    (4.0, 0.0001071, 1.6009, 0.0002461, 1.2476),
    // ITU-R P.838-3, 6 GHz
    (6.0, 0.0007056, 1.5900, 0.0004878, 1.5728),
    // ITU-R P.838-3, 8 GHz
    (8.0, 0.004115, 1.3905, 0.003450, 1.3797),
    // ITU-R P.838-3, 10 GHz
    (10.0, 0.01217, 1.2571, 0.01129, 1.2156),
    // ITU-R P.838-3, 12 GHz
    (12.0, 0.02386, 1.1825, 0.02455, 1.1216),
    // ITU-R P.838-3, 15 GHz
    (15.0, 0.04481, 1.1233, 0.05008, 1.0440),
    // ITU-R P.838-3, 20 GHz
    (20.0, 0.09164, 1.0568, 0.09611, 0.9847),
    // ITU-R P.838-3, 25 GHz
    (25.0, 0.1571, 0.9991, 0.1533, 0.9491),
    // ITU-R P.838-3, 30 GHz
    (30.0, 0.2403, 0.9485, 0.2291, 0.9129),
    // ITU-R P.838-3, 35 GHz
    (35.0, 0.3374, 0.9047, 0.3224, 0.8761),
    // ITU-R P.838-3, 40 GHz
    (40.0, 0.4431, 0.8673, 0.4274, 0.8421),
];

/// P.618 horizontal reduction reference-length cap: rain rate is capped
/// at 100 mm/h in `L_0` per the recommendation.
const REDUCTION_RAIN_RATE_CAP_MM_H: f64 = 100.0;

/// Fail-soft output guard: rain-model outputs are always finite and at
/// least 0.0 (never NaN). Overflow saturates at `f64::MAX`; NaN or
/// negative garbage from degenerate trigonometry clamps to 0.0.
/// Positive finite values pass through bit-identically.
fn sanitize_non_negative(value: f64) -> f64 {
    if value.is_nan() {
        0.0
    } else if value == f64::INFINITY {
        f64::MAX
    } else {
        // Also maps NEG_INFINITY and finite negatives to exactly 0.0.
        value.max(0.0)
    }
}

/// Interpolated `(k_h, alpha_h, k_v, alpha_v)` at `f_ghz` in `[1, 40]`.
///
/// At a table spot frequency the stored row is returned bit-exactly
/// (no interpolation arithmetic). Strictly between spots the P.838
/// interpolation prescription is used: `log10(k)` linear in `log10(f)`
/// and `alpha` linear in `log10(f)`.
fn interpolate_coefficients(f_ghz: f64) -> (f64, f64, f64, f64) {
    // Bit-exact at every knot (and thus at the clamped edges).
    for &(f_knot, k_h, alpha_h, k_v, alpha_v) in &RAIN_COEFFICIENT_TABLE {
        if f_ghz == f_knot {
            return (k_h, alpha_h, k_v, alpha_v);
        }
    }
    // Strictly inside (1, 40) and off every knot: locate the upper
    // neighbor (always found because f_ghz < 40; the `.max(1)` is a
    // never-panic defensive floor for the index arithmetic).
    let mut hi_index = RAIN_COEFFICIENT_TABLE.len() - 1;
    for (index, row) in RAIN_COEFFICIENT_TABLE.iter().enumerate() {
        if f_ghz < row.0 {
            hi_index = index;
            break;
        }
    }
    let hi_index = hi_index.max(1);
    let lo = RAIN_COEFFICIENT_TABLE[hi_index - 1];
    let hi = RAIN_COEFFICIENT_TABLE[hi_index];
    let log_f_lo = lo.0.log10();
    let log_f_hi = hi.0.log10();
    let t = (f_ghz.log10() - log_f_lo) / (log_f_hi - log_f_lo);
    // P.838: log10(k) linear in log10(f).
    let lerp_log_k =
        |k_lo: f64, k_hi: f64| 10.0_f64.powf(k_lo.log10() + t * (k_hi.log10() - k_lo.log10()));
    // P.838: alpha linear in log10(f).
    let lerp_alpha = |alpha_lo: f64, alpha_hi: f64| alpha_lo + t * (alpha_hi - alpha_lo);
    (
        lerp_log_k(lo.1, hi.1),
        lerp_alpha(lo.2, hi.2),
        lerp_log_k(lo.3, hi.3),
        lerp_alpha(lo.4, hi.4),
    )
}

/// Power-law rain coefficients `(k, alpha)` at carrier `frequency_hz`
/// (Hz) for the given polarization.
///
/// The frequency is clamped flat into the documented P.838-3 validity
/// window `[1, 40]` GHz; a NaN frequency clamps to the lower edge
/// (fail-soft). Polarization mapping: `Horizontal` gives
/// `(k_h, alpha_h)`, `Vertical` gives `(k_v, alpha_v)`, and `Circular`
/// gives the P.838 combination at tilt angle 45 degrees with the
/// elevation term dropped (documented v1 simplification; exact for
/// circular polarization), applied AFTER interpolating the
/// linear-polarization coefficients at `f`.
fn rain_coefficients(frequency_hz: f64, polarization: RainPolarization) -> (f64, f64) {
    // UNITS NOTE: the single named Hz-to-GHz conversion of this module.
    // Division by the exactly representable 1.0e9 (rather than
    // multiplication by the inexact 1.0e-9) so that spot frequencies
    // such as 15 GHz and 30 GHz map bit-exactly onto their table knots.
    let f_ghz = frequency_hz / 1.0e9;
    let f_ghz = if f_ghz.is_nan() {
        RAIN_FREQUENCY_VALIDITY_MIN_GHZ
    } else {
        f_ghz.clamp(
            RAIN_FREQUENCY_VALIDITY_MIN_GHZ,
            RAIN_FREQUENCY_VALIDITY_MAX_GHZ,
        )
    };
    let (k_h, alpha_h, k_v, alpha_v) = interpolate_coefficients(f_ghz);
    match polarization {
        RainPolarization::Horizontal => (k_h, alpha_h),
        RainPolarization::Vertical => (k_v, alpha_v),
        RainPolarization::Circular => {
            // ITU-R P.838-3 combination at tilt tau = 45 degrees with
            // the elevation term dropped (exact for circular
            // polarization): k = (k_h + k_v) / 2,
            // alpha = (k_h alpha_h + k_v alpha_v) / (k_h + k_v).
            let k = (k_h + k_v) / 2.0;
            let alpha = (k_h * alpha_h + k_v * alpha_v) / (k_h + k_v);
            (k, alpha)
        }
    }
}

/// Rain specific attenuation, dB/km: `gamma_R = k * R^alpha` (ITU-R
/// P.838-3 power law) at rain rate `rain_rate_mm_h` (mm/h).
///
/// Fail-soft: returns exactly 0.0 when `frequency_hz` or
/// `rain_rate_mm_h` is non-finite or not strictly positive (zero rain
/// means zero rain loss); output is always finite and at least 0.0.
fn rain_specific_attenuation_db_km(
    frequency_hz: f64,
    rain_rate_mm_h: f64,
    polarization: RainPolarization,
) -> f64 {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
        return 0.0;
    }
    if !rain_rate_mm_h.is_finite() || rain_rate_mm_h <= 0.0 {
        return 0.0;
    }
    let (k, alpha) = rain_coefficients(frequency_hz, polarization);
    sanitize_non_negative(k * rain_rate_mm_h.powf(alpha))
}

/// Scale factor mapping the reference-exceedance (0.01 percent of an
/// average year) attenuation to `rain_exceedance_percent` percent.
///
/// Legacy ITU-R P.618 closed form (Ippolito; CCIR Rep. 564):
/// `scale = 0.12 * p^-(0.546 + 0.043 log10 p)`, STATED by the source
/// recommendations for `p` in `[0.001, 1.0]` percent only. The config
/// window (`RfPropagationConfig::validate` enforces `[0.001, 5.0]`)
/// deliberately extends past that: for `p` in `(1.0, 5.0]` the closed
/// form is a documented EXTRAPOLATION beyond the sources' stated
/// validity (still smooth and strictly decreasing; `scale(5.0)` is
/// about 0.047). `p` is clamped defensively flat into `[0.001, 5.0]`;
/// a NaN input clamps to the lower edge (fail-soft). Note `scale(0.01)`
/// is about 0.998 - close to, but not exactly, 1.
fn rain_exceedance_scale(rain_exceedance_percent: f64) -> f64 {
    let p = rain_exceedance_percent.clamp(0.001, 5.0);
    let p = if p.is_nan() { 0.001 } else { p };
    0.12 * p.powf(-(0.546 + 0.043 * p.log10()))
}

/// Effective rain path length, km: `L_s * r`, the slant path through a
/// rain layer of height `rain_height_km` (km, the layer height ABOVE
/// the station, so no station altitude enters the model) at
/// station-local elevation `elevation_rad` (rad), times the P.618
/// horizontal path-reduction factor. Retained for private kernel tests.
///
/// Geometry (legacy ITU-R P.618 closed form), with
/// `el_eff = max(elevation_rad, ELEVATION_VALIDITY_FLOOR_RAD)` (the
/// same documented 5 degree validity floor and flat clamp as the
/// gaseous module - keeps the access switching function `g` continuous
/// for Brent refinement):
/// `L_s = h_R / sin(el_eff)` (slant path, km),
/// `L_G = h_R / tan(el_eff)` (horizontal projection, km),
/// `L_0 = 35 * exp(-0.015 * min(R, 100))` (km, P.618 horizontal
/// reduction reference length; rain rate capped at 100 mm/h per the
/// recommendation), `r = 1 / (1 + L_G / L_0)`. Retained privately for
/// analytic-kernel tests and composition.
///
/// Fail-soft: returns exactly 0.0 when `elevation_rad` is non-finite
/// or `rain_height_km` is non-finite or not strictly positive; output
/// is always finite and at least 0.0.
fn rain_effective_path_km(elevation_rad: f64, rain_height_km: f64, rain_rate_mm_h: f64) -> f64 {
    if !elevation_rad.is_finite() {
        return 0.0;
    }
    if !rain_height_km.is_finite() || rain_height_km <= 0.0 {
        return 0.0;
    }
    let el_eff = elevation_rad.max(ELEVATION_VALIDITY_FLOOR_RAD);
    let slant_path_km = rain_height_km / el_eff.sin();
    let horizontal_projection_km = rain_height_km / el_eff.tan();
    // `f64::min` also discards a NaN rain rate (returns the cap):
    // fail-soft, no NaN can reach the exponential.
    let reference_length_km =
        35.0 * (-0.015 * rain_rate_mm_h.min(REDUCTION_RAIN_RATE_CAP_MM_H)).exp();
    let reduction_factor = 1.0 / (1.0 + horizontal_projection_km / reference_length_km);
    sanitize_non_negative(slant_path_km * reduction_factor)
}

/// Total slant-path rain attenuation, dB (classic analytic ITU-R P.618
/// rain model, legacy closed form; see Rec. P.618 and Ippolito):
/// `A = gamma_R * L_s * r * scale(p)`.
///
/// Fail-soft: returns exactly 0.0 when `frequency_hz`,
/// `rain_rate_mm_h`, or `rain_height_km` is non-finite or not strictly
/// positive (zero rain means zero rain loss), or when `elevation_rad`
/// or `rain_exceedance_percent` is non-finite; output is always finite
/// and at least 0.0, never NaN.
pub(super) fn rain_slant_attenuation_db(
    frequency_hz: f64,
    elevation_rad: f64,
    rain_rate_mm_h: f64,
    rain_height_km: f64,
    rain_exceedance_percent: f64,
    polarization: RainPolarization,
) -> f64 {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
        return 0.0;
    }
    if !rain_rate_mm_h.is_finite() || rain_rate_mm_h <= 0.0 {
        return 0.0;
    }
    if !rain_height_km.is_finite() || rain_height_km <= 0.0 {
        return 0.0;
    }
    if !elevation_rad.is_finite() {
        return 0.0;
    }
    if !rain_exceedance_percent.is_finite() {
        return 0.0;
    }
    let gamma_db_km = rain_specific_attenuation_db_km(frequency_hz, rain_rate_mm_h, polarization);
    let path_km = rain_effective_path_km(elevation_rad, rain_height_km, rain_rate_mm_h);
    let scale = rain_exceedance_scale(rain_exceedance_percent);
    sanitize_non_negative(gamma_db_km * path_km * scale)
}

#[cfg(test)]
mod tests {
    use super::*;

    const LINEAR_POLARIZATIONS: [RainPolarization; 2] =
        [RainPolarization::Horizontal, RainPolarization::Vertical];

    const ALL_POLARIZATIONS: [RainPolarization; 3] = [
        RainPolarization::Horizontal,
        RainPolarization::Vertical,
        RainPolarization::Circular,
    ];

    /// GHz-to-Hz for test inputs (exact for the values used here).
    fn ghz(f_ghz: f64) -> f64 {
        f_ghz * 1.0e9
    }

    fn assert_rel(actual: f64, expected: f64, rel_tol: f64, what: &str) {
        let rel = (actual - expected).abs() / expected.abs();
        assert!(
            rel <= rel_tol,
            "{what}: actual {actual}, expected {expected}, rel err {rel}"
        );
    }

    /// At every one of the 13 spot frequencies, `rain_coefficients`
    /// returns the stored `(k, alpha)` pair bit-exactly for Horizontal
    /// and Vertical: no interpolation arithmetic at knots.
    #[test]
    fn table_knots_bit_exact() {
        for &(f_ghz, k_h, alpha_h, k_v, alpha_v) in &RAIN_COEFFICIENT_TABLE {
            let (k, alpha) = rain_coefficients(ghz(f_ghz), RainPolarization::Horizontal);
            assert_eq!(k.to_bits(), k_h.to_bits(), "k_h at {f_ghz} GHz");
            assert_eq!(alpha.to_bits(), alpha_h.to_bits(), "alpha_h at {f_ghz} GHz");
            let (k, alpha) = rain_coefficients(ghz(f_ghz), RainPolarization::Vertical);
            assert_eq!(k.to_bits(), k_v.to_bits(), "k_v at {f_ghz} GHz");
            assert_eq!(alpha.to_bits(), alpha_v.to_bits(), "alpha_v at {f_ghz} GHz");
        }
    }

    /// MILESTONE KEY TEST: `rain_specific_attenuation_db_km` equals the
    /// raw in-test recompute `k * R^alpha` (with `k`, `alpha` from
    /// `rain_coefficients`) within 1e-12 relative, over the spot
    /// frequencies plus interpolated points, four rain rates, and both
    /// linear polarizations.
    #[test]
    fn k_r_alpha_closed_form() {
        let mut frequencies_ghz: Vec<f64> =
            RAIN_COEFFICIENT_TABLE.iter().map(|row| row.0).collect();
        frequencies_ghz.extend_from_slice(&[5.0, 9.0, 11.0, 13.5, 18.0, 27.0]);
        let rain_rates_mm_h: [f64; 4] = [1.0, 12.5, 42.0, 100.0];
        for &f_ghz in &frequencies_ghz {
            for &rate in &rain_rates_mm_h {
                for &pol in &LINEAR_POLARIZATIONS {
                    let (k, alpha) = rain_coefficients(ghz(f_ghz), pol);
                    let expected = k * rate.powf(alpha);
                    let actual = rain_specific_attenuation_db_km(ghz(f_ghz), rate, pol);
                    assert_rel(
                        actual,
                        expected,
                        1e-12,
                        &format!("gamma_R at {f_ghz} GHz, R {rate} mm/h, {pol:?}"),
                    );
                }
            }
        }
    }

    /// Classic textbook worked value (Ippolito; ITU-R P.618 examples):
    /// specific attenuation at 12 GHz, horizontal polarization,
    /// R = 42 mm/h is about 2 dB/km; the bracket [1.9, 2.1] dB/km
    /// enforces the documented 0.1 dB class agreement (the C3 plan
    /// oracle), so a wrong P.838-3 table row fails here.
    #[test]
    fn published_anchor_12ghz() {
        let gamma = rain_specific_attenuation_db_km(ghz(12.0), 42.0, RainPolarization::Horizontal);
        assert!(
            (1.9..=2.1).contains(&gamma),
            "12 GHz / 42 mm/h anchor: {gamma} dB/km outside [1.9, 2.1]"
        );
    }

    /// MILESTONE KEY TEST — specific attenuation equals INDEPENDENTLY
    /// pinned reference values (1e-12 relative). The literals were
    /// produced by an out-of-crate recompute (Python/IEEE-754 double) of
    /// `k * R^alpha` from the published ITU-R P.838-3 spot-frequency
    /// coefficients — fixed decimal constants, NOT derived by calling
    /// the implementation — so any mistyped table row or a broken
    /// circular-combination formula fails this test even when the shift
    /// stays inside the published-anchor brackets.
    #[test]
    fn specific_attenuation_pinned_independent_values() {
        // (f GHz, R mm/h, polarization, gamma_R dB/km pinned from the
        // independent recompute)
        let pins = [
            (12.0, 42.0, RainPolarization::Horizontal, 1.9822696206798565),
            (20.0, 25.0, RainPolarization::Vertical, 2.2872840620338404),
            (
                30.0,
                100.0,
                RainPolarization::Horizontal,
                18.956308626373865,
            ),
            (8.0, 12.5, RainPolarization::Vertical, 0.11251899384770062),
            (25.0, 42.0, RainPolarization::Circular, 5.923735477767348),
        ];
        for (f_ghz, rate, pol, expected_db_km) in pins {
            let actual = rain_specific_attenuation_db_km(ghz(f_ghz), rate, pol);
            assert_rel(
                actual,
                expected_db_km,
                1e-12,
                &format!("pinned gamma_R at {f_ghz} GHz, R {rate} mm/h, {pol:?}"),
            );
        }
    }

    /// Interpolated k lies strictly between the neighboring spot k
    /// values (and alpha between the neighboring alphas); k is strictly
    /// increasing in f over a grid spanning [4, 40] GHz; below 1 GHz
    /// and above 40 GHz values bit-equal the edge rows (flat clamp).
    #[test]
    fn interpolation_between_neighbors() {
        let mid_cases = [
            (5.0, 4.0, 6.0),
            (9.0, 8.0, 10.0),
            (13.5, 12.0, 15.0),
            (18.0, 15.0, 20.0),
            (27.0, 25.0, 30.0),
            (33.0, 30.0, 35.0),
        ];
        for &(f_mid, f_lo, f_hi) in &mid_cases {
            for &pol in &LINEAR_POLARIZATIONS {
                let (k_lo, alpha_lo) = rain_coefficients(ghz(f_lo), pol);
                let (k_hi, alpha_hi) = rain_coefficients(ghz(f_hi), pol);
                let (k, alpha) = rain_coefficients(ghz(f_mid), pol);
                assert!(
                    k > k_lo.min(k_hi) && k < k_lo.max(k_hi),
                    "k at {f_mid} GHz ({pol:?}): {k} not strictly between {k_lo} and {k_hi}"
                );
                assert!(
                    alpha > alpha_lo.min(alpha_hi) && alpha < alpha_lo.max(alpha_hi),
                    "alpha at {f_mid} GHz ({pol:?}): {alpha} not strictly between \
                     {alpha_lo} and {alpha_hi}"
                );
            }
        }

        // k strictly increasing over [4, 40] GHz (0.5 GHz grid).
        for &pol in &LINEAR_POLARIZATIONS {
            let mut previous_k = 0.0_f64;
            for step in 0_u32..=72 {
                let f_ghz = 4.0 + 0.5 * f64::from(step);
                let (k, _alpha) = rain_coefficients(ghz(f_ghz), pol);
                assert!(
                    k > previous_k,
                    "k not strictly increasing at {f_ghz} GHz ({pol:?}): {k} vs {previous_k}"
                );
                previous_k = k;
            }
        }

        // Flat clamp at the edges: bit-equal the edge-row values.
        let (_, low_k_h, low_alpha_h, low_k_v, low_alpha_v) = RAIN_COEFFICIENT_TABLE[0];
        let (_, high_k_h, high_alpha_h, high_k_v, high_alpha_v) = RAIN_COEFFICIENT_TABLE[12];
        for &(f_out_ghz, k_edge, alpha_edge, pol) in &[
            (0.5, low_k_h, low_alpha_h, RainPolarization::Horizontal),
            (0.5, low_k_v, low_alpha_v, RainPolarization::Vertical),
            (75.0, high_k_h, high_alpha_h, RainPolarization::Horizontal),
            (75.0, high_k_v, high_alpha_v, RainPolarization::Vertical),
        ] {
            let (k, alpha) = rain_coefficients(ghz(f_out_ghz), pol);
            assert_eq!(
                k.to_bits(),
                k_edge.to_bits(),
                "edge k at {f_out_ghz} GHz ({pol:?})"
            );
            assert_eq!(
                alpha.to_bits(),
                alpha_edge.to_bits(),
                "edge alpha at {f_out_ghz} GHz ({pol:?})"
            );
        }
    }

    /// Circular `(k, alpha)` equals the raw recompute of the tau-45
    /// combination from the interpolated H/V values within 1e-12
    /// relative.
    #[test]
    fn circular_combination_closed_form() {
        for &f_ghz in &[8.425, 12.0, 20.0, 32.0] {
            let (k_h, alpha_h) = rain_coefficients(ghz(f_ghz), RainPolarization::Horizontal);
            let (k_v, alpha_v) = rain_coefficients(ghz(f_ghz), RainPolarization::Vertical);
            let k_expected = (k_h + k_v) / 2.0;
            let alpha_expected = (k_h * alpha_h + k_v * alpha_v) / (k_h + k_v);
            let (k_c, alpha_c) = rain_coefficients(ghz(f_ghz), RainPolarization::Circular);
            assert_rel(
                k_c,
                k_expected,
                1e-12,
                &format!("circular k at {f_ghz} GHz"),
            );
            assert_rel(
                alpha_c,
                alpha_expected,
                1e-12,
                &format!("circular alpha at {f_ghz} GHz"),
            );
        }
    }

    /// Exceedance scaling: about 1 at the 0.01 percent reference,
    /// strictly decreasing in p, equal to the raw closed-form recompute
    /// within 1e-12 relative, and flat-clamped outside the validity
    /// window.
    #[test]
    fn exceedance_scaling() {
        let reference = rain_exceedance_scale(0.01);
        assert!(
            (reference - 1.0).abs() <= 3e-3,
            "scale(0.01) = {reference} not within 3e-3 of 1"
        );

        let mut previous = f64::INFINITY;
        for &p in &[0.001, 0.01, 0.1, 1.0, 5.0] {
            let scale = rain_exceedance_scale(p);
            assert!(
                scale < previous,
                "scale not strictly decreasing at p = {p}: {scale} vs {previous}"
            );
            let expected = 0.12 * p.powf(-(0.546 + 0.043 * p.log10()));
            assert_rel(scale, expected, 1e-12, &format!("scale at p = {p}"));
            previous = scale;
        }

        // Out-of-window p clamps flat (bit-equal the edge).
        assert_eq!(
            rain_exceedance_scale(1e-5).to_bits(),
            rain_exceedance_scale(0.001).to_bits(),
            "low-side exceedance clamp"
        );
        assert_eq!(
            rain_exceedance_scale(50.0).to_bits(),
            rain_exceedance_scale(5.0).to_bits(),
            "high-side exceedance clamp"
        );
    }

    /// Slant-path geometry: zenith closed form within 1e-9 relative,
    /// flat clamp below the elevation validity floor (bit-equal), and
    /// attenuation strictly decreasing in elevation.
    #[test]
    fn path_geometry() {
        let frequency_hz = ghz(12.0);
        let rain_rate_mm_h = 25.0_f64;
        let rain_height_km = 4.0_f64;
        let exceedance_percent = 0.1_f64;
        let pol = RainPolarization::Horizontal;

        // Zenith: sin(pi/2) = 1 exactly, so L_s = h_R; r_zenith from
        // the raw reduction-factor formula.
        let zenith = std::f64::consts::FRAC_PI_2;
        let reference_length_km = 35.0 * (-0.015 * rain_rate_mm_h.min(100.0)).exp();
        let r_zenith = 1.0 / (1.0 + (rain_height_km / zenith.tan()) / reference_length_km);
        let path_km = rain_effective_path_km(zenith, rain_height_km, rain_rate_mm_h);
        assert_rel(
            path_km,
            rain_height_km * r_zenith,
            1e-12,
            "zenith effective path",
        );

        let gamma = rain_specific_attenuation_db_km(frequency_hz, rain_rate_mm_h, pol);
        let scale = rain_exceedance_scale(exceedance_percent);
        let expected = gamma * rain_height_km * r_zenith * scale;
        let actual = rain_slant_attenuation_db(
            frequency_hz,
            zenith,
            rain_rate_mm_h,
            rain_height_km,
            exceedance_percent,
            pol,
        );
        assert_rel(actual, expected, 1e-9, "zenith slant attenuation");

        // Below the 5 degree validity floor: flat clamp, bit-equal the
        // value at exactly the floor.
        let at_floor = rain_slant_attenuation_db(
            frequency_hz,
            ELEVATION_VALIDITY_FLOOR_RAD,
            rain_rate_mm_h,
            rain_height_km,
            exceedance_percent,
            pol,
        );
        for &elevation_rad in &[0.0, -0.3, ELEVATION_VALIDITY_FLOOR_RAD - 1e-12] {
            let below = rain_slant_attenuation_db(
                frequency_hz,
                elevation_rad,
                rain_rate_mm_h,
                rain_height_km,
                exceedance_percent,
                pol,
            );
            assert_eq!(
                below.to_bits(),
                at_floor.to_bits(),
                "flat elevation clamp at {elevation_rad} rad"
            );
        }

        // Strictly decreasing in elevation.
        let mut previous = f64::INFINITY;
        for &elevation_deg in &[5.0_f64, 10.0, 20.0, 45.0, 90.0] {
            let attenuation = rain_slant_attenuation_db(
                frequency_hz,
                elevation_deg.to_radians(),
                rain_rate_mm_h,
                rain_height_km,
                exceedance_percent,
                pol,
            );
            assert!(
                attenuation > 0.0 && attenuation < previous,
                "attenuation not strictly decreasing at {elevation_deg} deg: \
                 {attenuation} vs {previous}"
            );
            previous = attenuation;
        }
    }

    /// R = 0 returns exactly 0.0 (bit-exact) through both the specific
    /// and slant functions: zero rain means zero rain loss.
    #[test]
    fn zero_rain_exact_zero() {
        let specific =
            rain_specific_attenuation_db_km(ghz(12.0), 0.0, RainPolarization::Horizontal);
        assert_eq!(specific.to_bits(), 0.0_f64.to_bits(), "specific at R = 0");
        let slant =
            rain_slant_attenuation_db(ghz(12.0), 0.5, 0.0, 4.0, 0.01, RainPolarization::Circular);
        assert_eq!(slant.to_bits(), 0.0_f64.to_bits(), "slant at R = 0");
    }

    /// Adversarial grid over the slant-function arguments: output is
    /// always finite, at least 0.0, never NaN; every degenerate case in
    /// the fail-soft contract returns exactly 0.0.
    #[test]
    fn fail_soft_never_nan() {
        let adversarial = [0.0, -1.0, 1e300, f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
        // Per-argument valid baseline values (frequency, elevation,
        // rain rate, rain height, exceedance percent).
        let valid = [ghz(12.0), 0.5, 25.0, 4.0, 0.01];

        let per_argument: Vec<Vec<f64>> = valid
            .iter()
            .map(|&valid_value| {
                let mut values = adversarial.to_vec();
                values.push(valid_value);
                values
            })
            .collect();
        for &frequency_hz in &per_argument[0] {
            for &elevation_rad in &per_argument[1] {
                for &rain_rate_mm_h in &per_argument[2] {
                    for &rain_height_km in &per_argument[3] {
                        for &exceedance_percent in &per_argument[4] {
                            for &pol in &ALL_POLARIZATIONS {
                                let attenuation = rain_slant_attenuation_db(
                                    frequency_hz,
                                    elevation_rad,
                                    rain_rate_mm_h,
                                    rain_height_km,
                                    exceedance_percent,
                                    pol,
                                );
                                assert!(
                                    attenuation.is_finite() && attenuation >= 0.0,
                                    "slant({frequency_hz}, {elevation_rad}, \
                                     {rain_rate_mm_h}, {rain_height_km}, \
                                     {exceedance_percent}, {pol:?}) = {attenuation}"
                                );
                            }
                        }
                    }
                }
            }
        }

        // Each degenerate case in the fail-soft contract returns
        // exactly 0.0 (bit-exact).
        let zero_bits = 0.0_f64.to_bits();
        let pol = RainPolarization::Horizontal;
        for &bad in &[0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                rain_slant_attenuation_db(bad, valid[1], valid[2], valid[3], valid[4], pol)
                    .to_bits(),
                zero_bits,
                "degenerate frequency {bad}"
            );
            assert_eq!(
                rain_slant_attenuation_db(valid[0], valid[1], bad, valid[3], valid[4], pol)
                    .to_bits(),
                zero_bits,
                "degenerate rain rate {bad}"
            );
            assert_eq!(
                rain_slant_attenuation_db(valid[0], valid[1], valid[2], bad, valid[4], pol)
                    .to_bits(),
                zero_bits,
                "degenerate rain height {bad}"
            );
        }
        for &bad in &[f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                rain_slant_attenuation_db(valid[0], bad, valid[2], valid[3], valid[4], pol)
                    .to_bits(),
                zero_bits,
                "non-finite elevation {bad}"
            );
            assert_eq!(
                rain_slant_attenuation_db(valid[0], valid[1], valid[2], valid[3], bad, pol)
                    .to_bits(),
                zero_bits,
                "non-finite exceedance percent {bad}"
            );
        }

        // The coefficient lookup itself is also fail-soft: finite
        // outputs for every adversarial frequency and polarization.
        for &frequency_hz in &adversarial {
            for &pol in &ALL_POLARIZATIONS {
                let (k, alpha) = rain_coefficients(frequency_hz, pol);
                assert!(
                    k.is_finite() && alpha.is_finite(),
                    "rain_coefficients({frequency_hz}, {pol:?}) = ({k}, {alpha})"
                );
            }
        }
    }
}
