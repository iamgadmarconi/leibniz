use std::f64::consts::PI;

use super::secular;
use crate::{
    math::numerics::rootfinding::{brent, expand_bracket},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const MAX_RGT_REVOLUTIONS: u32 = 10_000_000;
const MAX_SUBCYCLE_ROWS: usize = 100_000;
const MAX_CGT_SCALING_SATELLITES: u32 = 500;
const MAX_CGT_SUBCYCLE_WORK: usize = 1_000_000;

// ── Data structures ──────────────────────────────────────────────────

#[derive(Debug, Clone)]
pub struct SubcycleEntry {
    pub k: u32,
    pub days: u32,
    pub spacing_deg: f64,
}

#[derive(Debug, Clone)]
pub struct RgtParams {
    pub r: u32,
    pub d: u32,
    pub q: f64,
    pub k: u32,
    pub k_prime: u32,
}

#[derive(Debug, Clone)]
pub struct RgtSmaResult {
    pub sma_km: f64,
    pub altitude_km: f64,
    pub nodal_period_s: f64,
    pub nodal_day_s: f64,
    pub converged: bool,
    pub keplerian_sma_km: f64,
    pub j2_correction_km: f64,
}

#[derive(Debug, Clone)]
pub struct ConstellationScaling {
    pub n_sat: u32,
    pub effective_spacing_deg: f64,
    pub achieved_revisit_days: f64,
}

#[derive(Debug, Clone)]
pub struct CgtSizingResult {
    pub rgt: RgtParams,
    pub sma: RgtSmaResult,
    pub ground_track_spacing_deg: f64,
    pub subcycle_table: Vec<SubcycleEntry>,
    pub n_tracks_covered: u32,
    pub single_sat_revisit_days: Option<f64>,
    pub constellation_scaling: Option<ConstellationScaling>,
}

// ── Number theory ────────────────────────────────────────────────────

/// Extended Euclidean algorithm (iterative): returns `(gcd, x, y)` where `a*x + b*y = gcd`.
fn extended_gcd(a: i64, b: i64) -> (i64, i64, i64) {
    let (mut old_r, mut r) = (a, b);
    let (mut old_s, mut s) = (1i64, 0i64);
    let (mut old_t, mut t) = (0i64, 1i64);

    while r != 0 {
        let q = old_r / r;
        (old_r, r) = (r, old_r - q * r);
        (old_s, s) = (s, old_s - q * s);
        (old_t, t) = (t, old_t - q * t);
    }

    (old_r, old_s, old_t)
}

/// Modular inverse of `a mod m`. Returns `None` if `gcd(a, m) != 1`.
fn mod_inverse(a: i64, m: i64) -> Option<i64> {
    let (g, x, _) = extended_gcd(a % m, m);
    if g != 1 {
        return None;
    }
    Some(((x % m) + m) % m)
}

/// GCD for unsigned integers.
fn gcd(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        let t = b;
        b = a % b;
        a = t;
    }
    a
}

// ── Subcycles ────────────────────────────────────────────────────────

/// Compute the Bezout subcycle table for a repeat ground track orbit.
///
/// Given `R` revolutions in `D` nodal days, the ground track spacing is
/// `S_D = 360 / R` degrees. The subcycle `d_k` is the number of days after
/// which the ground track passes `k * S_D` away from an earlier track.
///
/// Decomposition: `R = K * D + K'` where `K = R / D` (integer revs per day)
/// and `K' = R % D`. Requires `gcd(K', D) == 1` (coprime).
///
/// For each offset `k` in `1..D`, solve `d * K' ≡ k (mod D)`.
///
pub fn bezout_subcycles(revolutions: u32, days: u32) -> LeibnizResult<Vec<SubcycleEntry>> {
    validate_repeat_counts(revolutions, days)?;

    let k_prime = revolutions % days;
    let s_d = 360.0 / revolutions as f64;

    if k_prime == 0 || gcd(k_prime, days) != 1 {
        // K' and D not coprime — no valid subcycle decomposition
        return Ok(Vec::new());
    }

    let Some(inv) = mod_inverse(k_prime as i64, days as i64) else {
        // Coprimality was checked above, but guard defensively rather than panic.
        return Ok(Vec::new());
    };

    let mut table = Vec::with_capacity(days as usize - 1);
    for k in 1..days {
        let d = ((k as i64 * inv) % days as i64) as u32;
        let d = if d == 0 { days } else { d };
        table.push(SubcycleEntry {
            k,
            days: d,
            spacing_deg: k as f64 * s_d,
        });
    }

    table.sort_by_key(|e| e.days);
    Ok(table)
}

// ── RGT SMA (J2-corrected) ──────────────────────────────────────────

/// Compute the J2-corrected semi-major axis for a repeat ground track orbit.
///
/// Solves `f(a) = R * T_nodal(a) - D * T_day_nodal(a) = 0` via bracketed root-finding.
pub fn rgt_sma_j2(
    revolutions: u32,
    days: u32,
    inclination_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64,
    ecc: f64,
) -> LeibnizResult<RgtSmaResult> {
    validate_rgt_inputs(
        revolutions,
        days,
        inclination_deg,
        mu,
        j2,
        r_eq,
        omega_body,
        ecc,
    )?;
    let i = inclination_deg.to_radians();
    let r = revolutions as f64;
    let d = days as f64;

    let t_sid = 2.0 * PI / omega_body;
    let t_target = d * t_sid / r;
    let a0 = (mu * (t_target / (2.0 * PI)).powi(2)).powf(1.0 / 3.0);
    if !a0.is_finite() || a0 <= r_eq {
        return Err(LeibnizError::validation(format!(
            "repeat-ground-track counts imply nonphysical semi-major axis {a0} km for body radius {r_eq} km"
        )));
    }

    let mut residual = |a_trial: f64| -> f64 {
        let t_n = secular::nodal_period(a_trial, ecc, i, mu, j2, r_eq);
        let t_d = secular::nodal_day(a_trial, ecc, i, mu, j2, r_eq, omega_body);
        r * t_n - d * t_d
    };

    let bracket = expand_bracket(
        &mut residual,
        a0,
        50.0,
        2.0,
        20,
        |fa, fb| fa * fb <= 0.0,
        true,
    );
    let root = bracket.and_then(|(lo, hi)| brent(&mut residual, lo, hi, 1e-10, 50));
    let (a, converged) = match root {
        Some(a) => (a, true),
        None => (a0, false),
    };

    let t_n = secular::nodal_period(a, ecc, i, mu, j2, r_eq);
    let t_d = secular::nodal_day(a, ecc, i, mu, j2, r_eq, omega_body);

    let result = RgtSmaResult {
        sma_km: a,
        altitude_km: a - r_eq,
        nodal_period_s: t_n,
        nodal_day_s: t_d,
        converged,
        keplerian_sma_km: a0,
        j2_correction_km: a - a0,
    };
    if [
        result.sma_km,
        result.altitude_km,
        result.nodal_period_s,
        result.nodal_day_s,
        result.keplerian_sma_km,
        result.j2_correction_km,
    ]
    .iter()
    .any(|value| !value.is_finite())
    {
        return Err(LeibnizError::runtime(
            "repeat-ground-track sizing produced non-finite orbital geometry",
        ));
    }
    Ok(result)
}

// ── CGT sizing ───────────────────────────────────────────────────────

/// Compute the revisit time for a single satellite given its swath width.
///
/// `n = floor(SW / S_D)`, then `RT = d_n` from the subcycle table.
fn single_sat_revisit(
    subcycles: &[SubcycleEntry],
    swath_width_deg: f64,
    s_d: f64,
) -> (u32, Option<f64>) {
    let n = (swath_width_deg / s_d).floor() as u32;
    if n == 0 {
        // Swath doesn't span even one ground track spacing
        // Revisit = full repeat cycle (worst case)
        return (0, None);
    }
    for entry in subcycles {
        if entry.k == n {
            return (n, Some(entry.days as f64));
        }
    }
    (n, None)
}

/// Full CGT constellation sizing.
///
/// Computes RGT parameters, subcycle table, single-satellite revisit time,
/// and optionally the number of satellites needed to achieve a target MRT.
pub fn size_cgt(
    revolutions: u32,
    days: u32,
    inclination_deg: f64,
    swath_width_deg: f64,
    target_mrt_days: Option<f64>,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64,
    ecc: f64,
) -> LeibnizResult<CgtSizingResult> {
    validate_rgt_inputs(
        revolutions,
        days,
        inclination_deg,
        mu,
        j2,
        r_eq,
        omega_body,
        ecc,
    )?;
    if !swath_width_deg.is_finite() || swath_width_deg <= 0.0 || swath_width_deg > 360.0 {
        return Err(LeibnizError::validation(format!(
            "CGT swath width must be finite and in (0, 360] degrees, got {swath_width_deg}"
        )));
    }
    if target_mrt_days.is_some_and(|target| !target.is_finite() || target <= 0.0) {
        return Err(LeibnizError::validation(
            "CGT target mean revisit time must be finite and positive",
        ));
    }
    let subcycle_rows = usize::try_from(days - 1)
        .map_err(|_| LeibnizError::validation("CGT subcycle row count does not fit usize"))?;
    let table_builds = if target_mrt_days.is_some() {
        usize::try_from(MAX_CGT_SCALING_SATELLITES)
            .map_err(|_| LeibnizError::validation("CGT satellite ceiling does not fit usize"))?
            .checked_add(1)
            .ok_or_else(|| LeibnizError::validation("CGT table-build count overflowed"))?
    } else {
        1
    };
    let aggregate_rows = subcycle_rows.checked_mul(table_builds).ok_or_else(|| {
        LeibnizError::validation("CGT aggregate subcycle work estimate overflowed")
    })?;
    if aggregate_rows > MAX_CGT_SUBCYCLE_WORK {
        return Err(LeibnizError::validation(format!(
            "CGT aggregate subcycle work {aggregate_rows} exceeds ceiling {MAX_CGT_SUBCYCLE_WORK}"
        )));
    }
    if target_mrt_days.is_some() {
        let max_effective_revolutions = revolutions
            .checked_mul(MAX_CGT_SCALING_SATELLITES)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "CGT effective revolution count overflows the supported integer range",
                )
            })?;
        if max_effective_revolutions > MAX_RGT_REVOLUTIONS {
            return Err(LeibnizError::validation(format!(
                "CGT effective revolution count {max_effective_revolutions} exceeds ceiling {MAX_RGT_REVOLUTIONS}"
            )));
        }
    }
    let k_int = revolutions / days;
    let k_prime = revolutions % days;
    let q = revolutions as f64 / days as f64;
    let s_d = 360.0 / revolutions as f64;

    let rgt = RgtParams {
        r: revolutions,
        d: days,
        q,
        k: k_int,
        k_prime,
    };

    let sma = rgt_sma_j2(
        revolutions,
        days,
        inclination_deg,
        mu,
        j2,
        r_eq,
        omega_body,
        ecc,
    )?;
    let subcycles = bezout_subcycles(revolutions, days)?;
    let (n_tracks, single_revisit) = single_sat_revisit(&subcycles, swath_width_deg, s_d);

    let mut scaling = None;
    if let Some(target) = target_mrt_days {
        for n_sat in 1..=MAX_CGT_SCALING_SATELLITES {
            let r_eff = revolutions
                .checked_mul(n_sat)
                .ok_or_else(|| LeibnizError::validation("CGT effective revolutions overflowed"))?;
            let s_d_eff = 360.0 / r_eff as f64;

            // Recompute subcycles for the effective (denser) ground track pattern
            // The effective orbit has R*N_sat ground tracks in D days
            // K' changes: K'_eff = (R * N_sat) % D
            let k_prime_eff = r_eff % days;
            if k_prime_eff == 0 || gcd(k_prime_eff, days) != 1 {
                continue;
            }

            let sub_eff = bezout_subcycles(r_eff, days)?;
            let (_, revisit) = single_sat_revisit(&sub_eff, swath_width_deg, s_d_eff);

            if let Some(revisit) = revisit.filter(|revisit| *revisit <= target) {
                scaling = Some(ConstellationScaling {
                    n_sat,
                    effective_spacing_deg: s_d_eff,
                    achieved_revisit_days: revisit,
                });
                break;
            }
        }
    }

    Ok(CgtSizingResult {
        rgt,
        sma,
        ground_track_spacing_deg: s_d,
        subcycle_table: subcycles,
        n_tracks_covered: n_tracks,
        single_sat_revisit_days: single_revisit,
        constellation_scaling: scaling,
    })
}

fn validate_repeat_counts(revolutions: u32, days: u32) -> LeibnizResult<()> {
    if revolutions == 0 || days == 0 {
        return Err(LeibnizError::validation(
            "repeat-ground-track revolutions and days must both be positive",
        ));
    }
    if revolutions > MAX_RGT_REVOLUTIONS {
        return Err(LeibnizError::validation(format!(
            "repeat-ground-track revolutions {revolutions} exceed ceiling {MAX_RGT_REVOLUTIONS}"
        )));
    }
    let rows = usize::try_from(days - 1).map_err(|_| {
        LeibnizError::validation("repeat-ground-track subcycle rows do not fit usize")
    })?;
    if rows > MAX_SUBCYCLE_ROWS {
        return Err(LeibnizError::validation(format!(
            "repeat-ground-track subcycle rows {rows} exceed ceiling {MAX_SUBCYCLE_ROWS}"
        )));
    }
    Ok(())
}

#[expect(
    clippy::too_many_arguments,
    reason = "The physical repeat-ground-track contract keeps validated quantities explicit."
)]
fn validate_rgt_inputs(
    revolutions: u32,
    days: u32,
    inclination_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64,
    ecc: f64,
) -> LeibnizResult<()> {
    validate_repeat_counts(revolutions, days)?;
    if !inclination_deg.is_finite() || !(0.0..=180.0).contains(&inclination_deg) {
        return Err(LeibnizError::validation(
            "RGT inclination must be finite and in [0, 180] degrees",
        ));
    }
    if !mu.is_finite() || mu <= 0.0 || !r_eq.is_finite() || r_eq <= 0.0 {
        return Err(LeibnizError::validation(
            "RGT gravitational parameter and body radius must be finite and positive",
        ));
    }
    if !j2.is_finite() || j2.abs() >= 1.0 {
        return Err(LeibnizError::validation(
            "RGT J2 must be finite with magnitude below one",
        ));
    }
    if !omega_body.is_finite() || omega_body <= 0.0 {
        return Err(LeibnizError::validation(
            "RGT body rotation rate must be finite and positive",
        ));
    }
    if !ecc.is_finite() || !(0.0..1.0).contains(&ecc) {
        return Err(LeibnizError::validation(
            "RGT eccentricity must be finite and in [0, 1)",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU_EARTH: f64 = 398_600.435_507;
    const J2_EARTH: f64 = 1.082_626_68e-3;
    const R_EARTH: f64 = 6378.137;
    const OMEGA_EARTH: f64 = 7.292_115_9e-5;

    #[test]
    fn extended_gcd_basic() {
        let (g, x, y) = extended_gcd(35, 15);
        assert_eq!(g, 5);
        assert_eq!(35 * x + 15 * y, 5);
    }

    #[test]
    fn mod_inverse_valid() {
        // 3^{-1} mod 7 = 5  (since 3*5 = 15 ≡ 1 mod 7)
        assert_eq!(mod_inverse(3, 7), Some(5));
    }

    #[test]
    fn mod_inverse_coprime_required() {
        assert_eq!(mod_inverse(6, 9), None); // gcd = 3
    }

    #[test]
    fn bezout_subcycles_landsat() {
        // Landsat-7: R=233, D=16
        let table = bezout_subcycles(233, 16).unwrap();
        assert_eq!(table.len(), 15); // D-1 entries
        // First subcycle (shortest) should be d_1
        let first = &table[0];
        assert!(first.days >= 1 && first.days <= 16);
    }

    #[test]
    fn bezout_subcycles_spacing() {
        // R=14, D=1 → S_D = 360/14 ≈ 25.7 deg, K'=0 → not valid
        let table = bezout_subcycles(14, 1).unwrap();
        assert!(table.is_empty()); // K' = 0, degenerate
    }

    #[test]
    fn rgt_sma_landsat7() {
        // Landsat-7: R=233, D=16, i=98.2, circular
        // Expected SMA ~7083 km (altitude ~705 km)
        let result =
            rgt_sma_j2(233, 16, 98.2, MU_EARTH, J2_EARTH, R_EARTH, OMEGA_EARTH, 0.0).unwrap();
        assert!(result.converged, "RGT SMA solver did not converge");
        assert!(
            (result.sma_km - 7083.0).abs() < 10.0,
            "SMA = {} km, expected ~7083 km",
            result.sma_km
        );
        assert!(
            (result.altitude_km - 705.0).abs() < 10.0,
            "Altitude = {} km, expected ~705 km",
            result.altitude_km
        );
    }

    #[test]
    fn rgt_sma_converges() {
        let result =
            rgt_sma_j2(233, 16, 98.2, MU_EARTH, J2_EARTH, R_EARTH, OMEGA_EARTH, 0.0).unwrap();
        assert!(result.converged);
        assert!(result.j2_correction_km.abs() < 50.0); // J2 correction should be modest
    }

    #[test]
    fn size_cgt_landsat() {
        let result = size_cgt(
            233,
            16,
            98.2,
            2.0, // 2 deg swath
            None,
            MU_EARTH,
            J2_EARTH,
            R_EARTH,
            OMEGA_EARTH,
            0.0,
        )
        .unwrap();
        assert_eq!(result.rgt.r, 233);
        assert_eq!(result.rgt.d, 16);
        assert_eq!(result.rgt.k, 14); // 233 / 16 = 14
        assert_eq!(result.rgt.k_prime, 9); // 233 % 16 = 9
        assert!(!result.subcycle_table.is_empty());
        assert!(result.sma.converged);
    }

    #[test]
    fn size_cgt_with_target_mrt() {
        let result = size_cgt(
            233,
            16,
            98.2,
            2.0,
            Some(2.0), // 2-day target MRT
            MU_EARTH,
            J2_EARTH,
            R_EARTH,
            OMEGA_EARTH,
            0.0,
        )
        .unwrap();
        if let Some(scaling) = &result.constellation_scaling {
            assert!(scaling.achieved_revisit_days <= 2.0);
            assert!(scaling.n_sat >= 1);
        }
    }

    #[test]
    fn size_cgt_represents_undefined_revisit_without_nonfinite_sentinel() {
        let result = size_cgt(
            233,
            16,
            98.2,
            0.1,
            None,
            MU_EARTH,
            J2_EARTH,
            R_EARTH,
            OMEGA_EARTH,
            0.0,
        )
        .expect("valid sizing request should complete");

        assert_eq!(result.n_tracks_covered, 0);
        assert_eq!(result.single_sat_revisit_days, None);
    }

    #[test]
    fn constellation_sizing_rejects_zero_unbounded_and_nonfinite_inputs_before_work() {
        assert!(bezout_subcycles(233, 0).is_err());
        assert!(bezout_subcycles(233, MAX_SUBCYCLE_ROWS as u32 + 2).is_err());
        assert!(
            size_cgt(
                233,
                16,
                f64::NAN,
                2.0,
                None,
                MU_EARTH,
                J2_EARTH,
                R_EARTH,
                OMEGA_EARTH,
                0.0,
            )
            .is_err()
        );
        assert!(
            size_cgt(
                MAX_RGT_REVOLUTIONS,
                16,
                98.2,
                2.0,
                Some(2.0),
                MU_EARTH,
                J2_EARTH,
                R_EARTH,
                OMEGA_EARTH,
                0.0,
            )
            .is_err()
        );
    }
}
