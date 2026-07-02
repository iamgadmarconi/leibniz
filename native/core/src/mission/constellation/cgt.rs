use std::f64::consts::PI;

use super::secular;
use crate::math::numerics::rootfinding::{brent, expand_bracket};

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
    pub single_sat_revisit_days: f64,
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
/// Degenerate inputs (`days == 0` or `revolutions == 0`) have no valid subcycle
/// decomposition and yield an empty table rather than panicking.
pub fn bezout_subcycles(revolutions: u32, days: u32) -> Vec<SubcycleEntry> {
    if days == 0 || revolutions == 0 {
        // No valid subcycle decomposition for degenerate inputs.
        return Vec::new();
    }

    let k_prime = revolutions % days;
    let s_d = 360.0 / revolutions as f64;

    if k_prime == 0 || gcd(k_prime, days) != 1 {
        // K' and D not coprime — no valid subcycle decomposition
        return Vec::new();
    }

    let Some(inv) = mod_inverse(k_prime as i64, days as i64) else {
        // Coprimality was checked above, but guard defensively rather than panic.
        return Vec::new();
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
    table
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
) -> RgtSmaResult {
    let i = inclination_deg.to_radians();
    let r = revolutions as f64;
    let d = days as f64;

    let t_sid = 2.0 * PI / omega_body;
    let t_target = d * t_sid / r;
    let a0 = (mu * (t_target / (2.0 * PI)).powi(2)).powf(1.0 / 3.0);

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

    RgtSmaResult {
        sma_km: a,
        altitude_km: a - r_eq,
        nodal_period_s: t_n,
        nodal_day_s: t_d,
        converged,
        keplerian_sma_km: a0,
        j2_correction_km: a - a0,
    }
}

// ── CGT sizing ───────────────────────────────────────────────────────

/// Compute the revisit time for a single satellite given its swath width.
///
/// `n = floor(SW / S_D)`, then `RT = d_n` from the subcycle table.
fn single_sat_revisit(subcycles: &[SubcycleEntry], swath_width_deg: f64, s_d: f64) -> (u32, f64) {
    let n = (swath_width_deg / s_d).floor() as u32;
    if n == 0 {
        // Swath doesn't span even one ground track spacing
        // Revisit = full repeat cycle (worst case)
        return (0, f64::INFINITY);
    }
    for entry in subcycles {
        if entry.k == n {
            return (n, entry.days as f64);
        }
    }
    (n, f64::INFINITY)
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
) -> CgtSizingResult {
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
    );
    let subcycles = bezout_subcycles(revolutions, days);
    let (n_tracks, single_revisit) = single_sat_revisit(&subcycles, swath_width_deg, s_d);

    let scaling = target_mrt_days.and_then(|target| {
        for n_sat in 1..=500u32 {
            let r_eff = revolutions * n_sat;
            let s_d_eff = 360.0 / r_eff as f64;

            // Recompute subcycles for the effective (denser) ground track pattern
            // The effective orbit has R*N_sat ground tracks in D days
            // K' changes: K'_eff = (R * N_sat) % D
            let k_prime_eff = r_eff % days;
            if k_prime_eff == 0 || gcd(k_prime_eff, days) != 1 {
                continue;
            }

            let sub_eff = bezout_subcycles(r_eff, days);
            let (_, revisit) = single_sat_revisit(&sub_eff, swath_width_deg, s_d_eff);

            if revisit <= target {
                return Some(ConstellationScaling {
                    n_sat,
                    effective_spacing_deg: s_d_eff,
                    achieved_revisit_days: revisit,
                });
            }
        }
        None
    });

    CgtSizingResult {
        rgt,
        sma,
        ground_track_spacing_deg: s_d,
        subcycle_table: subcycles,
        n_tracks_covered: n_tracks,
        single_sat_revisit_days: single_revisit,
        constellation_scaling: scaling,
    }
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
        let table = bezout_subcycles(233, 16);
        assert_eq!(table.len(), 15); // D-1 entries
        // First subcycle (shortest) should be d_1
        let first = &table[0];
        assert!(first.days >= 1 && first.days <= 16);
    }

    #[test]
    fn bezout_subcycles_spacing() {
        // R=14, D=1 → S_D = 360/14 ≈ 25.7 deg, K'=0 → not valid
        let table = bezout_subcycles(14, 1);
        assert!(table.is_empty()); // K' = 0, degenerate
    }

    #[test]
    fn rgt_sma_landsat7() {
        // Landsat-7: R=233, D=16, i=98.2, circular
        // Expected SMA ~7083 km (altitude ~705 km)
        let result = rgt_sma_j2(233, 16, 98.2, MU_EARTH, J2_EARTH, R_EARTH, OMEGA_EARTH, 0.0);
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
        let result = rgt_sma_j2(233, 16, 98.2, MU_EARTH, J2_EARTH, R_EARTH, OMEGA_EARTH, 0.0);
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
        );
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
        );
        if let Some(scaling) = &result.constellation_scaling {
            assert!(scaling.achieved_revisit_days <= 2.0);
            assert!(scaling.n_sat >= 1);
        }
    }
}
