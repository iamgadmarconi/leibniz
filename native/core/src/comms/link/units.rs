//! Single home for dB math and link-budget unit conventions (frozen).
//!
//! Frozen dB discipline: link chains are computed in dB via the named
//! helpers in this file — no other file may duplicate them. Frequencies
//! Hz, power W, temperatures K, rates bit/s; range km with ONE named
//! km-to-m conversion ([`km_to_m`]) inside FSPL. Time is TDB `et` seconds
//! past J2000 everywhere.

/// Boltzmann constant, exact SI value (J/K).
pub const BOLTZMANN_J_PER_K: f64 = 1.380649e-23;

/// Boltzmann constant expressed in dBW/(K·Hz): `10*log10(1.380649e-23)`.
///
/// Added in link chains as `-k` (subtracting Boltzmann in dB).
pub const BOLTZMANN_DBW_PER_K_HZ: f64 = -228.599_167_173_217_67;

/// Speed of light in vacuum, exact SI value (m/s).
///
/// This is the single home for `c` in `native/core`; C1 FSPL and C4
/// Doppler must reference this constant.
pub const SPEED_OF_LIGHT_M_S: f64 = 299_792_458.0;

/// Convert a linear ratio to decibels: `10*log10(linear)`.
///
/// IEEE-754 behavior: `db(0.0)` is negative infinity and `db` of a
/// negative value is NaN; callers pass positive linear quantities.
pub fn db(linear: f64) -> f64 {
    10.0 * linear.log10()
}

/// Convert decibels to a linear ratio: `10^(decibels/10)`.
pub fn undb(decibels: f64) -> f64 {
    10f64.powf(decibels / 10.0)
}

/// The ONE named km-to-m conversion used inside FSPL (frozen convention).
///
/// Range stays in km everywhere else in the link chain; C1 FSPL calls
/// this helper at the single point where meters are needed.
pub fn km_to_m(range_km: f64) -> f64 {
    range_km * 1.0e3
}

/// Combined end-to-end C/N0 (dB-Hz) of a transparent (bent-pipe)
/// transponder chain: `1/(c/n0)_total = sum over legs of 1/(c/n0)_leg`,
/// composed in the LINEAR domain and converted back to dB-Hz (single
/// named home for the formula — no other file may duplicate it).
///
/// Pure and never panics. Edge semantics (frozen):
/// - empty slice returns `f64::NEG_INFINITY` (no signal path, fail-soft);
/// - any leg at `-INFINITY` dB-Hz (zero linear C/N0) dominates and drives
///   the total to `-INFINITY` (`undb(INFINITY)` is `INFINITY`, so the
///   inverse sum diverges — that leg can never close);
/// - a leg of `INFINITY` dB-Hz contributes exactly `0` to the inverse sum
///   (an infinitely strong leg is transparent);
/// - all legs `INFINITY` give an inverse sum of `0`, hence a total of
///   `INFINITY`;
/// - NaN inputs propagate as NaN (callers pass evaluated per-leg C/N0
///   values).
pub fn combined_cn0_dbhz(leg_cn0_dbhz: &[f64]) -> f64 {
    if leg_cn0_dbhz.is_empty() {
        return f64::NEG_INFINITY;
    }
    // `undb(-x)` is `1/undb(x)` computed with one op fewer.
    let inv_sum: f64 = leg_cn0_dbhz.iter().map(|&x| undb(-x)).sum();
    // `-db(inv_sum)` is `db(1/inv_sum)` computed with one op fewer.
    -db(inv_sum)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// MILESTONE KEY TEST: db/undb round trip across 60 decades.
    #[test]
    fn db_undb_round_trip() {
        let mut values: Vec<f64> = (-30..=30).map(|e| 10f64.powi(e)).collect();
        values.extend_from_slice(&[3.7e-12, 42.0, 6.02e23]);
        for &x in &values {
            let rt = undb(db(x));
            let rel = ((rt - x) / x).abs();
            assert!(rel <= 1e-14, "undb(db({x})) = {rt}, rel err {rel}");
        }

        let mut y = -300.0;
        while y <= 300.0 {
            let rt = db(undb(y));
            let abs = (rt - y).abs();
            assert!(abs <= 1e-12, "db(undb({y})) = {rt}, abs err {abs}");
            y += 7.5;
        }
    }

    #[test]
    fn db_of_1000_is_30() {
        assert!((db(1000.0) - 30.0).abs() <= 1e-13);
        let rel = ((undb(30.0) - 1000.0) / 1000.0).abs();
        assert!(rel <= 1e-14);
    }

    #[test]
    fn boltzmann_constant_is_db_of_k() {
        assert!((db(BOLTZMANN_J_PER_K) - BOLTZMANN_DBW_PER_K_HZ).abs() <= 1e-12);
    }

    #[test]
    fn km_to_m_exact() {
        assert_eq!(km_to_m(1.0), 1000.0);
        assert_eq!(km_to_m(2.5), 2500.0);
    }

    /// Independent linear-domain oracle for [`combined_cn0_dbhz`] built
    /// entirely from raw `powf`/`log10` f64 ops (no `units.rs` helpers):
    /// `10*log10(1 / sum_legs(10^(-x/10)))`.
    fn combined_cn0_oracle(legs: &[f64]) -> f64 {
        let inv_sum: f64 = legs.iter().map(|&x| 10.0_f64.powf(-x / 10.0)).sum();
        10.0 * (1.0 / inv_sum).log10()
    }

    /// MILESTONE KEY TEST: two equal legs combine to exactly the leg
    /// value minus `10*log10(2) = 3.010299956639812` dB (plan tolerance
    /// 1e-9 absolute).
    #[test]
    fn two_equal_legs_lose_exactly_3_010_db() {
        for &x in &[50.0, 63.7, 80.0, 100.0] {
            let combined = combined_cn0_dbhz(&[x, x]);
            let expected = x - 3.010_299_956_639_812;
            let abs = (combined - expected).abs();
            assert!(
                abs <= 1e-9,
                "combined_cn0_dbhz([{x}, {x}]) = {combined}, expected {expected}, abs err {abs}"
            );
        }
    }

    /// `n` equal legs combine to the leg value minus `10*log10(n)`.
    #[test]
    fn n_equal_legs_lose_ten_log10_n() {
        for &x in &[50.0, 63.7, 80.0, 100.0] {
            for n in [3usize, 4] {
                let legs = vec![x; n];
                let combined = combined_cn0_dbhz(&legs);
                let expected = x - 10.0 * (n as f64).log10();
                let abs = (combined - expected).abs();
                assert!(
                    abs <= 1e-9,
                    "combined_cn0_dbhz of {n} legs at {x} = {combined}, expected {expected}, \
                     abs err {abs}"
                );
            }
        }
    }

    /// Unequal legs match an independent raw-f64 linear-domain oracle
    /// within 1e-12 relative.
    #[test]
    fn unequal_legs_match_linear_oracle() {
        let cases: [&[f64]; 2] = [&[60.0, 55.0], &[72.3, 68.1, 65.0]];
        for legs in cases {
            let combined = combined_cn0_dbhz(legs);
            let expected = combined_cn0_oracle(legs);
            let rel = ((combined - expected) / expected).abs();
            assert!(
                rel <= 1e-12,
                "combined_cn0_dbhz({legs:?}) = {combined}, oracle {expected}, rel err {rel}"
            );
        }
    }

    /// A single leg round-trips through the linear domain within 1e-12
    /// absolute.
    #[test]
    fn single_leg_round_trips() {
        for &x in &[10.0, 50.0, 63.7, 80.0, 100.0] {
            let combined = combined_cn0_dbhz(&[x]);
            let abs = (combined - x).abs();
            assert!(
                abs <= 1e-12,
                "combined_cn0_dbhz([{x}]) = {combined}, abs err {abs}"
            );
        }
    }

    /// The combination of two or more finite legs is STRICTLY below the
    /// minimum leg (each extra leg adds noise).
    #[test]
    fn combined_strictly_below_minimum_leg() {
        let grid = [40.0, 47.5, 55.0, 62.5, 70.0, 85.0];
        for &x in &grid {
            for &y in &grid {
                let combined = combined_cn0_dbhz(&[x, y]);
                let min_leg = x.min(y);
                assert!(
                    combined < min_leg,
                    "combined_cn0_dbhz([{x}, {y}]) = {combined} not strictly below {min_leg}"
                );
            }
        }
    }

    /// Frozen edge semantics, each asserted exactly.
    #[test]
    fn combined_cn0_edge_semantics() {
        // Empty slice: no signal path, fail-soft.
        assert_eq!(combined_cn0_dbhz(&[]), f64::NEG_INFINITY);
        // Any -INFINITY leg dominates.
        assert_eq!(
            combined_cn0_dbhz(&[f64::NEG_INFINITY, 60.0]),
            f64::NEG_INFINITY
        );
        assert_eq!(combined_cn0_dbhz(&[f64::NEG_INFINITY]), f64::NEG_INFINITY);
        // An INFINITY leg is transparent: bit-identical to dropping it.
        assert_eq!(
            combined_cn0_dbhz(&[f64::INFINITY, 60.0]).to_bits(),
            combined_cn0_dbhz(&[60.0]).to_bits()
        );
        // All legs INFINITY: inverse sum 0, total INFINITY.
        assert_eq!(
            combined_cn0_dbhz(&[f64::INFINITY, f64::INFINITY]),
            f64::INFINITY
        );
        // NaN propagates.
        assert!(combined_cn0_dbhz(&[f64::NAN, 60.0]).is_nan());
    }
}
