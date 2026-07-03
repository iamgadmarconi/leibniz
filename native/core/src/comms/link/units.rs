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
}
