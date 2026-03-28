use std::f64::consts::PI;

/// J2 secular rates (rad/s) for RAAN, AOP, and mean-anomaly drift.
///
/// Returns `(dOmega_dt, domega_dt, dM0_dt)`.
///
/// Formulae (Brouwer, 1959):
/// ```text
/// p = a (1 - e^2)
/// n = sqrt(mu / a^3)
/// dOmega/dt = -3/2  n  J2  (R_eq / p)^2  cos(i)
/// domega/dt =  3/4  n  J2  (R_eq / p)^2  (5 cos^2(i) - 1)
/// dM0/dt    =  3/4  n  J2  (R_eq / p)^2  sqrt(1 - e^2)  (3 cos^2(i) - 1)
/// ```
pub fn j2_secular_rates(
    a: f64,
    e: f64,
    i: f64, // radians
    mu: f64,
    j2: f64,
    r_eq: f64,
) -> (f64, f64, f64) {
    let n = (mu / a.powi(3)).sqrt();
    let p = a * (1.0 - e * e);
    let re_p2 = (r_eq / p).powi(2);
    let cos_i = i.cos();
    let cos2_i = cos_i * cos_i;

    let d_omega = -1.5 * n * j2 * re_p2 * cos_i;
    let d_aop = 0.75 * n * j2 * re_p2 * (5.0 * cos2_i - 1.0);
    let d_m0 = 0.75 * n * j2 * re_p2 * (1.0 - e * e).sqrt() * (3.0 * cos2_i - 1.0);

    (d_omega, d_aop, d_m0)
}

/// Nodal period (seconds): time between successive ascending-node crossings.
///
/// `T_n = 2 pi / (n + domega/dt + dM0/dt)`
pub fn nodal_period(a: f64, e: f64, i: f64, mu: f64, j2: f64, r_eq: f64) -> f64 {
    let n = (mu / a.powi(3)).sqrt();
    let (_, d_aop, d_m0) = j2_secular_rates(a, e, i, mu, j2, r_eq);
    2.0 * PI / (n + d_aop + d_m0)
}

/// Nodal day (seconds): time for one body rotation relative to the ascending node.
///
/// `T_day = 2 pi / (omega_body - dOmega/dt)`
pub fn nodal_day(
    a: f64,
    e: f64,
    i: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64, // body sidereal rotation rate, rad/s
) -> f64 {
    let (d_omega, _, _) = j2_secular_rates(a, e, i, mu, j2, r_eq);
    2.0 * PI / (omega_body - d_omega)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Earth constants
    const MU_EARTH: f64 = 398_600.435_507;
    const J2_EARTH: f64 = 1.082_626_68e-3;
    const R_EARTH: f64 = 6378.137;
    const OMEGA_EARTH: f64 = 7.292_115_9e-5; // rad/s

    #[test]
    fn j2_rates_equatorial_zero_raan_drift_for_polar() {
        // At i = 90 deg, RAAN regression should be zero
        let i = PI / 2.0;
        let a = 7000.0;
        let (d_omega, _, _) = j2_secular_rates(a, 0.0, i, MU_EARTH, J2_EARTH, R_EARTH);
        assert!(d_omega.abs() < 1e-15);
    }

    #[test]
    fn nodal_period_leo() {
        // LEO at ~622 km alt (a = 7000 km), circular, 90 deg inc
        let a = 7000.0;
        let t_n = nodal_period(a, 0.0, PI / 2.0, MU_EARTH, J2_EARTH, R_EARTH);
        // Keplerian period ~ 5828 s, nodal should be close
        let t_kep = 2.0 * PI * (a.powi(3) / MU_EARTH).sqrt();
        assert!((t_n - t_kep).abs() / t_kep < 0.01); // within 1%
    }

    #[test]
    fn nodal_day_close_to_sidereal() {
        // For polar orbit, dOmega/dt = 0, so nodal day = sidereal day
        let a = 7000.0;
        let t_day = nodal_day(a, 0.0, PI / 2.0, MU_EARTH, J2_EARTH, R_EARTH, OMEGA_EARTH);
        let t_sid = 2.0 * PI / OMEGA_EARTH;
        assert!((t_day - t_sid).abs() / t_sid < 1e-10);
    }

    #[test]
    fn sun_synchronous_positive_raan_rate() {
        // SSO inclination ~98 deg should have positive dOmega/dt
        // (retrograde precession becomes prograde when i > 90 deg)
        let a = 7078.0; // ~700 km alt
        let i = 98.2_f64.to_radians();
        let (d_omega, _, _) = j2_secular_rates(a, 0.0, i, MU_EARTH, J2_EARTH, R_EARTH);
        assert!(d_omega > 0.0);
    }
}
