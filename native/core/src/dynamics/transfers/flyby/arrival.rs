use super::types::ArrivalResult;
/// Arrival / capture maneuver from a hyperbolic approach into a circular orbit.
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Compute the delta-V for a tangential capture burn from a hyperbolic
/// approach trajectory into a circular orbit.
///
/// # Parameters
/// - `v_inf`: hyperbolic excess speed at infinity (km/s)
/// - `orbit_radius`: radius of the target circular orbit (km)
/// - `mu`: gravitational parameter of the arrival body (km^3/s^2)
pub fn arrival_delta_v(v_inf: f64, orbit_radius: f64, mu: f64) -> LeibnizResult<ArrivalResult> {
    if v_inf < 0.0 || !v_inf.is_finite() {
        return Err(LeibnizError::validation(
            "v_inf must be non-negative and finite",
        ));
    }
    if orbit_radius <= 0.0 || !orbit_radius.is_finite() {
        return Err(LeibnizError::validation(
            "orbit radius must be positive and finite",
        ));
    }
    if mu <= 0.0 || !mu.is_finite() {
        return Err(LeibnizError::validation(
            "gravitational parameter must be positive and finite",
        ));
    }

    let v_circular = (mu / orbit_radius).sqrt();
    let v_approach = (v_inf * v_inf + 2.0 * mu / orbit_radius).sqrt();
    let delta_v = v_approach - v_circular;
    if [v_circular, v_approach, delta_v]
        .iter()
        .any(|value| !value.is_finite())
        || delta_v < 0.0
    {
        return Err(LeibnizError::validation(
            "arrival inputs produce non-finite or non-physical outputs",
        ));
    }

    Ok(ArrivalResult {
        delta_v,
        v_inf,
        v_approach,
        v_circular,
        orbit_radius,
    })
}

/// Compute the capture delta-V given an orbit altitude above the body surface.
///
/// # Parameters
/// - `v_inf`: hyperbolic excess speed (km/s)
/// - `altitude`: capture orbit altitude above the surface (km)
/// - `body_radius`: equatorial radius of the body (km)
/// - `mu`: gravitational parameter (km^3/s^2)
pub fn arrival_delta_v_from_altitude(
    v_inf: f64,
    altitude: f64,
    body_radius: f64,
    mu: f64,
) -> LeibnizResult<ArrivalResult> {
    if altitude < 0.0 || !altitude.is_finite() {
        return Err(LeibnizError::validation(
            "altitude must be non-negative and finite",
        ));
    }
    if body_radius <= 0.0 || !body_radius.is_finite() {
        return Err(LeibnizError::validation(
            "body radius must be positive and finite",
        ));
    }
    arrival_delta_v(v_inf, body_radius + altitude, mu)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU_MARS: f64 = 42_828.375816;
    const R_MARS: f64 = 3396.19;

    #[test]
    fn capture_at_mars() {
        let v_inf = 2.5; // km/s
        let altitude = 300.0;
        let result = arrival_delta_v_from_altitude(v_inf, altitude, R_MARS, MU_MARS).unwrap();
        // Circular velocity at 300 km: sqrt(42828/3696) ≈ 3.40
        assert!((result.v_circular - 3.40).abs() < 0.05);
        // Approach velocity: sqrt(6.25 + 2*42828/3696) ≈ sqrt(6.25+23.17) ≈ 5.42
        assert!(result.v_approach > 5.0 && result.v_approach < 6.0);
        assert!(result.delta_v > 1.5 && result.delta_v < 3.0);
    }

    #[test]
    fn zero_v_inf_gives_parabolic_capture_delta_v() {
        let r = R_MARS + 300.0;
        let result = arrival_delta_v(0.0, r, MU_MARS).unwrap();
        // v_inf=0 means parabolic approach; still need a burn to circularize
        let v_approach = (2.0 * MU_MARS / r).sqrt();
        let v_circ = (MU_MARS / r).sqrt();
        assert!((result.delta_v - (v_approach - v_circ)).abs() < 1.0e-12);
    }

    #[test]
    fn departure_and_arrival_symmetric() {
        use super::super::departure::departure_delta_v;
        let v_inf = 4.0;
        let r = 7000.0;
        let mu = 398_600.435507;
        let dep = departure_delta_v(v_inf, r, mu).unwrap();
        let arr = arrival_delta_v(v_inf, r, mu).unwrap();
        assert!(
            (dep.delta_v - arr.delta_v).abs() < 1.0e-12,
            "departure and arrival dV should be identical for the same geometry"
        );
    }

    #[test]
    fn rejects_overflowed_arrival_output() {
        assert!(arrival_delta_v(f64::MAX, R_MARS, MU_MARS).is_err());
        assert!(arrival_delta_v_from_altitude(2.5, f64::MAX, f64::MAX, MU_MARS).is_err());
    }
}
