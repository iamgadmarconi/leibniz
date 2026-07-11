use super::types::DepartureResult;
/// Departure maneuver from a circular parking orbit onto a hyperbolic escape.
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Compute the delta-V for a tangential departure burn from a circular
/// parking orbit to achieve a given hyperbolic excess velocity.
///
/// # Parameters
/// - `v_inf`: hyperbolic excess speed at infinity (km/s)
/// - `orbit_radius`: radius of the circular parking orbit (km)
/// - `mu`: gravitational parameter of the departure body (km^3/s^2)
pub fn departure_delta_v(v_inf: f64, orbit_radius: f64, mu: f64) -> LeibnizResult<DepartureResult> {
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
    let c3 = v_inf * v_inf;
    let v_escape = (c3 + 2.0 * mu / orbit_radius).sqrt();
    let delta_v = v_escape - v_circular;
    if [v_circular, c3, v_escape, delta_v]
        .iter()
        .any(|value| !value.is_finite())
        || delta_v < 0.0
    {
        return Err(LeibnizError::validation(
            "departure inputs produce non-finite or non-physical outputs",
        ));
    }

    Ok(DepartureResult {
        delta_v,
        v_inf,
        v_escape,
        v_circular,
        c3,
        orbit_radius,
    })
}

/// Compute the departure delta-V given a parking orbit altitude (above the
/// body surface) instead of an absolute orbit radius.
///
/// # Parameters
/// - `v_inf`: hyperbolic excess speed (km/s)
/// - `altitude`: parking orbit altitude above the surface (km)
/// - `body_radius`: equatorial radius of the body (km)
/// - `mu`: gravitational parameter (km^3/s^2)
pub fn departure_delta_v_from_altitude(
    v_inf: f64,
    altitude: f64,
    body_radius: f64,
    mu: f64,
) -> LeibnizResult<DepartureResult> {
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
    departure_delta_v(v_inf, body_radius + altitude, mu)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU_EARTH: f64 = 398_600.435507;
    const R_EARTH: f64 = 6378.137;

    #[test]
    fn departure_from_leo() {
        let v_inf = 3.0; // km/s
        let altitude = 200.0; // km
        let result = departure_delta_v_from_altitude(v_inf, altitude, R_EARTH, MU_EARTH).unwrap();
        // LEO circular velocity ~7.78 km/s
        assert!((result.v_circular - 7.784).abs() < 0.01);
        // Escape velocity at LEO for v_inf=3: sqrt(9 + 2*398600/6578) ≈ sqrt(9+121.2) ≈ 11.4
        assert!(result.v_escape > 11.0 && result.v_escape < 12.0);
        // delta-V should be ~3.6 km/s
        assert!(result.delta_v > 3.0 && result.delta_v < 4.5);
        assert!((result.c3 - 9.0).abs() < 1.0e-10);
    }

    #[test]
    fn zero_v_inf_gives_parabolic_escape_delta_v() {
        let r = R_EARTH + 200.0;
        let result = departure_delta_v(0.0, r, MU_EARTH).unwrap();
        // v_inf=0 means C3=0 (parabolic), still need burn from circular to escape
        let v_esc = (2.0 * MU_EARTH / r).sqrt();
        let v_circ = (MU_EARTH / r).sqrt();
        assert!((result.delta_v - (v_esc - v_circ)).abs() < 1.0e-12);
        assert!(result.c3.abs() < 1.0e-12);
    }

    #[test]
    fn rejects_negative_radius() {
        assert!(departure_delta_v(3.0, -100.0, MU_EARTH).is_err());
    }

    #[test]
    fn rejects_overflowed_departure_output() {
        assert!(departure_delta_v(f64::MAX, R_EARTH, MU_EARTH).is_err());
        assert!(departure_delta_v_from_altitude(3.0, f64::MAX, f64::MAX, MU_EARTH).is_err());
    }
}
