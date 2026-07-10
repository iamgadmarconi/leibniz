use std::f64::consts::PI;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

const MAX_WALKER_PLANES: usize = 200;
const MAX_SATELLITES_PER_PLANE: usize = 10_000;
const MAX_WALKER_TOTAL_SATELLITES: usize = 1_000_000;
const MIN_FOOTPRINT_ANGLE_RAD: f64 = 1.0e-12;

#[derive(Debug, Clone)]
pub struct WalkerCandidate {
    pub t: usize,
    pub p: usize,
    pub f: usize,
    pub s: usize,
}

#[derive(Debug, Clone)]
pub struct WalkerSizingResult {
    pub theta_deg: f64,
    pub theta_street_deg: f64,
    pub min_s: usize,
    pub min_p: usize,
    pub min_t: usize,
    pub candidates: Vec<WalkerCandidate>,
}

/// Earth central half-angle (radians).
///
/// `theta = arccos[R / (R + h) * cos(eps)] - eps`
///
/// where `R` = body radius (km), `h` = altitude (km), `eps` = min elevation (rad).
pub fn earth_central_angle(
    altitude_km: f64,
    elevation_rad: f64,
    body_radius_km: f64,
) -> LeibnizResult<f64> {
    if !altitude_km.is_finite() || altitude_km < 0.0 {
        return Err(LeibnizError::validation(
            "Walker altitude must be finite and nonnegative",
        ));
    }
    if !elevation_rad.is_finite() || !(0.0..PI / 2.0).contains(&elevation_rad) {
        return Err(LeibnizError::validation(
            "Walker minimum elevation must be finite and in [0, pi/2) radians",
        ));
    }
    if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(
            "Walker body radius must be finite and positive",
        ));
    }
    let r = body_radius_km;
    let ratio = r / (r + altitude_km);
    let theta = (ratio * elevation_rad.cos()).acos() - elevation_rad;
    if !theta.is_finite() || theta < 0.0 {
        return Err(LeibnizError::runtime(
            "Walker central-angle geometry produced a non-finite result",
        ));
    }
    Ok(theta)
}

/// Street-of-coverage half-width (radians) for `s` satellites per plane.
///
/// `theta_street = arcsin(sin(theta) * cos(pi / s))`
pub fn street_half_width(theta: f64, s: usize) -> LeibnizResult<f64> {
    if !theta.is_finite() || theta <= 0.0 || theta >= PI {
        return Err(LeibnizError::validation(
            "Walker footprint half-angle must be finite and in (0, pi)",
        ));
    }
    if s == 0 || s > MAX_SATELLITES_PER_PLANE {
        return Err(LeibnizError::validation(format!(
            "Walker satellites per plane must be in 1..={MAX_SATELLITES_PER_PLANE}, got {s}"
        )));
    }
    let arg = theta.sin() * (PI / s as f64).cos();
    let width = arg.clamp(-1.0, 1.0).asin();
    if !width.is_finite() {
        return Err(LeibnizError::runtime(
            "Walker street-width geometry produced a non-finite result",
        ));
    }
    Ok(width)
}

/// Minimum satellites per plane to achieve a required street half-width.
///
/// From `theta_street = arcsin(sin(theta) * cos(pi/S))`, solve for S:
/// `S >= pi / arccos(sin(theta_street_req) / sin(theta))`
fn min_s_for_street(theta: f64, theta_street_req: f64) -> LeibnizResult<Option<usize>> {
    if theta <= 0.0 || theta_street_req <= 0.0 {
        return Ok(None);
    }
    let ratio = theta_street_req.sin() / theta.sin();
    if ratio > 1.0 {
        return Ok(None); // impossible: required street wider than footprint
    }
    let denom = ratio.clamp(-1.0, 1.0).acos();
    if !denom.is_finite() || denom <= 0.0 {
        return Ok(None);
    }
    let required = (PI / denom).ceil();
    if !required.is_finite() || required > MAX_SATELLITES_PER_PLANE as f64 {
        return Ok(None);
    }
    Ok(Some(required.max(1.0) as usize))
}

/// Full Walker / Streets-of-Coverage sizing.
///
/// Finds the minimum total satellites `T = P * S` for continuous single-coverage
/// by iterating over plane counts `P` and finding the minimum `S` for each.
pub fn size_walker(
    altitude_km: f64,
    elevation_deg: f64,
    inclination_deg: f64,
    body_radius_km: f64,
) -> LeibnizResult<WalkerSizingResult> {
    if !elevation_deg.is_finite() || !(0.0..90.0).contains(&elevation_deg) {
        return Err(LeibnizError::validation(
            "Walker minimum elevation must be finite and in [0, 90) degrees",
        ));
    }
    if !inclination_deg.is_finite() || !(0.0..=180.0).contains(&inclination_deg) {
        return Err(LeibnizError::validation(
            "Walker inclination must be finite and in [0, 180] degrees",
        ));
    }
    let eps = elevation_deg.to_radians();
    let inc = inclination_deg.to_radians();
    let theta = earth_central_angle(altitude_km, eps, body_radius_km)?;
    if theta < MIN_FOOTPRINT_ANGLE_RAD {
        return Err(LeibnizError::validation(
            "Walker footprint is too small for bounded constellation sizing",
        ));
    }

    let is_near_polar = (inc - PI / 2.0).abs() < 5.0_f64.to_radians();

    let mut best_t = usize::MAX;
    let mut best_p = 0usize;
    let mut best_s = 0usize;
    let mut best_ts = 0.0f64;

    // Sweep P from 1 up to a reasonable maximum
    let max_p = (PI / theta).ceil().max(2.0).min(MAX_WALKER_PLANES as f64) as usize;
    for p in 1..=max_p {
        // Required street half-width for P planes to cover the latitude band
        let theta_street_req = if is_near_polar {
            PI / (2.0 * p as f64)
        } else {
            PI * inc.sin() / (2.0 * p as f64)
        };

        if theta_street_req > theta {
            continue; // this P is too few planes
        }

        if let Some(s) = min_s_for_street(theta, theta_street_req)? {
            let s = s.max(1);
            let t = p.checked_mul(s).ok_or_else(|| {
                LeibnizError::validation("Walker total-satellite estimate overflowed")
            })?;
            if t > MAX_WALKER_TOTAL_SATELLITES {
                continue;
            }
            if t < best_t {
                best_t = t;
                best_p = p;
                best_s = s;
                best_ts = street_half_width(theta, s)?;
            }
        }
    }

    if best_t == usize::MAX {
        return Err(LeibnizError::validation(format!(
            "Walker coverage has no solution within {MAX_WALKER_PLANES} planes, {MAX_SATELLITES_PER_PLANE} satellites per plane, and {MAX_WALKER_TOTAL_SATELLITES} total satellites"
        )));
    }

    // Generate candidates: minimum config + nearby F values
    let mut candidates = Vec::new();
    for f in 0..best_p {
        candidates.push(WalkerCandidate {
            t: best_t,
            p: best_p,
            f,
            s: best_s,
        });
    }

    // Try one extra sat per plane for a potentially lower P
    if best_s < 200 {
        let s2 = best_s + 1;
        let ts2 = street_half_width(theta, s2)?;
        if ts2 > best_ts {
            let required_planes = if is_near_polar {
                PI / (2.0 * ts2)
            } else {
                PI * inc.sin() / (2.0 * ts2)
            };
            if required_planes.is_finite() && required_planes <= MAX_WALKER_PLANES as f64 {
                let p2 = required_planes.ceil().max(1.0) as usize;
                let Some(t2) = p2.checked_mul(s2) else {
                    return Err(LeibnizError::validation(
                        "Walker nearby-candidate total overflowed",
                    ));
                };
                if t2 <= MAX_WALKER_TOTAL_SATELLITES && t2 != best_t {
                    for f in 0..p2 {
                        candidates.push(WalkerCandidate {
                            t: t2,
                            p: p2,
                            f,
                            s: s2,
                        });
                    }
                }
            }
        }
    }

    Ok(WalkerSizingResult {
        theta_deg: theta.to_degrees(),
        theta_street_deg: best_ts.to_degrees(),
        min_s: best_s,
        min_p: best_p,
        min_t: best_t,
        candidates,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const R_EARTH: f64 = 6378.137;

    #[test]
    fn central_angle_gps() {
        // GPS: h ~ 20200 km, eps = 5 deg
        // Geocentric half-angle is large (~71 deg) because GPS is very high
        let theta = earth_central_angle(20200.0, 5.0_f64.to_radians(), R_EARTH).unwrap();
        let theta_deg = theta.to_degrees();
        assert!(theta_deg > 69.0 && theta_deg < 73.0, "theta = {theta_deg}");
    }

    #[test]
    fn central_angle_leo() {
        // LEO: h ~ 780 km, eps = 5 deg
        let theta = earth_central_angle(780.0, 5.0_f64.to_radians(), R_EARTH).unwrap();
        let theta_deg = theta.to_degrees();
        assert!(theta_deg > 15.0 && theta_deg < 30.0, "theta = {theta_deg}");
    }

    #[test]
    fn street_width_increases_with_s() {
        let theta = 15.0_f64.to_radians();
        let tw1 = street_half_width(theta, 3).unwrap();
        let tw2 = street_half_width(theta, 6).unwrap();
        assert!(tw2 > tw1);
    }

    #[test]
    fn size_walker_produces_valid_candidates() {
        let result = size_walker(780.0, 5.0, 86.4, R_EARTH).unwrap();
        assert!(result.min_t > 0);
        assert!(result.min_s > 0);
        assert!(result.min_p > 0);
        assert_eq!(result.min_t, result.min_s * result.min_p);
        assert!(!result.candidates.is_empty());
        for c in &result.candidates {
            assert!(c.f < c.p, "F={} should be < P={}", c.f, c.p);
        }
    }

    #[test]
    fn size_walker_gps_altitude() {
        // At GPS altitude, few satellites needed due to large theta
        let result = size_walker(20200.0, 5.0, 55.0, R_EARTH).unwrap();
        assert!(result.min_t <= 30, "T = {}", result.min_t);
    }

    #[test]
    fn walker_sizing_rejects_nonfinite_or_degenerate_geometry() {
        assert!(size_walker(f64::NAN, 5.0, 90.0, R_EARTH).is_err());
        assert!(size_walker(780.0, 90.0, 90.0, R_EARTH).is_err());
        assert!(street_half_width(15.0_f64.to_radians(), 0).is_err());
    }
}
