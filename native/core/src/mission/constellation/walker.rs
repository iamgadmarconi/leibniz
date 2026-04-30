use std::f64::consts::PI;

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
pub fn earth_central_angle(altitude_km: f64, elevation_rad: f64, body_radius_km: f64) -> f64 {
    let r = body_radius_km;
    let ratio = r / (r + altitude_km);
    (ratio * elevation_rad.cos()).acos() - elevation_rad
}

/// Street-of-coverage half-width (radians) for `s` satellites per plane.
///
/// `theta_street = arcsin(sin(theta) * cos(pi / s))`
pub fn street_half_width(theta: f64, s: usize) -> f64 {
    if s == 0 {
        return 0.0;
    }
    let arg = theta.sin() * (PI / s as f64).cos();
    arg.clamp(-1.0, 1.0).asin()
}

/// Minimum satellites per plane to achieve a required street half-width.
///
/// From `theta_street = arcsin(sin(theta) * cos(pi/S))`, solve for S:
/// `S >= pi / arccos(sin(theta_street_req) / sin(theta))`
fn min_s_for_street(theta: f64, theta_street_req: f64) -> Option<usize> {
    if theta <= 0.0 || theta_street_req <= 0.0 {
        return None;
    }
    let ratio = theta_street_req.sin() / theta.sin();
    if ratio > 1.0 {
        return None; // impossible: required street wider than footprint
    }
    let denom = ratio.clamp(-1.0, 1.0).acos();
    if denom <= 0.0 {
        return Some(1);
    }
    Some((PI / denom).ceil() as usize)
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
) -> WalkerSizingResult {
    let eps = elevation_deg.to_radians();
    let inc = inclination_deg.to_radians();
    let theta = earth_central_angle(altitude_km, eps, body_radius_km);

    let is_near_polar = (inc - PI / 2.0).abs() < 5.0_f64.to_radians();

    let mut best_t = usize::MAX;
    let mut best_p = 0usize;
    let mut best_s = 0usize;
    let mut best_ts = 0.0f64;

    // Sweep P from 1 up to a reasonable maximum
    let max_p = ((PI / theta).ceil() as usize).max(2).min(200);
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

        if let Some(s) = min_s_for_street(theta, theta_street_req) {
            let s = s.max(1);
            let t = p * s;
            if t < best_t {
                best_t = t;
                best_p = p;
                best_s = s;
                best_ts = street_half_width(theta, s);
            }
        }
    }

    if best_t == usize::MAX {
        // Fallback: single plane, enough sats for in-plane coverage
        best_p = 1;
        best_s = ((PI / theta).ceil() as usize).max(1);
        best_t = best_s;
        best_ts = street_half_width(theta, best_s);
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
        let ts2 = street_half_width(theta, s2);
        if ts2 > best_ts {
            let p2 = if is_near_polar {
                (PI / (2.0 * ts2)).ceil() as usize
            } else {
                (PI * inc.sin() / (2.0 * ts2)).ceil() as usize
            };
            let p2 = p2.max(1);
            let t2 = p2 * s2;
            if t2 != best_t {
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

    WalkerSizingResult {
        theta_deg: theta.to_degrees(),
        theta_street_deg: best_ts.to_degrees(),
        min_s: best_s,
        min_p: best_p,
        min_t: best_t,
        candidates,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const R_EARTH: f64 = 6378.137;

    #[test]
    fn central_angle_gps() {
        // GPS: h ~ 20200 km, eps = 5 deg
        // Geocentric half-angle is large (~71 deg) because GPS is very high
        let theta = earth_central_angle(20200.0, 5.0_f64.to_radians(), R_EARTH);
        let theta_deg = theta.to_degrees();
        assert!(theta_deg > 69.0 && theta_deg < 73.0, "theta = {theta_deg}");
    }

    #[test]
    fn central_angle_leo() {
        // LEO: h ~ 780 km, eps = 5 deg
        let theta = earth_central_angle(780.0, 5.0_f64.to_radians(), R_EARTH);
        let theta_deg = theta.to_degrees();
        assert!(theta_deg > 15.0 && theta_deg < 30.0, "theta = {theta_deg}");
    }

    #[test]
    fn street_width_increases_with_s() {
        let theta = 15.0_f64.to_radians();
        let tw1 = street_half_width(theta, 3);
        let tw2 = street_half_width(theta, 6);
        assert!(tw2 > tw1);
    }

    #[test]
    fn size_walker_produces_valid_candidates() {
        let result = size_walker(780.0, 5.0, 86.4, R_EARTH);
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
        let result = size_walker(20200.0, 5.0, 55.0, R_EARTH);
        assert!(result.min_t <= 30, "T = {}", result.min_t);
    }
}
