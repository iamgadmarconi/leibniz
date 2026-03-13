/// Core flyby geometry: turning angle, v-infinity rotation, B-plane mapping.
use crate::errors::{LeibnizError, LeibnizResult};

use super::super::lambert::helpers::{cross3, norm3, scale3};
use super::types::{BPlane, FlybyResult, PoweredFlybyResult, PoweredSwingbyInverseResult};

// ---------------------------------------------------------------------------
// Turning angle
// ---------------------------------------------------------------------------

/// Compute the flyby turning angle for an unpowered gravity assist.
///
/// `v_inf_mag` is the hyperbolic excess speed (km/s), `r_p` is the periapsis
/// radius (km), and `mu` is the flyby body gravitational parameter (km^3/s^2).
///
/// Returns the turning angle in radians.
pub fn turning_angle(v_inf_mag: f64, r_p: f64, mu: f64) -> LeibnizResult<f64> {
    if v_inf_mag <= 0.0 || !v_inf_mag.is_finite() {
        return Err(LeibnizError::validation(
            "v_inf magnitude must be positive and finite",
        ));
    }
    if r_p <= 0.0 || !r_p.is_finite() {
        return Err(LeibnizError::validation(
            "periapsis radius must be positive and finite",
        ));
    }
    if mu <= 0.0 || !mu.is_finite() {
        return Err(LeibnizError::validation(
            "gravitational parameter must be positive and finite",
        ));
    }
    let e = 1.0 + r_p * v_inf_mag * v_inf_mag / mu;
    let sin_half = (1.0 / e).clamp(-1.0, 1.0);
    Ok(2.0 * sin_half.asin())
}

/// Eccentricity of the flyby hyperbola.
#[inline]
pub fn flyby_eccentricity(v_inf_mag: f64, r_p: f64, mu: f64) -> f64 {
    1.0 + r_p * v_inf_mag * v_inf_mag / mu
}

/// Semi-major axis of the flyby hyperbola (negative for hyperbolic orbits).
#[inline]
pub fn flyby_semi_major_axis(v_inf_mag: f64, mu: f64) -> f64 {
    -mu / (v_inf_mag * v_inf_mag)
}

/// Impact parameter B for a flyby hyperbola.
///
/// B = r_p * sqrt(1 + 2*mu / (r_p * v_inf^2)) = r_p * sqrt(e^2 - 1) / ... no,
/// more precisely B = a * sqrt(e^2 - 1) where a = mu / v_inf^2 (positive).
#[inline]
pub fn impact_parameter(v_inf_mag: f64, r_p: f64, mu: f64) -> f64 {
    let e = flyby_eccentricity(v_inf_mag, r_p, mu);
    let a_abs = mu / (v_inf_mag * v_inf_mag);
    a_abs * (e * e - 1.0).max(0.0).sqrt()
}

// ---------------------------------------------------------------------------
// B-plane frame
// ---------------------------------------------------------------------------

/// Reference direction for B-plane construction (ecliptic north pole).
const K_REF: [f64; 3] = [0.0, 0.0, 1.0];

/// Build the B-plane orthonormal frame (S, T, R) from an incoming v-infinity
/// vector.
///
/// - S = v_inf_in / |v_inf_in|  (along the incoming asymptote)
/// - T = S x k / |S x k|       (in the ecliptic plane, perpendicular to S)
/// - R = S x T                  (completes the right-handed triad)
///
/// Falls back to [1,0,0] as the reference direction if S is nearly parallel
/// to the ecliptic pole.
pub fn bplane_frame(v_inf_in: [f64; 3]) -> LeibnizResult<([f64; 3], [f64; 3], [f64; 3])> {
    let v_mag = norm3(v_inf_in);
    if v_mag < 1.0e-15 {
        return Err(LeibnizError::validation(
            "incoming v-infinity vector must be non-zero",
        ));
    }
    let s = scale3(v_inf_in, 1.0 / v_mag);

    let mut cross = cross3(s, K_REF);
    let mut cross_mag = norm3(cross);
    if cross_mag < 1.0e-12 {
        cross = cross3(s, [1.0, 0.0, 0.0]);
        cross_mag = norm3(cross);
        if cross_mag < 1.0e-12 {
            cross = cross3(s, [0.0, 1.0, 0.0]);
            cross_mag = norm3(cross);
        }
    }
    let t = scale3(cross, 1.0 / cross_mag);
    let r = cross3(s, t);

    Ok((s, t, r))
}

fn normalize_or_error(label: &str, vec: [f64; 3]) -> LeibnizResult<[f64; 3]> {
    let mag = norm3(vec);
    if !mag.is_finite() || mag < 1.0e-15 {
        return Err(LeibnizError::validation(format!(
            "{label} must be non-zero and finite"
        )));
    }
    Ok(scale3(vec, 1.0 / mag))
}

/// Build the GTOP flyby frame used by `mga_dsm.cpp`.
///
/// GTOP defines the outgoing turn plane from:
/// - `ix = v_inf_in / |v_inf_in|`
/// - `iy = normalize(ix x v_planet_hat)`
/// - `iz = ix x iy`
///
/// This differs from the generic B-plane helper above because the frame is
/// tied to the flyby body's heliocentric velocity direction instead of a fixed
/// inertial reference axis.
pub fn gtop_flyby_frame(
    v_inf_in: [f64; 3],
    body_velocity: [f64; 3],
) -> LeibnizResult<([f64; 3], [f64; 3], [f64; 3])> {
    let ix = normalize_or_error("incoming v-infinity vector", v_inf_in)?;
    let v_planet_hat = normalize_or_error("flyby body velocity", body_velocity)?;
    let iy_raw = cross3(ix, v_planet_hat);
    let iy = match normalize_or_error("GTOP flyby transverse axis", iy_raw) {
        Ok(axis) => axis,
        Err(_) => {
            let (_s, t, r) = bplane_frame(v_inf_in)?;
            return Ok((ix, t, r));
        }
    };
    let iz = cross3(ix, iy);
    Ok((ix, iy, iz))
}

// ---------------------------------------------------------------------------
// B-plane coordinates
// ---------------------------------------------------------------------------

/// Compute B-plane coordinates from periapsis radius and B-plane angle.
pub fn bplane_from_rp_beta(v_inf_mag: f64, r_p: f64, beta: f64, mu: f64) -> LeibnizResult<BPlane> {
    if v_inf_mag <= 0.0 || !v_inf_mag.is_finite() {
        return Err(LeibnizError::validation(
            "v_inf must be positive and finite",
        ));
    }
    if r_p <= 0.0 || !r_p.is_finite() {
        return Err(LeibnizError::validation(
            "periapsis radius must be positive and finite",
        ));
    }
    let b = impact_parameter(v_inf_mag, r_p, mu);
    Ok(BPlane {
        b_t: b * beta.cos(),
        b_r: b * beta.sin(),
        b_mag: b,
        beta,
    })
}

/// Recover (r_p, beta) from B-plane coordinates (B_T, B_R).
pub fn rp_beta_from_bplane(
    b_t: f64,
    b_r: f64,
    v_inf_mag: f64,
    mu: f64,
) -> LeibnizResult<(f64, f64)> {
    if v_inf_mag <= 0.0 || !v_inf_mag.is_finite() {
        return Err(LeibnizError::validation(
            "v_inf must be positive and finite",
        ));
    }
    let b = (b_t * b_t + b_r * b_r).sqrt();
    let beta = b_r.atan2(b_t);
    // B = |a| * sqrt(e^2 - 1), |a| = mu/v_inf^2, e = 1 + r_p*v_inf^2/mu
    // B^2 = (mu/v_inf^2)^2 * ((1+r_p*v_inf^2/mu)^2 - 1)
    //      = (mu/v_inf^2)^2 * (2*r_p*v_inf^2/mu + r_p^2*v_inf^4/mu^2)
    //      = r_p^2 + 2*mu*r_p/v_inf^2
    // => r_p^2 + 2*mu/v_inf^2 * r_p - B^2 = 0
    let two_mu_over_v2 = 2.0 * mu / (v_inf_mag * v_inf_mag);
    let discriminant = two_mu_over_v2 * two_mu_over_v2 + 4.0 * b * b;
    let r_p = (-two_mu_over_v2 + discriminant.sqrt()) / 2.0;
    if r_p <= 0.0 || !r_p.is_finite() {
        return Err(LeibnizError::validation(
            "B-plane coordinates yield a non-physical periapsis radius",
        ));
    }
    Ok((r_p, beta))
}

// ---------------------------------------------------------------------------
// V-infinity rotation (unpowered flyby)
// ---------------------------------------------------------------------------

/// Rotate the incoming v-infinity vector through an unpowered gravity assist.
///
/// The outgoing v-infinity has the same magnitude as the incoming one. The
/// deflection angle is determined by `r_p` and `mu`; the plane of the turn
/// is set by the B-plane angle `beta`.
///
/// Returns a [`FlybyResult`] with the outgoing v-infinity vector and flyby
/// orbital elements.
pub fn unpowered_flyby(
    v_inf_in: [f64; 3],
    r_p: f64,
    beta: f64,
    mu: f64,
) -> LeibnizResult<FlybyResult> {
    let v_mag = norm3(v_inf_in);
    if v_mag < 1.0e-15 {
        return Err(LeibnizError::validation(
            "incoming v-infinity must be non-zero",
        ));
    }
    let delta = turning_angle(v_mag, r_p, mu)?;

    let (s, t, r) = bplane_frame(v_inf_in)?;

    let cos_d = delta.cos();
    let sin_d = delta.sin();
    let cos_b = beta.cos();
    let sin_b = beta.sin();

    // v_inf_out_hat = cos(delta)*S + sin(delta)*(cos(beta)*T + sin(beta)*R)
    let v_inf_out = [
        v_mag * (cos_d * s[0] + sin_d * (cos_b * t[0] + sin_b * r[0])),
        v_mag * (cos_d * s[1] + sin_d * (cos_b * t[1] + sin_b * r[1])),
        v_mag * (cos_d * s[2] + sin_d * (cos_b * t[2] + sin_b * r[2])),
    ];

    let e = flyby_eccentricity(v_mag, r_p, mu);
    let a = flyby_semi_major_axis(v_mag, mu);
    let b = impact_parameter(v_mag, r_p, mu);

    Ok(FlybyResult {
        v_inf_out,
        turning_angle: delta,
        eccentricity: e,
        semi_major_axis: a,
        periapsis_radius: r_p,
        impact_parameter: b,
    })
}

/// Rotate the incoming v-infinity vector through an unpowered flyby using the
/// same frame construction as the GTOP MGADSM reference.
pub fn unpowered_flyby_gtop(
    v_inf_in: [f64; 3],
    body_velocity: [f64; 3],
    r_p: f64,
    gamma: f64,
    mu: f64,
) -> LeibnizResult<FlybyResult> {
    let v_mag = norm3(v_inf_in);
    if v_mag < 1.0e-15 {
        return Err(LeibnizError::validation(
            "incoming v-infinity must be non-zero",
        ));
    }
    let delta = turning_angle(v_mag, r_p, mu)?;
    let (ix, iy, iz) = gtop_flyby_frame(v_inf_in, body_velocity)?;
    let cos_d = delta.cos();
    let sin_d = delta.sin();
    let cos_g = gamma.cos();
    let sin_g = gamma.sin();

    let v_inf_out = [
        v_mag * (cos_d * ix[0] + sin_d * (cos_g * iy[0] + sin_g * iz[0])),
        v_mag * (cos_d * ix[1] + sin_d * (cos_g * iy[1] + sin_g * iz[1])),
        v_mag * (cos_d * ix[2] + sin_d * (cos_g * iy[2] + sin_g * iz[2])),
    ];

    let e = flyby_eccentricity(v_mag, r_p, mu);
    let a = flyby_semi_major_axis(v_mag, mu);
    let b = impact_parameter(v_mag, r_p, mu);

    Ok(FlybyResult {
        v_inf_out,
        turning_angle: delta,
        eccentricity: e,
        semi_major_axis: a,
        periapsis_radius: r_p,
        impact_parameter: b,
    })
}

/// Perform a powered flyby with a delta-V applied at periapsis.
///
/// The periapsis maneuver changes the speed at periapsis, resulting in
/// different incoming and outgoing v-infinity magnitudes. The total bending
/// is the sum of the incoming and outgoing half-deflections.
///
/// `v_inf_in`: incoming v-infinity vector (km/s)
/// `v_inf_out_mag`: desired outgoing v-infinity magnitude (km/s)
/// `r_p`: periapsis radius (km)
/// `beta`: B-plane angle (rad)
/// `mu`: flyby body gravitational parameter (km^3/s^2)
pub fn powered_flyby(
    v_inf_in: [f64; 3],
    v_inf_out_mag: f64,
    r_p: f64,
    beta: f64,
    mu: f64,
) -> LeibnizResult<PoweredFlybyResult> {
    let v_in_mag = norm3(v_inf_in);
    if v_in_mag < 1.0e-15 {
        return Err(LeibnizError::validation(
            "incoming v-infinity must be non-zero",
        ));
    }
    if v_inf_out_mag <= 0.0 || !v_inf_out_mag.is_finite() {
        return Err(LeibnizError::validation(
            "outgoing v-infinity magnitude must be positive and finite",
        ));
    }

    // Incoming half-deflection
    let e_in = flyby_eccentricity(v_in_mag, r_p, mu);
    let delta_in = (1.0 / e_in).clamp(-1.0, 1.0).asin();

    // Outgoing half-deflection
    let e_out = flyby_eccentricity(v_inf_out_mag, r_p, mu);
    let delta_out = (1.0 / e_out).clamp(-1.0, 1.0).asin();

    let total_bending = delta_in + delta_out;

    // Periapsis speeds on incoming and outgoing hyperbolas
    let v_p_in = (v_in_mag * v_in_mag + 2.0 * mu / r_p).sqrt();
    let v_p_out = (v_inf_out_mag * v_inf_out_mag + 2.0 * mu / r_p).sqrt();
    let dv_periapsis = (v_p_out - v_p_in).abs();

    // Compute outgoing direction using the total bending angle
    let (s, t, r) = bplane_frame(v_inf_in)?;
    let cos_d = total_bending.cos();
    let sin_d = total_bending.sin();
    let cos_b = beta.cos();
    let sin_b = beta.sin();

    let v_inf_out = [
        v_inf_out_mag * (cos_d * s[0] + sin_d * (cos_b * t[0] + sin_b * r[0])),
        v_inf_out_mag * (cos_d * s[1] + sin_d * (cos_b * t[1] + sin_b * r[1])),
        v_inf_out_mag * (cos_d * s[2] + sin_d * (cos_b * t[2] + sin_b * r[2])),
    ];

    Ok(PoweredFlybyResult {
        v_inf_out,
        turning_angle_in: delta_in,
        turning_angle_out: delta_out,
        total_bending,
        delta_v_periapsis: dv_periapsis,
        periapsis_radius: r_p,
    })
}

/// Invert a GTOP-style powered swingby from incoming/outgoing v-infinity
/// magnitudes and the required total bending angle.
pub fn powered_swingby_inverse(
    v_inf_in_mag: f64,
    v_inf_out_mag: f64,
    total_bending: f64,
    mu: f64,
) -> LeibnizResult<PoweredSwingbyInverseResult> {
    if v_inf_in_mag <= 0.0 || !v_inf_in_mag.is_finite() {
        return Err(LeibnizError::validation(
            "incoming v-infinity magnitude must be positive and finite",
        ));
    }
    if v_inf_out_mag <= 0.0 || !v_inf_out_mag.is_finite() {
        return Err(LeibnizError::validation(
            "outgoing v-infinity magnitude must be positive and finite",
        ));
    }
    if !total_bending.is_finite() || !(0.0..std::f64::consts::PI).contains(&total_bending) {
        return Err(LeibnizError::validation(
            "total bending angle must be finite and in [0, pi)",
        ));
    }
    if mu <= 0.0 || !mu.is_finite() {
        return Err(LeibnizError::validation(
            "gravitational parameter must be positive and finite",
        ));
    }

    let max_iter = 30usize;
    let tolerance = 1.0e-8;
    let a_in = mu / (v_inf_in_mag * v_inf_in_mag);
    let a_out = mu / (v_inf_out_mag * v_inf_out_mag);
    let mut r_p = mu.max(1.0);
    let mut err = f64::INFINITY;

    for _ in 0..max_iter {
        let f = (a_in / (a_in + r_p)).clamp(-1.0, 1.0).asin()
            + (a_out / (a_out + r_p)).clamp(-1.0, 1.0).asin()
            - total_bending;
        let df = -a_in / (((r_p + 2.0 * a_in) * r_p).sqrt() * (a_in + r_p))
            - a_out / (((r_p + 2.0 * a_out) * r_p).sqrt() * (a_out + r_p));
        if !df.is_finite() || df.abs() < 1.0e-15 {
            break;
        }
        let r_p_new = r_p - f / df;
        if r_p_new > 0.0 && r_p_new.is_finite() {
            err = (r_p_new - r_p).abs();
            r_p = r_p_new;
            if err <= tolerance {
                break;
            }
        } else {
            r_p *= 0.5;
        }
    }

    if !r_p.is_finite() || r_p <= 0.0 || err.is_nan() {
        return Err(LeibnizError::validation(
            "failed to invert powered swingby geometry",
        ));
    }

    let turning_angle_in = (a_in / (a_in + r_p)).clamp(-1.0, 1.0).asin();
    let turning_angle_out = (a_out / (a_out + r_p)).clamp(-1.0, 1.0).asin();
    let delta_v_periapsis =
        ((v_inf_out_mag * v_inf_out_mag + 2.0 * mu / r_p).sqrt()
            - (v_inf_in_mag * v_inf_in_mag + 2.0 * mu / r_p).sqrt())
        .abs();

    Ok(PoweredSwingbyInverseResult {
        turning_angle_in,
        turning_angle_out,
        total_bending,
        delta_v_periapsis,
        periapsis_radius: r_p,
    })
}

// ---------------------------------------------------------------------------
// SOI
// ---------------------------------------------------------------------------

/// Sphere of influence radius (km) using the Laplace approximation.
///
/// `a_body` is the body's heliocentric semi-major axis (km).
pub fn soi_radius(a_body: f64, mu_body: f64, mu_sun: f64) -> f64 {
    a_body * (mu_body / mu_sun).powf(0.4)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transfers::lambert::helpers::dot3;
    use std::f64::consts::PI;
    const MU_EARTH: f64 = 398_600.435507;
    const MU_JUPITER: f64 = 126_686_531.9003704;
    const MU_SUN: f64 = 132_712_440_041.94;

    #[test]
    fn turning_angle_earth_flyby() {
        let v_inf = 5.0; // km/s
        let r_p = 6578.0; // ~200 km altitude
        let delta = turning_angle(v_inf, r_p, MU_EARTH).unwrap();
        assert!(delta > 0.0 && delta < PI);
        // e = 1 + r_p * v_inf^2 / mu ≈ 1 + 6578*25/398600 ≈ 1.4126
        let expected_e = 1.0 + r_p * v_inf * v_inf / MU_EARTH;
        let expected_delta = 2.0 * (1.0 / expected_e).asin();
        assert!((delta - expected_delta).abs() < 1.0e-12);
    }

    #[test]
    fn unpowered_flyby_preserves_v_inf_magnitude() {
        let v_inf_in = [5.0, 3.0, 1.0];
        let v_mag_in = norm3(v_inf_in);
        let r_p = 6578.0;
        let beta = 0.5;
        let result = unpowered_flyby(v_inf_in, r_p, beta, MU_EARTH).unwrap();
        let v_mag_out = norm3(result.v_inf_out);
        assert!(
            (v_mag_out - v_mag_in).abs() < 1.0e-12,
            "v_inf magnitude changed: {v_mag_in} -> {v_mag_out}"
        );
    }

    #[test]
    fn unpowered_flyby_turning_angle_matches() {
        let v_inf_in = [5.0, 0.0, 0.0];
        let v_mag = 5.0;
        let r_p = 6578.0;
        let beta = 0.0;
        let result = unpowered_flyby(v_inf_in, r_p, beta, MU_EARTH).unwrap();
        let v_out = result.v_inf_out;
        let cos_angle = dot3(v_inf_in, v_out) / (v_mag * v_mag);
        let angle = cos_angle.clamp(-1.0, 1.0).acos();
        assert!(
            (angle - result.turning_angle).abs() < 1.0e-10,
            "angle between vectors ({angle}) doesn't match turning angle ({})",
            result.turning_angle
        );
    }

    #[test]
    fn bplane_roundtrip() {
        let v_inf = 5.0;
        let r_p = 7000.0;
        let beta = 0.7;
        let bp = bplane_from_rp_beta(v_inf, r_p, beta, MU_EARTH).unwrap();
        let (r_p_recovered, beta_recovered) =
            rp_beta_from_bplane(bp.b_t, bp.b_r, v_inf, MU_EARTH).unwrap();
        assert!(
            (r_p_recovered - r_p).abs() < 1.0e-8,
            "r_p roundtrip: {r_p} -> {r_p_recovered}"
        );
        assert!(
            (beta_recovered - beta).abs() < 1.0e-12,
            "beta roundtrip: {beta} -> {beta_recovered}"
        );
    }

    #[test]
    fn soi_radius_earth() {
        let a_earth = 149_597_870.7; // km
        let r_soi = soi_radius(a_earth, MU_EARTH, MU_SUN);
        // ~925,000 km
        assert!(r_soi > 800_000.0 && r_soi < 1_100_000.0);
    }

    #[test]
    fn soi_radius_jupiter() {
        let a_jupiter = 778_547_200.0; // km
        let r_soi = soi_radius(a_jupiter, MU_JUPITER, MU_SUN);
        // ~48 million km
        assert!(r_soi > 40_000_000.0 && r_soi < 60_000_000.0);
    }

    #[test]
    fn powered_flyby_zero_dv_matches_unpowered() {
        let v_inf_in = [5.0, 3.0, 1.0];
        let v_mag = norm3(v_inf_in);
        let r_p = 6578.0;
        let beta = 0.5;

        let unpowered = unpowered_flyby(v_inf_in, r_p, beta, MU_EARTH).unwrap();
        let powered = powered_flyby(v_inf_in, v_mag, r_p, beta, MU_EARTH).unwrap();

        assert!(
            powered.delta_v_periapsis < 1.0e-12,
            "delta-V should be zero: {}",
            powered.delta_v_periapsis
        );
        for i in 0..3 {
            assert!(
                (powered.v_inf_out[i] - unpowered.v_inf_out[i]).abs() < 1.0e-10,
                "outgoing v_inf mismatch at component {i}"
            );
        }
    }

    #[test]
    fn gtop_frame_uses_body_velocity_direction() {
        let v_inf_in = [5.0, 1.0, 0.25];
        let body_velocity = [0.0, 30.0, 4.0];
        let (ix, iy, iz) = gtop_flyby_frame(v_inf_in, body_velocity).unwrap();
        assert!((norm3(ix) - 1.0).abs() < 1.0e-12);
        assert!((norm3(iy) - 1.0).abs() < 1.0e-12);
        assert!((norm3(iz) - 1.0).abs() < 1.0e-12);
        assert!(dot3(ix, iy).abs() < 1.0e-12);
        assert!(dot3(ix, iz).abs() < 1.0e-12);
        assert!(dot3(iy, iz).abs() < 1.0e-12);
    }

    #[test]
    fn gtop_unpowered_flyby_preserves_vinf_magnitude() {
        let v_inf_in = [4.0, -2.0, 0.5];
        let body_velocity = [0.0, 29.0, 1.0];
        let v_mag_in = norm3(v_inf_in);
        let result = unpowered_flyby_gtop(v_inf_in, body_velocity, 6578.0, 0.3, MU_EARTH).unwrap();
        assert!((norm3(result.v_inf_out) - v_mag_in).abs() < 1.0e-12);
    }
}
