//! Closed-form ECLIPJ2000 ↔ J2000 (mean equator / mean equinox) rotation.
//!
//! Element-based custom bodies need this transform without a real SPICE
//! backend: Keplerian sources are native in ECLIPJ2000, TLE sources are
//! native in J2000 after the TEME reduction. Analytic / NullSpice backends
//! return identity for every `sxform`, which would silently leave a ~23.4°
//! obliquity error in the state. The mean obliquity at J2000 is constant, so
//! the rotation is exact for inertial frame pairs and needs no kernels.

use std::f64::consts::PI;

use crate::{
    math::numerics::math::{mul_mat3_vec3, rot_x, rotate_state},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const ARCSEC_TO_RAD: f64 = PI / (180.0 * 3600.0);

/// IAU-76 mean obliquity of the ecliptic at J2000 (arcseconds).
const MEAN_OBLIQUITY_J2000_ARCSEC: f64 = 84_381.448;

type Mat3 = [[f64; 3]; 3];

fn mean_obliquity_j2000() -> f64 {
    MEAN_OBLIQUITY_J2000_ARCSEC * ARCSEC_TO_RAD
}

/// Rotation matrix taking ECLIPJ2000 vector components to J2000 components.
pub fn eclipj2000_to_j2000_matrix() -> Mat3 {
    // Equatorial = R_x(+ε) · ecliptic (standard mean-obliquity reduction).
    rot_x(mean_obliquity_j2000())
}

/// Rotation matrix taking J2000 vector components to ECLIPJ2000 components.
pub fn j2000_to_eclipj2000_matrix() -> Mat3 {
    rot_x(-mean_obliquity_j2000())
}

fn normalize_inertial_frame(name: &str) -> Option<&'static str> {
    match name.trim().to_ascii_uppercase().as_str() {
        "ECLIPJ2000" => Some("ECLIPJ2000"),
        "J2000" | "ICRF" => Some("J2000"),
        _ => None,
    }
}

fn inertial_vector_transform(from: &str, to: &str) -> Option<Mat3> {
    let from = normalize_inertial_frame(from)?;
    let to = normalize_inertial_frame(to)?;
    match (from, to) {
        (from, to) if from == to => Some([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
        ("ECLIPJ2000", "J2000") => Some(eclipj2000_to_j2000_matrix()),
        ("J2000", "ECLIPJ2000") => Some(j2000_to_eclipj2000_matrix()),
        _ => None,
    }
}

/// Rotate a three-component vector between ECLIPJ2000 and J2000/ICRF.
///
/// This applies only the constant inertial-axis rotation: it is suitable for
/// free vectors such as angular velocity and acceleration, which have no
/// translational-origin component.
pub fn rotate_inertial_vector(from: &str, to: &str, vector: [f64; 3]) -> LeibnizResult<[f64; 3]> {
    let rotation = inertial_vector_transform(from, to).ok_or_else(|| {
        LeibnizError::validation(format!(
            "closed-form inertial rotation does not support {from} → {to}"
        ))
    })?;
    Ok(mul_mat3_vec3(rotation, vector))
}

/// Closed-form 6×6 state transform between ECLIPJ2000 and J2000/ICRF.
///
/// Returns `None` when the pair is not this constant inertial reduction so
/// callers can fall through to SPICE.
pub fn inertial_state_transform(from: &str, to: &str) -> Option<[[f64; 6]; 6]> {
    let r = inertial_vector_transform(from, to)?;
    let mut m = [[0.0; 6]; 6];
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = r[i][j];
            m[i + 3][j + 3] = r[i][j];
        }
    }
    Some(m)
}

/// Rotate a 6-component state between ECLIPJ2000 and J2000/ICRF without SPICE.
pub fn rotate_inertial_state(from: &str, to: &str, state: &[f64; 6]) -> LeibnizResult<[f64; 6]> {
    let r = inertial_vector_transform(from, to).ok_or_else(|| {
        LeibnizError::validation(format!(
            "closed-form inertial rotation does not support {from} → {to}"
        ))
    })?;
    Ok(rotate_state(r, state))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matrices_are_orthonormal_and_inverses() {
        let a = eclipj2000_to_j2000_matrix();
        let b = j2000_to_eclipj2000_matrix();
        for i in 0..3 {
            for j in 0..3 {
                let dot: f64 = (0..3).map(|k| a[k][i] * a[k][j]).sum();
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!((dot - expected).abs() < 1e-15);
                let prod: f64 = (0..3).map(|k| a[i][k] * b[k][j]).sum();
                assert!((prod - expected).abs() < 1e-15);
            }
        }
    }

    #[test]
    fn ecliptic_z_tilts_into_equatorial_yz() {
        // A pure ecliptic-Z unit vector should land at (0, -sin ε, cos ε) in J2000.
        let eps = mean_obliquity_j2000();
        let state = [0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
        let got = rotate_inertial_state("ECLIPJ2000", "J2000", &state).unwrap();
        assert!((got[0]).abs() < 1e-15);
        assert!((got[1] + eps.sin()).abs() < 1e-15);
        assert!((got[2] - eps.cos()).abs() < 1e-15);
    }

    #[test]
    fn round_trip_preserves_state() {
        let state = [1.0e5, -2.0e4, 3.0e4, 0.1, -0.2, 0.05];
        let mid = rotate_inertial_state("ECLIPJ2000", "J2000", &state).unwrap();
        let back = rotate_inertial_state("J2000", "ECLIPJ2000", &mid).unwrap();
        for i in 0..6 {
            assert!((back[i] - state[i]).abs() < 1e-9);
        }
    }

    #[test]
    fn free_vector_transform_matches_each_state_block() {
        let vector = [0.3, -0.4, 0.5];
        let state = [
            vector[0], vector[1], vector[2], vector[0], vector[1], vector[2],
        ];

        let transformed_vector = rotate_inertial_vector("J2000", "ECLIPJ2000", vector).unwrap();
        let transformed_state = rotate_inertial_state("J2000", "ECLIPJ2000", &state).unwrap();

        assert_eq!(transformed_vector, transformed_state[..3]);
        assert_eq!(transformed_vector, transformed_state[3..]);
    }

    #[test]
    fn icrf_aliases_j2000() {
        let state = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let a = rotate_inertial_state("ECLIPJ2000", "J2000", &state).unwrap();
        let b = rotate_inertial_state("ECLIPJ2000", "ICRF", &state).unwrap();
        assert_eq!(a, b);
    }
}
