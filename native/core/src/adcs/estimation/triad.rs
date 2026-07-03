//! TRIAD deterministic two-vector attitude solution (M5, owned by m5-mekf).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`), single home
//! `math/numerics/quaternion.rs`.

use crate::{
    math::numerics::{
        math::{cross3, norm3, scale3},
        quaternion::{Quat, quat_from_dcm},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Minimum acceptable norm for an observation vector.
const MIN_VECTOR_NORM: f64 = 1.0e-12;

/// Minimum acceptable norm of the cross product of the (normalized)
/// observation pair; below this the observations are near-parallel and the
/// TRIAD frame is undefined.
const MIN_CROSS_NORM: f64 = 1.0e-9;

/// TRIAD attitude from two simultaneous vector observations: `v1_b`/`v2_b`
/// are the measured body-frame directions, `v1_i`/`v2_i` the matching
/// inertial reference directions (`v1` is the anchor). Returns the
/// body-to-inertial quaternion.
///
/// All four vectors are normalized internally (validation error when a norm
/// is below `1e-12` or non-finite). The classic triad `t1 = v1`,
/// `t2 = normalize(v1 x v2)`, `t3 = t1 x t2` is built in both frames
/// (validation error when the pair is degenerate: cross norm below `1e-9`,
/// i.e. near-parallel observations). With `M_b`/`M_i` the column matrices of
/// the body/inertial triads, `C_BI = M_i * M_b^T` (frozen convention
/// `v_I = C_BI v_B`), and the quaternion home validates orthonormality.
pub fn triad_attitude(
    v1_b: [f64; 3],
    v2_b: [f64; 3],
    v1_i: [f64; 3],
    v2_i: [f64; 3],
) -> LeibnizResult<Quat> {
    let t_b = triad_basis(v1_b, v2_b, "body")?;
    let t_i = triad_basis(v1_i, v2_i, "inertial")?;

    // C_BI = M_i * M_b^T with M_* the column matrices [t1, t2, t3]:
    // C_BI[r][c] = sum_k t_k_i[r] * t_k_b[c], which maps t_k_b -> t_k_i,
    // i.e. body -> inertial (frozen convention v_I = C_BI v_B).
    let mut c_bi = [[0.0_f64; 3]; 3];
    for (r, row) in c_bi.iter_mut().enumerate() {
        for (c, entry) in row.iter_mut().enumerate() {
            *entry = t_i[0][r] * t_b[0][c] + t_i[1][r] * t_b[1][c] + t_i[2][r] * t_b[2][c];
        }
    }
    quat_from_dcm(c_bi)
}

/// Orthonormal TRIAD basis `[t1, t2, t3]` from an anchor `v1` and a second
/// observation `v2` in one frame; `frame` labels validation errors.
fn triad_basis(v1: [f64; 3], v2: [f64; 3], frame: &str) -> LeibnizResult<[[f64; 3]; 3]> {
    let t1 = normalize_observation(v1, frame, "v1")?;
    let u2 = normalize_observation(v2, frame, "v2")?;

    let cross = cross3(t1, u2);
    let cross_norm = norm3(cross);
    if !cross_norm.is_finite() || cross_norm < MIN_CROSS_NORM {
        return Err(LeibnizError::validation(format!(
            "triad_attitude: {frame}-frame observation pair is degenerate \
             (|v1 x v2| = {cross_norm:e} < {MIN_CROSS_NORM:e}, near-parallel observations)"
        )));
    }
    let t2 = scale3(cross, 1.0 / cross_norm);
    let t3 = cross3(t1, t2);
    Ok([t1, t2, t3])
}

/// Normalize one observation vector, rejecting degenerate or non-finite
/// inputs with a validation error naming the frame and slot.
fn normalize_observation(v: [f64; 3], frame: &str, slot: &str) -> LeibnizResult<[f64; 3]> {
    let n = norm3(v);
    if !n.is_finite() || n < MIN_VECTOR_NORM {
        return Err(LeibnizError::validation(format!(
            "triad_attitude: {frame}-frame {slot} has degenerate norm {n:e} \
             (must be finite and at least {MIN_VECTOR_NORM:e})"
        )));
    }
    Ok(scale3(v, 1.0 / n))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::math::{
        numerics::{
            math::normalize3,
            quaternion::{quat_angle, quat_error, quat_from_axis_angle, quat_rotate_inv},
        },
        rng::SeededRng,
    };

    #[test]
    fn triad_recovers_exact_attitude_for_100_random_rotations() {
        let mut rng = SeededRng::substream(2026, "m5.triad.exact");
        // Two fixed non-parallel inertial reference directions.
        let v1_i = normalize3([0.6, -0.2, 0.75]).expect("reference normalizes");
        let v2_i = normalize3([-0.1, 0.9, 0.4]).expect("reference normalizes");

        for case in 0..100 {
            let axis = normalize3([rng.gaussian(), rng.gaussian(), rng.gaussian()])
                .expect("gaussian axis normalizes");
            let angle = rng.uniform_range(0.0, PI);
            let q_true = quat_from_axis_angle(axis, angle).expect("valid axis-angle");

            // Noise-free body observations under the frozen convention
            // v_B = C_BI(q)^T v_I.
            let v1_b = quat_rotate_inv(q_true, v1_i);
            let v2_b = quat_rotate_inv(q_true, v2_i);

            let q_triad = triad_attitude(v1_b, v2_b, v1_i, v2_i).expect("non-degenerate pair");
            let err_rad = quat_angle(quat_error(q_true, q_triad));
            assert!(
                err_rad < 1.0e-9,
                "case {case}: TRIAD error {err_rad:e} rad >= 1e-9 \
                 (axis {axis:?}, angle {angle})"
            );
        }
    }

    #[test]
    fn triad_rejects_degenerate_parallel_pair() {
        // Exactly parallel observations in both frames.
        let v = normalize3([0.3, 0.4, 0.5]).expect("normalizes");
        assert!(matches!(
            triad_attitude(v, v, v, v),
            Err(LeibnizError::Validation(_))
        ));

        // Near-parallel (cross norm below 1e-9) must also be rejected.
        let almost = normalize3([0.3 + 1.0e-13, 0.4, 0.5]).expect("normalizes");
        assert!(matches!(
            triad_attitude(v, almost, v, almost),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn triad_rejects_zero_and_non_finite_observations() {
        let v1 = [1.0, 0.0, 0.0];
        let v2 = [0.0, 1.0, 0.0];
        assert!(matches!(
            triad_attitude([0.0; 3], v2, v1, v2),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            triad_attitude(v1, v2, [f64::NAN, 0.0, 0.0], v2),
            Err(LeibnizError::Validation(_))
        ));
    }
}
