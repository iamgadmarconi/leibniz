//! Canonical quaternion module — the single frozen convention home for the
//! ADCS/RPO program.
//!
//! # Frozen convention
//!
//! - Scalar-first Hamilton quaternion `q = [qw, qx, qy, qz]`.
//! - `q` represents the BODY -> INERTIAL rotation: `v_I = C_BI(q) * v_B`.
//! - Kinematics: `q̇ = ½ q ⊗ (0, ω_B)` with `ω_B` the body angular rate in
//!   rad/s.
//! - Units: rad, rad/s.
//!
//! Every quaternion in the ADCS/RPO code base MUST use this module and this
//! convention; do not introduce parallel quaternion types or alternate sign /
//! ordering conventions.
//!
//! # Implementation notes
//!
//! - No `nalgebra` in the implementation: this is hot-path code operating on
//!   plain `[f64; N]` arrays. `nalgebra` is used only as the test oracle.
//! - No `serde`, no PyO3 — this is core domain code.

use crate::{
    math::numerics::math::{mul_mat3_vec3, norm3, normalize3, scale3, transpose_mul_mat3_vec3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Scalar-first Hamilton quaternion `[qw, qx, qy, qz]`, body-to-inertial.
pub type Quat = [f64; 4];

/// Identity quaternion (no rotation).
pub const QUAT_IDENTITY: Quat = [1.0, 0.0, 0.0, 0.0];

/// Hamilton product `a ⊗ b` (scalar-first).
///
/// Composition rule under the frozen convention: if `a` rotates frame F1 -> F0
/// and `b` rotates F2 -> F1, then `a ⊗ b` rotates F2 -> F0.
#[inline]
pub fn quat_mul(a: Quat, b: Quat) -> Quat {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

/// Conjugate `q* = [qw, -qx, -qy, -qz]` (inverse for unit quaternions).
#[inline]
pub fn quat_conj(q: Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

/// Euclidean 4-norm of the quaternion.
#[inline]
pub fn quat_norm(q: Quat) -> f64 {
    (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt()
}

/// Normalize to unit length; `None` if the norm is `<= 1e-15` or non-finite
/// (mirrors [`crate::math::numerics::math::normalize3`]).
#[inline]
pub fn quat_normalize(q: Quat) -> Option<Quat> {
    let mag = quat_norm(q);
    if mag <= 1.0e-15 || !mag.is_finite() {
        None
    } else {
        let inv = 1.0 / mag;
        Some([q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv])
    }
}

/// Canonical sign form: negate all components if `qw < 0` so that the scalar
/// part is non-negative (`q` and `-q` encode the same rotation).
#[inline]
pub fn quat_canonicalize(q: Quat) -> Quat {
    if q[0] < 0.0 {
        [-q[0], -q[1], -q[2], -q[3]]
    } else {
        q
    }
}

/// Direction cosine matrix `C_BI(q)` such that `v_I = C_BI(q) * v_B`, for
/// unit `q`.
///
/// The columns of `C_BI` are the body axes expressed in the inertial frame.
#[inline]
pub fn quat_to_dcm(q: Quat) -> [[f64; 3]; 3] {
    let [w, x, y, z] = q;
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

/// Determinant of a 3x3 matrix (row-major 2D array).
#[inline]
fn det3(c: &[[f64; 3]; 3]) -> f64 {
    c[0][0] * (c[1][1] * c[2][2] - c[1][2] * c[2][1])
        - c[0][1] * (c[1][0] * c[2][2] - c[1][2] * c[2][0])
        + c[0][2] * (c[1][0] * c[2][1] - c[1][1] * c[2][0])
}

/// Tolerance for the proper-rotation validation in [`quat_from_dcm`].
const DCM_VALIDATION_TOL: f64 = 1.0e-9;

/// Quaternion from a body-to-inertial direction cosine matrix `C_BI`.
///
/// Uses Shepperd's method (branch on the largest of the trace and the three
/// diagonal elements) for numerical stability across all rotation angles.
///
/// The input must be a proper rotation: orthonormal within `1e-9`
/// (`C·Cᵀ = I`) and `det(C) = +1` within `1e-9`; otherwise a validation
/// error is returned. The result is canonicalized (`qw >= 0`) and normalized.
pub fn quat_from_dcm(c: [[f64; 3]; 3]) -> LeibnizResult<Quat> {
    // Finiteness must be checked explicitly: comparisons against NaN are
    // always false, so NaN entries would otherwise slip through the
    // orthonormality tolerance checks below.
    for row in &c {
        for &entry in row {
            if !entry.is_finite() {
                return Err(LeibnizError::validation(
                    "quat_from_dcm: matrix contains non-finite entries",
                ));
            }
        }
    }
    // Orthonormality: C·Cᵀ = I within tolerance.
    for i in 0..3 {
        for j in 0..3 {
            let gram = c[i][0] * c[j][0] + c[i][1] * c[j][1] + c[i][2] * c[j][2];
            let expected = if i == j { 1.0 } else { 0.0 };
            if (gram - expected).abs() > DCM_VALIDATION_TOL {
                return Err(LeibnizError::validation(format!(
                    "quat_from_dcm: matrix is not orthonormal \
                     (|(C*C^T)[{i}][{j}] - {expected}| = {:e} > {DCM_VALIDATION_TOL:e})",
                    (gram - expected).abs(),
                )));
            }
        }
    }
    // Proper rotation: det(C) = +1 within tolerance (rejects reflections).
    let det = det3(&c);
    if (det - 1.0).abs() > DCM_VALIDATION_TOL {
        return Err(LeibnizError::validation(format!(
            "quat_from_dcm: matrix is not a proper rotation \
             (det = {det}, expected +1 within {DCM_VALIDATION_TOL:e})",
        )));
    }

    // Shepperd's method: branch on the largest of (trace, c00, c11, c22) so
    // the divisor 4*max(|w|,|x|,|y|,|z|) is always well away from zero.
    let trace = c[0][0] + c[1][1] + c[2][2];
    let q = if trace >= c[0][0] && trace >= c[1][1] && trace >= c[2][2] {
        let s = (1.0 + trace).sqrt(); // s = 2*|w|
        let inv = 0.5 / s;
        [
            0.5 * s,
            (c[2][1] - c[1][2]) * inv,
            (c[0][2] - c[2][0]) * inv,
            (c[1][0] - c[0][1]) * inv,
        ]
    } else if c[0][0] >= c[1][1] && c[0][0] >= c[2][2] {
        let s = (1.0 + c[0][0] - c[1][1] - c[2][2]).sqrt(); // s = 2*|x|
        let inv = 0.5 / s;
        [
            (c[2][1] - c[1][2]) * inv,
            0.5 * s,
            (c[0][1] + c[1][0]) * inv,
            (c[0][2] + c[2][0]) * inv,
        ]
    } else if c[1][1] >= c[2][2] {
        let s = (1.0 - c[0][0] + c[1][1] - c[2][2]).sqrt(); // s = 2*|y|
        let inv = 0.5 / s;
        [
            (c[0][2] - c[2][0]) * inv,
            (c[0][1] + c[1][0]) * inv,
            0.5 * s,
            (c[1][2] + c[2][1]) * inv,
        ]
    } else {
        let s = (1.0 - c[0][0] - c[1][1] + c[2][2]).sqrt(); // s = 2*|z|
        let inv = 0.5 / s;
        [
            (c[1][0] - c[0][1]) * inv,
            (c[0][2] + c[2][0]) * inv,
            (c[1][2] + c[2][1]) * inv,
            0.5 * s,
        ]
    };

    quat_normalize(quat_canonicalize(q)).ok_or_else(|| {
        LeibnizError::validation("quat_from_dcm: extracted quaternion is degenerate")
    })
}

/// Rotate a body-frame vector into the inertial frame: `v_I = C_BI(q) v_B`.
#[inline]
pub fn quat_rotate(q: Quat, v_b: [f64; 3]) -> [f64; 3] {
    mul_mat3_vec3(quat_to_dcm(q), v_b)
}

/// Rotate an inertial-frame vector into the body frame: `v_B = C_BI(q)ᵀ v_I`.
#[inline]
pub fn quat_rotate_inv(q: Quat, v_i: [f64; 3]) -> [f64; 3] {
    transpose_mul_mat3_vec3(&quat_to_dcm(q), v_i)
}

/// Quaternion kinematics `q̇ = ½ q ⊗ (0, ω_B)`, with `omega_b` the body
/// angular rate in rad/s.
///
/// Does NOT normalize; integrators are responsible for renormalizing the
/// propagated quaternion as needed.
#[inline]
pub fn quat_kinematics(q: Quat, omega_b: [f64; 3]) -> Quat {
    let qd = quat_mul(q, [0.0, omega_b[0], omega_b[1], omega_b[2]]);
    [0.5 * qd[0], 0.5 * qd[1], 0.5 * qd[2], 0.5 * qd[3]]
}

/// Quaternion from a rotation axis and an angle in rad:
/// `q = [cos(a/2), sin(a/2) * axis_unit]`.
///
/// The axis is normalized internally; a zero or non-finite axis, or a
/// non-finite angle, yields a validation error.
pub fn quat_from_axis_angle(axis: [f64; 3], angle_rad: f64) -> LeibnizResult<Quat> {
    if !angle_rad.is_finite() {
        return Err(LeibnizError::validation(
            "quat_from_axis_angle: angle must be finite",
        ));
    }
    let unit = normalize3(axis).ok_or_else(|| {
        LeibnizError::validation("quat_from_axis_angle: axis must be a non-zero finite vector")
    })?;
    let half = 0.5 * angle_rad;
    let (sin_half, cos_half) = half.sin_cos();
    let v = scale3(unit, sin_half);
    Ok([cos_half, v[0], v[1], v[2]])
}

/// Attitude error quaternion `dq = q_ref⁻¹ ⊗ q = quat_conj(q_ref) ⊗ q`,
/// canonicalized (`qw >= 0`).
///
/// `dq` is the rotation from the reference body frame to the actual body
/// frame, expressed in the reference body frame. This is the
/// `dq = q_cmd⁻¹ ⊗ q_true` used by pointing metrics and (later) the MEKF.
#[inline]
pub fn quat_error(q_ref: Quat, q: Quat) -> Quat {
    quat_canonicalize(quat_mul(quat_conj(q_ref), q))
}

/// Rotation angle of the quaternion in `[0, π]` rad.
///
/// Computed as `2 * atan2(||[qx,qy,qz]||, |qw|)`, which is robust near the
/// identity (unlike an `acos`-based formula) and insensitive to the sign
/// convention and to small deviations from unit norm.
#[inline]
pub fn quat_angle(q: Quat) -> f64 {
    2.0 * norm3([q[1], q[2], q[3]]).atan2(q[0].abs())
}

/// Rotation vector `φ = θ * axis` (rad) of the canonicalized quaternion,
/// with `||φ|| == quat_angle(q)`.
///
/// When `sin(θ/2) = ||[qx,qy,qz]|| < 1e-12` the small-angle form `2 * vec`
/// is returned (for the canonicalized vector part `vec`).
#[inline]
pub fn quat_rotation_vector(q: Quat) -> [f64; 3] {
    let qc = quat_canonicalize(q);
    let vec = [qc[1], qc[2], qc[3]];
    let sin_half = norm3(vec);
    if sin_half < 1.0e-12 {
        scale3(vec, 2.0)
    } else {
        scale3(vec, quat_angle(qc) / sin_half)
    }
}

/// Dot-product threshold above which [`quat_slerp`] switches to the
/// normalized-linear (nlerp) branch: `sin(θ)` is ill-conditioned for
/// near-identical endpoints.
const SLERP_NLERP_DOT_THRESHOLD: f64 = 1.0 - 1.0e-12;

/// Spherical linear interpolation between two unit quaternions along the
/// shortest great-circle arc, `u ∈ [0, 1]`.
///
/// Inputs are assumed unit within the callers' tolerance (`1e-9`) and are
/// NOT re-normalized. Returns `None` when any component of `q0`/`q1` or `u`
/// is non-finite, or when `u` lies outside the closed interval `[0, 1]`.
///
/// Shortest path: when `dot4(q0, q1) < 0` every component of `q1` is
/// negated before interpolating (`q` and `-q` encode the same rotation).
/// SIGN NON-CONTRACT: in that case the endpoint at `u = 1` is returned
/// with flipped sign relative to the `q1` argument — callers must not
/// rely on the sign of the result, only on the rotation it encodes.
///
/// BIT-EXACT ENDPOINT PROPERTY (frozen): on the slerp branch the
/// interpolation weights are `sin((1-u)θ)/sin(θ)` and `sin(uθ)/sin(θ)`,
/// and the result is returned WITHOUT re-normalization, so `u = 0`
/// returns `q0` bit-exactly and `u = 1` returns the (sign-adjusted) `q1`
/// bit-exactly (IEEE: `sin(θ)/sin(θ)` is exactly `1.0` and
/// `sin(0)/sin(θ)` is exactly `0.0`). The telemetry attitude-source
/// node-hit contract builds on this property.
///
/// Near-identical endpoints (`dot > 1 - 1e-12` after the sign flip and a
/// clamp of the dot into `[-1, 1]`) fall back to componentwise
/// `(1-u)·q0 + u·q1` followed by [`quat_normalize`] (`None` if the
/// normalization fails).
pub fn quat_slerp(q0: Quat, q1: Quat, u: f64) -> Option<Quat> {
    if !u.is_finite()
        || !(0.0..=1.0).contains(&u)
        || q0.iter().any(|c| !c.is_finite())
        || q1.iter().any(|c| !c.is_finite())
    {
        return None;
    }

    // Shortest path: flip the sign of q1 (same rotation) when the 4-dot is
    // negative, so the interpolated arc never exceeds 90° in quaternion
    // space (180° in rotation space).
    let mut d = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
    let mut q1 = q1;
    if d < 0.0 {
        q1 = [-q1[0], -q1[1], -q1[2], -q1[3]];
        d = -d;
    }
    let d = d.clamp(-1.0, 1.0);

    if d > SLERP_NLERP_DOT_THRESHOLD {
        // Near-identical endpoints: nlerp is exact to within the arc's own
        // curvature (< 1e-12 here) and avoids the 0/0 of the slerp weights.
        let w0 = 1.0 - u;
        return quat_normalize([
            w0 * q0[0] + u * q1[0],
            w0 * q0[1] + u * q1[1],
            w0 * q0[2] + u * q1[2],
            w0 * q0[3] + u * q1[3],
        ]);
    }

    let theta = d.acos();
    let sin_theta = theta.sin();
    let w0 = ((1.0 - u) * theta).sin() / sin_theta;
    let w1 = (u * theta).sin() / sin_theta;
    Some([
        w0 * q0[0] + w1 * q1[0],
        w0 * q0[1] + w1 * q1[1],
        w0 * q0[2] + w1 * q1[2],
        w0 * q0[3] + w1 * q1[3],
    ])
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use nalgebra::{Quaternion, UnitQuaternion};

    use super::*;

    // -----------------------------------------------------------------------
    // Test helpers
    // -----------------------------------------------------------------------

    /// Fixed (hardcoded, non-random) raw quaternions, normalized before use.
    /// Includes near-identity and near-180° cases.
    const FIXED_RAW: [[f64; 4]; 16] = [
        [1.0, 0.0, 0.0, 0.0],            // identity
        [1.0, 1.0e-8, -2.0e-8, 5.0e-9],  // near identity
        [-1.0, 2.0e-9, 1.0e-9, -3.0e-9], // near identity, negative w
        [1.0e-9, 1.0, 0.0, 0.0],         // near 180° about x
        [1.0e-9, 0.0, 1.0, 0.0],         // near 180° about y
        [1.0e-9, 0.0, 0.0, 1.0],         // near 180° about z
        [-1.0e-10, 0.6, -0.48, 0.64],    // near 180°, mixed axis
        [0.5, 0.5, 0.5, 0.5],
        [0.5, -0.5, 0.5, -0.5],
        [0.9238795325112867, 0.0, 0.3826834323650898, 0.0], // 45° about y
        [0.30901699437494745, 0.9510565162951535, 0.0, 0.0],
        [0.2, -0.4, 0.8, -0.4],
        [-0.7, 0.3, -0.5, 0.4],
        [0.1, 0.2, 0.3, 0.9],
        [0.8, -0.1, 0.55, -0.2],
        [0.36, 0.48, -0.64, 0.12],
    ];

    fn fixed_quats() -> Vec<Quat> {
        FIXED_RAW
            .iter()
            .map(|&raw| quat_normalize(raw).expect("fixed quat normalizes"))
            .collect()
    }

    /// Fixed quaternion pairs for binary-operation tests (>= 20 pairs).
    /// Near-180° quaternions are paired with generic partners so the product
    /// scalar part stays away from the ±0 canonicalization boundary.
    fn fixed_pairs() -> Vec<(Quat, Quat)> {
        let qs = fixed_quats();
        let mut pairs = Vec::new();
        for i in 0..qs.len() {
            for &j in &[7usize, 12, 13] {
                if i != j {
                    pairs.push((qs[i], qs[j]));
                }
            }
        }
        assert!(pairs.len() >= 20);
        pairs
    }

    fn to_na(q: Quat) -> UnitQuaternion<f64> {
        // nalgebra's Quaternion::new takes (w, x, y, z) but stores [x,y,z,w].
        UnitQuaternion::from_quaternion(Quaternion::new(q[0], q[1], q[2], q[3]))
    }

    fn from_na(uq: UnitQuaternion<f64>) -> Quat {
        let coords = uq.into_inner().coords; // stored [x, y, z, w]
        [coords[3], coords[0], coords[1], coords[2]]
    }

    fn assert_quat_close(actual: Quat, expected: Quat, tol: f64, label: &str) {
        for k in 0..4 {
            assert!(
                (actual[k] - expected[k]).abs() <= tol,
                "{label}: component {k} differs: actual {actual:?}, expected \
                 {expected:?}, |err| = {:e} > {tol:e}",
                (actual[k] - expected[k]).abs(),
            );
        }
    }

    fn assert_vec3_close(actual: [f64; 3], expected: [f64; 3], tol: f64, label: &str) {
        for k in 0..3 {
            assert!(
                (actual[k] - expected[k]).abs() <= tol,
                "{label}: component {k} differs: actual {actual:?}, expected \
                 {expected:?}, |err| = {:e} > {tol:e}",
                (actual[k] - expected[k]).abs(),
            );
        }
    }

    fn dot4(a: Quat, b: Quat) -> f64 {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
    }

    fn add4(a: Quat, b: Quat) -> Quat {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]]
    }

    fn scale4(q: Quat, s: f64) -> Quat {
        [q[0] * s, q[1] * s, q[2] * s, q[3] * s]
    }

    // -----------------------------------------------------------------------
    // 1. quat_mul vs nalgebra oracle
    // -----------------------------------------------------------------------

    #[test]
    fn quat_mul_matches_nalgebra_product_for_fixed_pairs() {
        for (i, (a, b)) in fixed_pairs().into_iter().enumerate() {
            let ours = quat_canonicalize(quat_mul(a, b));
            let oracle = quat_canonicalize(from_na(to_na(a) * to_na(b)));
            assert_quat_close(ours, oracle, 1.0e-14, &format!("pair {i}"));
        }
    }

    // -----------------------------------------------------------------------
    // 2. Algebraic identities
    // -----------------------------------------------------------------------

    #[test]
    fn quat_mul_conjugate_yields_identity() {
        for (i, q) in fixed_quats().into_iter().enumerate() {
            let prod = quat_normalize(quat_mul(q, quat_conj(q))).expect("q * q_conj normalizes");
            assert_quat_close(
                quat_canonicalize(prod),
                QUAT_IDENTITY,
                1.0e-14,
                &format!("q * conj(q), fixed quat {i}"),
            );
        }
    }

    #[test]
    fn quat_mul_with_identity_is_identity_map() {
        for (i, q) in fixed_quats().into_iter().enumerate() {
            assert_quat_close(
                quat_mul(QUAT_IDENTITY, q),
                q,
                0.0,
                &format!("identity * q, fixed quat {i}"),
            );
            assert_quat_close(
                quat_mul(q, QUAT_IDENTITY),
                q,
                0.0,
                &format!("q * identity, fixed quat {i}"),
            );
        }
    }

    #[test]
    fn quat_mul_is_associative() {
        let qs = fixed_quats();
        let triples: [(usize, usize, usize); 6] = [
            (1, 7, 12),
            (3, 8, 13),
            (4, 9, 14),
            (5, 10, 15),
            (6, 11, 7),
            (2, 13, 9),
        ];
        for &(i, j, k) in &triples {
            let left = quat_mul(quat_mul(qs[i], qs[j]), qs[k]);
            let right = quat_mul(qs[i], quat_mul(qs[j], qs[k]));
            assert_quat_close(
                left,
                right,
                1.0e-14,
                &format!("associativity ({i},{j},{k})"),
            );
        }
    }

    // -----------------------------------------------------------------------
    // 3. quat_to_dcm vs nalgebra + orthonormality
    // -----------------------------------------------------------------------

    #[test]
    fn quat_to_dcm_matches_nalgebra_rotation_matrix() {
        for (i, q) in fixed_quats().into_iter().enumerate() {
            let ours = quat_to_dcm(q);
            let oracle = to_na(q).to_rotation_matrix();
            for (r, row) in ours.iter().enumerate() {
                for (c, &ours_rc) in row.iter().enumerate() {
                    let err = (ours_rc - oracle.matrix()[(r, c)]).abs();
                    assert!(
                        err <= 1.0e-14,
                        "fixed quat {i}: DCM[{r}][{c}] differs from nalgebra \
                         by {err:e}",
                    );
                }
            }
        }
    }

    #[test]
    fn quat_to_dcm_produces_orthonormal_matrix_with_unit_determinant() {
        for (i, q) in fixed_quats().into_iter().enumerate() {
            let c = quat_to_dcm(q);
            for r in 0..3 {
                for s in 0..3 {
                    let gram = c[r][0] * c[s][0] + c[r][1] * c[s][1] + c[r][2] * c[s][2];
                    let expected = if r == s { 1.0 } else { 0.0 };
                    assert!(
                        (gram - expected).abs() <= 1.0e-14,
                        "fixed quat {i}: (C*C^T)[{r}][{s}] = {gram} not \
                         {expected} within 1e-14",
                    );
                }
            }
            let det = det3(&c);
            assert!(
                (det - 1.0).abs() <= 1.0e-14,
                "fixed quat {i}: det = {det} not 1 within 1e-14",
            );
        }
    }

    // -----------------------------------------------------------------------
    // 4. quat_from_dcm roundtrip (incl. Shepperd branch stress)
    // -----------------------------------------------------------------------

    #[test]
    fn quat_from_dcm_roundtrips_fixed_set_and_branch_stress_cases() {
        let deg = PI / 180.0;
        let mut cases = fixed_quats();
        // Branch-stress cases: 179.9° about each principal axis + identity.
        for axis in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
            cases.push(quat_from_axis_angle(axis, 179.9 * deg).unwrap());
        }
        cases.push(QUAT_IDENTITY);

        for (i, q) in cases.into_iter().enumerate() {
            let q_rt = quat_from_dcm(quat_to_dcm(q)).expect("valid rotation");
            let angle_err = quat_angle(quat_error(q, q_rt));
            assert!(
                angle_err <= 1.0e-14,
                "case {i}: roundtrip error angle {angle_err:e} rad > 1e-14",
            );
        }
    }

    // -----------------------------------------------------------------------
    // 5. FROZEN CONVENTION cross-team sign contract
    // -----------------------------------------------------------------------

    #[test]
    fn quat_body_to_inertial_convention_rotates_x_to_y() {
        // +90° about body +z maps body +x onto inertial +y under the frozen
        // body-to-inertial convention v_I = C_BI(q) v_B.
        let q = quat_from_axis_angle([0.0, 0.0, 1.0], PI / 2.0).unwrap();
        let v_i = quat_rotate(q, [1.0, 0.0, 0.0]);
        assert_vec3_close(v_i, [0.0, 1.0, 0.0], 1.0e-15, "quat_rotate x->y");
        let v_b = quat_rotate_inv(q, v_i);
        assert_vec3_close(v_b, [1.0, 0.0, 0.0], 1.0e-15, "quat_rotate_inv y->x");
    }

    // -----------------------------------------------------------------------
    // 6. quat_rotate consistency with the DCM and inverse roundtrip
    // -----------------------------------------------------------------------

    #[test]
    fn quat_rotate_matches_dcm_and_inverse_roundtrips() {
        let vectors = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.3, -1.2, 2.5],
            [-7.0, 0.02, 4.5],
        ];
        for (i, q) in fixed_quats().into_iter().enumerate() {
            let c = quat_to_dcm(q);
            for (j, &v) in vectors.iter().enumerate() {
                let rotated = quat_rotate(q, v);
                assert_vec3_close(
                    rotated,
                    mul_mat3_vec3(c, v),
                    1.0e-14,
                    &format!("quat {i} vector {j}: rotate vs DCM"),
                );
                assert_vec3_close(
                    quat_rotate_inv(q, rotated),
                    v,
                    1.0e-14,
                    &format!("quat {i} vector {j}: rotate/rotate_inv roundtrip"),
                );
            }
        }
    }

    // -----------------------------------------------------------------------
    // 7. Kinematics
    // -----------------------------------------------------------------------

    #[test]
    fn quat_kinematics_at_identity_is_half_omega() {
        let w = 0.37;
        assert_eq!(
            quat_kinematics(QUAT_IDENTITY, [w, 0.0, 0.0]),
            [0.0, w / 2.0, 0.0, 0.0],
        );
    }

    #[test]
    fn quat_kinematics_preserves_norm_to_first_order() {
        let omega = [0.3, -0.2, 0.7];
        for (i, q) in fixed_quats().into_iter().enumerate() {
            let qd = quat_kinematics(q, omega);
            let drift = dot4(q, qd).abs();
            assert!(
                drift <= 1.0e-15,
                "fixed quat {i}: |q . q_dot| = {drift:e} > 1e-15",
            );
        }
    }

    fn rk4_step(q: Quat, omega: [f64; 3], h: f64) -> Quat {
        let k1 = quat_kinematics(q, omega);
        let k2 = quat_kinematics(add4(q, scale4(k1, 0.5 * h)), omega);
        let k3 = quat_kinematics(add4(q, scale4(k2, 0.5 * h)), omega);
        let k4 = quat_kinematics(add4(q, scale4(k3, h)), omega);
        let incr = add4(add4(k1, scale4(k2, 2.0)), add4(scale4(k3, 2.0), k4));
        add4(q, scale4(incr, h / 6.0))
    }

    #[test]
    fn quat_kinematics_rk4_propagation_matches_closed_form_z_spin() {
        let omega_z = 0.3; // rad/s
        let t_final = 5.0; // s -> total angle 1.5 rad
        let steps = 100;
        let h = t_final / steps as f64;
        let omega = [0.0, 0.0, omega_z];

        let mut q = QUAT_IDENTITY;
        for _ in 0..steps {
            q = rk4_step(q, omega, h);
        }
        let q = quat_normalize(q).expect("propagated quat normalizes");

        let closed = quat_from_axis_angle([0.0, 0.0, 1.0], omega_z * t_final).unwrap();
        let angle_err = quat_angle(quat_error(closed, q));
        assert!(
            angle_err <= 1.0e-9,
            "RK4 vs closed form error angle {angle_err:e} rad > 1e-9",
        );
    }

    /// FROZEN CONVENTION guard: `q̇ = ½ q ⊗ (0, ω_B)` — BODY rate, RIGHT
    /// multiplication. Checked for generic (non-identity) attitudes where the
    /// alternative convention `q̇ = ½ (0, ω) ⊗ q` (inertial rate, left
    /// multiplication) produces different values, so an accidental flip of
    /// the multiplication order cannot pass unnoticed.
    #[test]
    fn quat_kinematics_matches_body_rate_right_multiplication_oracle() {
        let omega = [0.2, -0.4, 0.7];
        for (i, q) in fixed_quats().into_iter().enumerate() {
            // Oracle: ½ q ⊗ (0, ω) via nalgebra's Hamilton product with the
            // right-multiplication order written out explicitly.
            let na_q = Quaternion::new(q[0], q[1], q[2], q[3]);
            let na_w = Quaternion::new(0.0, omega[0], omega[1], omega[2]);
            let prod = na_q * na_w; // coords stored [x, y, z, w]
            let expected = [
                0.5 * prod.coords[3],
                0.5 * prod.coords[0],
                0.5 * prod.coords[1],
                0.5 * prod.coords[2],
            ];
            assert_quat_close(
                quat_kinematics(q, omega),
                expected,
                1.0e-14,
                &format!("kinematics right-mul oracle, fixed quat {i}"),
            );
        }

        // Guard that this test discriminates the convention: for a generic
        // attitude the flipped (inertial-rate, left-multiplication) order
        // must disagree by a macroscopic amount.
        let q = quat_from_axis_angle([1.0, 0.0, 0.0], 0.8).unwrap();
        let omega = [0.0, 0.0, 0.5];
        let ours = quat_kinematics(q, omega);
        let flipped = scale4(quat_mul([0.0, omega[0], omega[1], omega[2]], q), 0.5);
        let max_diff = (0..4)
            .map(|k| (ours[k] - flipped[k]).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_diff > 1.0e-2,
            "flipped-order kinematics must differ for a generic attitude \
             (max component diff {max_diff:e})",
        );
    }

    /// FROZEN CONVENTION guard: RK4 propagation from a NON-identity attitude
    /// with a body rate not parallel to the initial rotation axis. For a
    /// constant body rate the closed form is `q(t) = q0 ⊗ [cos(‖ω‖t/2),
    /// sin(‖ω‖t/2) ω̂]` (right multiplication). Under the flipped convention
    /// `q̇ = ½ (0, ω) ⊗ q` the solution is the LEFT product, which diverges
    /// from this closed form (the test asserts the two are macroscopically
    /// separated), so a rate-frame/multiplication-order flip fails here.
    #[test]
    fn quat_kinematics_rk4_propagation_from_generic_attitude_matches_closed_form() {
        let q0 = quat_from_axis_angle([1.0, 0.0, 0.0], 0.8).unwrap();
        let omega = [0.1, -0.2, 0.3]; // rad/s, not parallel to the x axis
        let t_final = 5.0;
        let steps = 200;
        let h = t_final / steps as f64;

        let mut q = q0;
        for _ in 0..steps {
            q = rk4_step(q, omega, h);
        }
        let q = quat_normalize(q).expect("propagated quat normalizes");

        let omega_norm = norm3(omega);
        let spin = quat_from_axis_angle(omega, omega_norm * t_final).unwrap();
        let closed = quat_mul(q0, spin); // body rate -> right multiplication
        let angle_err = quat_angle(quat_error(closed, q));
        assert!(
            angle_err <= 1.0e-9,
            "RK4 vs closed form error angle {angle_err:e} rad > 1e-9",
        );

        // The flipped-convention solution exp ⊗ q0 must be far away, proving
        // this propagation test discriminates the multiplication order.
        let flipped_closed = quat_mul(spin, q0);
        let separation = quat_angle(quat_error(flipped_closed, closed));
        assert!(
            separation > 0.1,
            "closed forms of the two conventions must be separated \
             (got {separation:e} rad); the test case is not discriminating",
        );
    }

    // -----------------------------------------------------------------------
    // 8. quat_angle / quat_rotation_vector
    // -----------------------------------------------------------------------

    #[test]
    fn quat_angle_and_rotation_vector_recover_axis_angle_inputs() {
        let axes = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [2.0, -1.0, 2.0], // normalized internally to [2/3, -1/3, 2/3]
        ];
        let angles = [1.0e-9, 0.1, PI - 1.0e-6];
        for (i, &axis) in axes.iter().enumerate() {
            let unit = normalize3(axis).unwrap();
            for (j, &theta) in angles.iter().enumerate() {
                let q = quat_from_axis_angle(axis, theta).unwrap();
                let angle = quat_angle(q);
                assert!(
                    (angle - theta).abs() <= 1.0e-14,
                    "axis {i} angle {j}: quat_angle = {angle} vs theta = \
                     {theta}, |err| = {:e}",
                    (angle - theta).abs(),
                );
                assert_vec3_close(
                    quat_rotation_vector(q),
                    scale3(unit, theta),
                    1.0e-13,
                    &format!("axis {i} angle {j}: rotation vector"),
                );
            }
        }
    }

    #[test]
    fn quat_rotation_vector_small_angle_branch_matches_quat_angle() {
        // sin(theta/2) < 1e-12 exercises the small-angle 2*vec branch.
        let q = [1.0, 1.0e-13, 0.0, 0.0];
        let phi = quat_rotation_vector(q);
        assert_vec3_close(phi, [2.0e-13, 0.0, 0.0], 1.0e-27, "small-angle phi");
        assert!(
            (norm3(phi) - quat_angle(q)).abs() <= 1.0e-27,
            "||phi|| must equal quat_angle(q) in the small-angle branch",
        );

        // Exactly zero rotation.
        assert_eq!(quat_rotation_vector(QUAT_IDENTITY), [0.0, 0.0, 0.0]);
    }

    // -----------------------------------------------------------------------
    // 9. Validation / degenerate inputs
    // -----------------------------------------------------------------------

    #[test]
    fn quat_from_dcm_rejects_non_orthonormal_and_improper_matrices() {
        let scaled_identity = [[1.1, 0.0, 0.0], [0.0, 1.1, 0.0], [0.0, 0.0, 1.1]];
        assert!(matches!(
            quat_from_dcm(scaled_identity),
            Err(LeibnizError::Validation(_)),
        ));

        // Reflection: orthonormal but det = -1.
        let reflection = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];
        assert!(matches!(
            quat_from_dcm(reflection),
            Err(LeibnizError::Validation(_)),
        ));

        // Non-finite entries must be rejected too.
        let nan_matrix = [[f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(matches!(
            quat_from_dcm(nan_matrix),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn quat_normalize_rejects_zero_and_non_finite_inputs() {
        assert_eq!(quat_normalize([0.0, 0.0, 0.0, 0.0]), None);
        assert_eq!(quat_normalize([1.0e-16, 0.0, 0.0, 0.0]), None);
        assert_eq!(quat_normalize([f64::NAN, 0.0, 0.0, 0.0]), None);
        assert_eq!(quat_normalize([f64::INFINITY, 0.0, 0.0, 0.0]), None);
    }

    #[test]
    fn quat_from_axis_angle_rejects_degenerate_inputs() {
        assert!(matches!(
            quat_from_axis_angle([0.0, 0.0, 0.0], 0.1),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            quat_from_axis_angle([f64::NAN, 0.0, 0.0], 0.1),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            quat_from_axis_angle([0.0, 0.0, 1.0], f64::NAN),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn quat_canonicalize_flips_negative_scalar_part() {
        assert_eq!(
            quat_canonicalize([-0.5, 0.5, -0.5, 0.5]),
            [0.5, -0.5, 0.5, -0.5],
        );
        assert_eq!(
            quat_canonicalize([0.5, -0.5, 0.5, -0.5]),
            [0.5, -0.5, 0.5, -0.5,]
        );
    }

    // -----------------------------------------------------------------------
    // 10. quat_slerp (C9)
    // -----------------------------------------------------------------------

    fn assert_quat_bits_equal(actual: Quat, expected: Quat, label: &str) {
        for k in 0..4 {
            assert_eq!(
                actual[k].to_bits(),
                expected[k].to_bits(),
                "{label}: component {k} not bit-exact: actual {actual:?}, \
                 expected {expected:?}",
            );
        }
    }

    /// FROZEN CONTRACT: slerp endpoints are reproduced bit-exactly — `u = 0`
    /// returns `q0`, `u = 1` returns `q1` (sign-adjusted to `-q1` when the
    /// 4-dot is negative). The telemetry attitude-source node-hit contract
    /// builds on this.
    #[test]
    fn slerp_endpoints_bit_exact() {
        // Positive-dot pair with all components non-zero (dot ≈ 0.53).
        let q0 = quat_normalize([0.5, 0.5, 0.5, 0.5]).unwrap();
        let q1 = quat_normalize([0.8, -0.1, 0.55, -0.2]).unwrap();
        assert!(dot4(q0, q1) > 0.0, "fixture must have positive dot");
        assert_quat_bits_equal(quat_slerp(q0, q1, 0.0).unwrap(), q0, "u = 0, dot > 0");
        assert_quat_bits_equal(quat_slerp(q0, q1, 1.0).unwrap(), q1, "u = 1, dot > 0");

        // Negative-dot pair with all components non-zero (dot ≈ -0.25): the
        // u = 1 endpoint comes back with flipped sign (same rotation).
        let q1n = quat_normalize([-0.7, 0.3, -0.5, 0.4]).unwrap();
        assert!(dot4(q0, q1n) < 0.0, "fixture must have negative dot");
        assert_quat_bits_equal(quat_slerp(q0, q1n, 0.0).unwrap(), q0, "u = 0, dot < 0");
        assert_quat_bits_equal(
            quat_slerp(q0, q1n, 1.0).unwrap(),
            [-q1n[0], -q1n[1], -q1n[2], -q1n[3]],
            "u = 1, dot < 0 (sign-adjusted endpoint)",
        );
    }

    #[test]
    fn slerp_same_axis_matches_axis_angle() {
        // Same-axis slerp is exact interpolation of the rotation angle.
        let z = [0.0, 0.0, 1.0];
        let q0 = quat_from_axis_angle(z, 0.2).unwrap();
        let q1 = quat_from_axis_angle(z, 0.8).unwrap();
        for &u in &[0.25, 0.5, 0.75] {
            let got = quat_slerp(q0, q1, u).unwrap();
            let expected = quat_from_axis_angle(z, 0.2 + u * 0.6).unwrap();
            let angle_err = quat_angle(quat_error(expected, got));
            assert!(
                angle_err <= 1.0e-12,
                "u = {u}: same-axis slerp error angle {angle_err:e} rad > 1e-12",
            );
        }

        // Off-axis pair: the geodesic stays on the unit sphere without
        // re-normalization.
        let qa = quat_from_axis_angle([1.0, 0.0, 0.0], 0.4).unwrap();
        let qb = quat_from_axis_angle([0.0, 1.0, 0.0], 1.1).unwrap();
        for &u in &[0.25, 0.5, 0.75] {
            let got = quat_slerp(qa, qb, u).unwrap();
            let norm_err = (quat_norm(got) - 1.0).abs();
            assert!(
                norm_err <= 1.0e-12,
                "u = {u}: off-axis slerp |norm - 1| = {norm_err:e} > 1e-12",
            );
        }
    }

    /// FROZEN CONTRACT: replacing `q1` by `-q1` (the same rotation) leaves
    /// the interpolated ROTATION unchanged — the shortest-path sign flip.
    #[test]
    fn slerp_shortest_path_sign_flip() {
        let q0 = quat_normalize([0.5, 0.5, 0.5, 0.5]).unwrap();
        let q1 = quat_normalize([0.8, -0.1, 0.55, -0.2]).unwrap();
        let q1_neg = [-q1[0], -q1[1], -q1[2], -q1[3]];
        for &u in &[0.25, 0.5, 0.75] {
            let a = quat_slerp(q0, q1, u).unwrap();
            let b = quat_slerp(q0, q1_neg, u).unwrap();
            let separation = quat_angle(quat_error(a, b));
            assert!(
                separation <= 1.0e-15,
                "u = {u}: sign-flipped q1 changed the rotation by \
                 {separation:e} rad > 1e-15",
            );
        }
    }

    #[test]
    fn slerp_near_identical_nlerp_branch() {
        // Two quaternions 1e-9 rad apart: dot = cos(5e-10) > 1 - 1e-12, so
        // the nlerp branch runs.
        let z = [0.0, 0.0, 1.0];
        let q0 = quat_from_axis_angle(z, 0.3).unwrap();
        let q1 = quat_from_axis_angle(z, 0.3 + 1.0e-9).unwrap();
        assert!(
            dot4(q0, q1) > SLERP_NLERP_DOT_THRESHOLD,
            "fixture must exercise the nlerp branch",
        );

        let got = quat_slerp(q0, q1, 0.5).unwrap();
        let norm_err = (quat_norm(got) - 1.0).abs();
        assert!(
            norm_err <= 1.0e-12,
            "nlerp result |norm - 1| = {norm_err:e} > 1e-12",
        );

        // The result is a rotation lying between the endpoints: no farther
        // from either endpoint than the endpoints are from each other.
        let separation = quat_angle(quat_error(q0, q1));
        let from_q0 = quat_angle(quat_error(q0, got));
        let from_q1 = quat_angle(quat_error(q1, got));
        assert!(
            from_q0 <= separation && from_q1 <= separation,
            "nlerp result must lie between the endpoints: from_q0 = \
             {from_q0:e}, from_q1 = {from_q1:e}, separation = {separation:e}",
        );
    }

    #[test]
    fn slerp_rejects_degenerate_inputs() {
        let q0 = quat_normalize([0.5, 0.5, 0.5, 0.5]).unwrap();
        let q1 = quat_normalize([0.8, -0.1, 0.55, -0.2]).unwrap();

        // Non-finite quaternion components.
        assert_eq!(quat_slerp([f64::NAN, 0.0, 0.0, 0.0], q1, 0.5), None);
        assert_eq!(quat_slerp(q0, [1.0, f64::NAN, 0.0, 0.0], 0.5), None);
        assert_eq!(quat_slerp(q0, [1.0, 0.0, f64::INFINITY, 0.0], 0.5), None);

        // Interpolation parameter outside [0, 1] or non-finite.
        assert_eq!(quat_slerp(q0, q1, -0.1), None);
        assert_eq!(quat_slerp(q0, q1, 1.1), None);
        assert_eq!(quat_slerp(q0, q1, f64::NAN), None);
    }
}
