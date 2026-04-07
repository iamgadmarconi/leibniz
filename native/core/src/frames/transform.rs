//! Frame transform graph: any-to-any composition.
//!
//! A [`FrameTransform`] combines a 3×3 rotation (with optional time derivative)
//! and an optional 6-element translation to convert a state vector from one
//! reference frame to another at a single epoch.
//!
//! The convention follows the consensus of ANISE, GMAT, Orekit, and SPICE:
//! **translate first (subtract origin offset), then rotate (apply axes change).**
//!
//! The 3-step pipeline through J2000:
//! 1. Rotate source axes → J2000
//! 2. Translate in J2000 (origin shift)
//! 3. Rotate J2000 → target axes

use super::{
    frame::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType},
    rsw_basis_from_rv, synodic_rotation_matrix, vnb_basis_from_rv,
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    math::{add_mat3, add3, mul_mat3, mul_mat3_vec3, sub3, transpose3},
    spice::SpiceBackend,
};

// ---------------------------------------------------------------------------
// FrameTransform
// ---------------------------------------------------------------------------

const IDENTITY_3: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
/// A single-epoch frame transform: rotation + optional translation.
///
/// **Convention**: translate first (subtract `translation` from state), then rotate.
///
/// ```text
/// r' = R * (r - d)
/// v' = R_dot * (r - d) + R * (v - d_dot)
/// ```
///
/// where `d = translation[0..3]`, `d_dot = translation[3..6]`.
#[derive(Clone, Debug)]
pub struct FrameTransform {
    /// 3×3 rotation matrix: maps vectors from pre-rotation frame to post-rotation frame.
    pub rotation: [[f64; 3]; 3],
    /// Time derivative of the rotation matrix (dR/dt).
    /// `None` means the rotation is time-independent (no Coriolis-like terms).
    pub rotation_rate: Option<[[f64; 3]; 3]>,
    /// `[dx, dy, dz, dvx, dvy, dvz]`: position and velocity of the source origin
    /// relative to the target origin, expressed in the **pre-rotation** frame
    /// (i.e. the frame BEFORE the rotation is applied).
    /// Subtracted from the input state before rotation.
    /// `None` means origins coincide (pure rotation).
    pub translation: Option<[f64; 6]>,
}

impl FrameTransform {
    /// Identity transform: no rotation, no translation.
    pub fn identity() -> Self {
        Self {
            rotation: IDENTITY_3,
            rotation_rate: None,
            translation: None,
        }
    }

    /// Pure rotation (no translation).
    pub fn from_rotation(r: [[f64; 3]; 3]) -> Self {
        Self {
            rotation: r,
            rotation_rate: None,
            translation: None,
        }
    }

    /// Rotation with time derivative (for time-dependent axes).
    pub fn from_rotation_with_rate(r: [[f64; 3]; 3], r_dot: [[f64; 3]; 3]) -> Self {
        Self {
            rotation: r,
            rotation_rate: Some(r_dot),
            translation: None,
        }
    }

    /// Pure translation (no rotation).
    pub fn from_translation(t: [f64; 6]) -> Self {
        Self {
            rotation: IDENTITY_3,
            rotation_rate: None,
            translation: Some(t),
        }
    }

    /// Build from a SPICE 6×6 state transformation matrix.
    /// The sxform matrix has structure `[[R, 0], [R_dot, R]]`.
    pub fn from_sxform(m: &[[f64; 6]; 6]) -> Self {
        let rotation = [
            [m[0][0], m[0][1], m[0][2]],
            [m[1][0], m[1][1], m[1][2]],
            [m[2][0], m[2][1], m[2][2]],
        ];
        let rotation_rate = [
            [m[3][0], m[3][1], m[3][2]],
            [m[4][0], m[4][1], m[4][2]],
            [m[5][0], m[5][1], m[5][2]],
        ];
        // Check if R_dot is all zeros (time-independent rotation)
        let is_zero = rotation_rate
            .iter()
            .all(|row| row.iter().all(|&v| v.abs() < 1e-30));
        Self {
            rotation,
            rotation_rate: if is_zero { None } else { Some(rotation_rate) },
            translation: None,
        }
    }

    /// Apply this transform to a 6-element state `[x, y, z, vx, vy, vz]`.
    ///
    /// Formula:
    /// ```text
    /// r' = R * (r - d)
    /// v' = R_dot * (r - d) + R * (v - d_dot)
    /// ```
    pub fn apply(&self, state: &[f64; 6]) -> [f64; 6] {
        let r = [state[0], state[1], state[2]];
        let v = [state[3], state[4], state[5]];

        // Step 1: Translate (subtract origin offset in pre-rotation frame)
        let (r_shifted, v_shifted) = match &self.translation {
            Some(t) => {
                let d = [t[0], t[1], t[2]];
                let d_dot = [t[3], t[4], t[5]];
                (sub3(r, d), sub3(v, d_dot))
            }
            None => (r, v),
        };

        // Step 2: Rotate
        let r_new = mul_mat3_vec3(self.rotation, r_shifted);
        let v_new = match &self.rotation_rate {
            Some(r_dot) => {
                // v' = R_dot * (r - d) + R * (v - d_dot)
                add3(
                    mul_mat3_vec3(*r_dot, r_shifted),
                    mul_mat3_vec3(self.rotation, v_shifted),
                )
            }
            None => mul_mat3_vec3(self.rotation, v_shifted),
        };

        [r_new[0], r_new[1], r_new[2], v_new[0], v_new[1], v_new[2]]
    }

    /// Compose two transforms: apply `self` first, then `other`.
    ///
    /// If `self` maps A→B and `other` maps B→C, the result maps A→C.
    ///
    /// Derivation: let state in A be `s_A`. After self: `s_B = self.apply(s_A)`.
    /// After other: `s_C = other.apply(s_B)`.
    ///
    /// **Rotation composition**: `R_AC = R_BC * R_AB`
    /// **Rotation rate**: `Rdot_AC = Rdot_BC * R_AB + R_BC * Rdot_AB` (product rule)
    /// **Translation**: `T_AC = T_AB + R_AB^T * T_BC`
    ///   (other's translation is in B's axes = self's post-rotation axes;
    ///    we need it in A's axes = self's pre-rotation axes, so rotate back by R_AB^T)
    pub fn then(&self, other: &FrameTransform) -> FrameTransform {
        // Rotation composition
        let r_new = mul_mat3(other.rotation, self.rotation);

        // Rotation rate composition (product rule)
        let r_dot_new = match (&self.rotation_rate, &other.rotation_rate) {
            (Some(rd_self), Some(rd_other)) => {
                // Rdot_AC = Rdot_BC * R_AB + R_BC * Rdot_AB
                Some(add_mat3(
                    mul_mat3(*rd_other, self.rotation),
                    mul_mat3(other.rotation, *rd_self),
                ))
            }
            (Some(rd_self), None) => {
                // Rdot_AC = R_BC * Rdot_AB
                Some(mul_mat3(other.rotation, *rd_self))
            }
            (None, Some(rd_other)) => {
                // Rdot_AC = Rdot_BC * R_AB
                Some(mul_mat3(*rd_other, self.rotation))
            }
            (None, None) => None,
        };

        // Translation composition
        // other's translation is in B-axes (self's post-rotation frame).
        // We need the combined translation in A-axes (self's pre-rotation frame).
        // T_AC = T_self + R_self^T * T_other
        let t_new = match (&self.translation, &other.translation) {
            (Some(t_self), Some(t_other)) => {
                let r_self_t = transpose3(self.rotation);
                // Rotate other's position offset back to self's pre-rotation frame
                let t_other_pos = [t_other[0], t_other[1], t_other[2]];
                let t_other_vel = [t_other[3], t_other[4], t_other[5]];
                let rotated_pos = mul_mat3_vec3(r_self_t, t_other_pos);

                // For velocity: need to account for rotation rate
                // d/dt(R^T * T_other_pos) = Rdot^T * T_other_pos + R^T * T_other_vel
                let rotated_vel = match &self.rotation_rate {
                    Some(rd) => {
                        let rd_t = transpose3(*rd);
                        add3(
                            mul_mat3_vec3(rd_t, t_other_pos),
                            mul_mat3_vec3(r_self_t, t_other_vel),
                        )
                    }
                    None => mul_mat3_vec3(r_self_t, t_other_vel),
                };

                Some([
                    t_self[0] + rotated_pos[0],
                    t_self[1] + rotated_pos[1],
                    t_self[2] + rotated_pos[2],
                    t_self[3] + rotated_vel[0],
                    t_self[4] + rotated_vel[1],
                    t_self[5] + rotated_vel[2],
                ])
            }
            (Some(t), None) => Some(*t),
            (None, Some(t_other)) => {
                // Rotate other's translation back to self's pre-rotation frame
                let r_self_t = transpose3(self.rotation);
                let t_other_pos = [t_other[0], t_other[1], t_other[2]];
                let t_other_vel = [t_other[3], t_other[4], t_other[5]];
                let rotated_pos = mul_mat3_vec3(r_self_t, t_other_pos);
                let rotated_vel = match &self.rotation_rate {
                    Some(rd) => {
                        let rd_t = transpose3(*rd);
                        add3(
                            mul_mat3_vec3(rd_t, t_other_pos),
                            mul_mat3_vec3(r_self_t, t_other_vel),
                        )
                    }
                    None => mul_mat3_vec3(r_self_t, t_other_vel),
                };
                Some([
                    rotated_pos[0],
                    rotated_pos[1],
                    rotated_pos[2],
                    rotated_vel[0],
                    rotated_vel[1],
                    rotated_vel[2],
                ])
            }
            (None, None) => None,
        };

        FrameTransform {
            rotation: r_new,
            rotation_rate: r_dot_new,
            translation: t_new,
        }
    }

    /// Inverse transform: if `self` maps A→B, the result maps B→A.
    ///
    /// For the "translate then rotate" convention:
    /// - Forward: `s_B = R * (s_A - T)`
    /// - Inverse: `s_A = R^T * s_B + T`
    ///           = `(s_B - (-R * T)) * R^T`  (rewritten as "translate then rotate")
    ///
    /// So `T_inv = -R * T` (rotation applied to negated translation).
    pub fn inverse(&self) -> FrameTransform {
        let r_inv = transpose3(self.rotation);
        let r_dot_inv = self.rotation_rate.map(transpose3);

        let t_inv = self.translation.map(|t| {
            let t_pos = [t[0], t[1], t[2]];
            let t_vel = [t[3], t[4], t[5]];

            // T_inv_pos = -(R * T_pos)
            let inv_pos = mul_mat3_vec3(self.rotation, t_pos);
            let neg_pos = [-inv_pos[0], -inv_pos[1], -inv_pos[2]];

            // T_inv_vel = -(R_dot * T_pos + R * T_vel)
            let inv_vel = match &self.rotation_rate {
                Some(r_dot) => {
                    let rd_t = mul_mat3_vec3(*r_dot, t_pos);
                    let r_tv = mul_mat3_vec3(self.rotation, t_vel);
                    [
                        -(rd_t[0] + r_tv[0]),
                        -(rd_t[1] + r_tv[1]),
                        -(rd_t[2] + r_tv[2]),
                    ]
                }
                None => {
                    let r_tv = mul_mat3_vec3(self.rotation, t_vel);
                    [-r_tv[0], -r_tv[1], -r_tv[2]]
                }
            };

            [
                neg_pos[0], neg_pos[1], neg_pos[2], inv_vel[0], inv_vel[1], inv_vel[2],
            ]
        });

        FrameTransform {
            rotation: r_inv,
            rotation_rate: r_dot_inv,
            translation: t_inv,
        }
    }

    /// Whether this is (approximately) an identity transform.
    pub fn is_identity(&self, tol: f64) -> bool {
        for i in 0..3 {
            for j in 0..3 {
                let expected = if i == j { 1.0 } else { 0.0 };
                if (self.rotation[i][j] - expected).abs() > tol {
                    return false;
                }
            }
        }
        if let Some(ref t) = self.translation {
            if t.iter().any(|&v| v.abs() > tol) {
                return false;
            }
        }
        true
    }
}

// ---------------------------------------------------------------------------
// FrameTransformService
// ---------------------------------------------------------------------------

/// Service that computes frame transforms between any two [`Frame`]s.
///
/// Uses the consensus 3-step pipeline through J2000:
/// 1. Rotate source axes → J2000
/// 2. Translate in J2000 (origin shift via SPICE `spkezr`)
/// 3. Rotate J2000 → target axes
pub struct FrameTransformService<'s> {
    spice: &'s dyn SpiceBackend,
}

impl<'s> FrameTransformService<'s> {
    pub fn new(spice: &'s dyn SpiceBackend) -> Self {
        Self { spice }
    }

    /// Compute the transform from `source` to `target` at epoch `et`.
    ///
    /// For local orbital frames, `spacecraft_state` must provide the spacecraft
    /// position and velocity in the **source** frame (J2000 inertial coordinates).
    pub fn compute(
        &self,
        source: &Frame,
        target: &Frame,
        et: f64,
        spacecraft_state: Option<&[f64; 6]>,
    ) -> LeibnizResult<FrameTransform> {
        // Short-circuit: same frame
        if source == target {
            return Ok(FrameTransform::identity());
        }

        // Step 1: Rotate source axes → J2000
        let r1 = self.axes_to_j2000(&source.axes, et, spacecraft_state)?;

        // Step 2: Translate in J2000 (origin shift)
        let t2 = self.origin_shift_j2000(&source.origin, &target.origin, et)?;

        // Step 3: Rotate J2000 → target axes
        let r3 = self.j2000_to_axes(&target.axes, et, spacecraft_state)?;

        // Compose: r1 → t2 → r3
        Ok(r1.then(&t2).then(&r3))
    }

    /// Compute the rotation from the given axes to J2000.
    fn axes_to_j2000(
        &self,
        axes: &FrameAxes,
        et: f64,
        sc_state: Option<&[f64; 6]>,
    ) -> LeibnizResult<FrameTransform> {
        match axes {
            FrameAxes::Inertial(ia) => {
                if *ia == InertialAxes::J2000 || *ia == InertialAxes::Icrf {
                    return Ok(FrameTransform::identity());
                }
                // Rotation from this inertial frame to J2000
                let m = self.spice.sxform(ia.spice_name(), "J2000", et)?;
                Ok(FrameTransform::from_sxform(&m))
            }
            FrameAxes::BodyFixed(body) => {
                let fixed_frame = self.spice.validate_body_fixed_frame(body)?;
                let m = self.spice.sxform(&fixed_frame, "J2000", et)?;
                Ok(FrameTransform::from_sxform(&m))
            }
            FrameAxes::Synodic { primary, secondary } => {
                // Synodic → J2000: transpose of the synodic rotation matrix
                let (r, r_dot) = self.synodic_rotation_at(primary, secondary, et)?;
                // synodic_rotation_matrix rows are the synodic axes in J2000,
                // so R maps J2000→synodic. To go synodic→J2000, use R^T.
                Ok(FrameTransform::from_rotation_with_rate(
                    transpose3(r),
                    transpose3(r_dot),
                ))
            }
            FrameAxes::LocalOrbital(lot) => {
                let sc = sc_state.ok_or_else(|| {
                    LeibnizError::validation(
                        "local orbital frame requires spacecraft_state for axes computation",
                    )
                })?;
                let r = self.local_orbital_basis(*lot, sc);
                // Local orbital basis rows are the LOF axes in J2000 (like synodic).
                // R maps J2000→LOF, so LOF→J2000 is R^T.
                Ok(FrameTransform::from_rotation(transpose3(r)))
            }
            FrameAxes::Unknown => Err(LeibnizError::validation(
                "cannot compute transform for Unknown axes",
            )),
        }
    }

    /// Compute the rotation from J2000 to the given axes.
    fn j2000_to_axes(
        &self,
        axes: &FrameAxes,
        et: f64,
        sc_state: Option<&[f64; 6]>,
    ) -> LeibnizResult<FrameTransform> {
        match axes {
            FrameAxes::Inertial(ia) => {
                if *ia == InertialAxes::J2000 || *ia == InertialAxes::Icrf {
                    return Ok(FrameTransform::identity());
                }
                let m = self.spice.sxform("J2000", ia.spice_name(), et)?;
                Ok(FrameTransform::from_sxform(&m))
            }
            FrameAxes::BodyFixed(body) => {
                let fixed_frame = self.spice.validate_body_fixed_frame(body)?;
                let m = self.spice.sxform("J2000", &fixed_frame, et)?;
                Ok(FrameTransform::from_sxform(&m))
            }
            FrameAxes::Synodic { primary, secondary } => {
                let (r, r_dot) = self.synodic_rotation_at(primary, secondary, et)?;
                // R maps J2000→synodic directly
                Ok(FrameTransform::from_rotation_with_rate(r, r_dot))
            }
            FrameAxes::LocalOrbital(lot) => {
                let sc = sc_state.ok_or_else(|| {
                    LeibnizError::validation(
                        "local orbital frame requires spacecraft_state for axes computation",
                    )
                })?;
                let r = self.local_orbital_basis(*lot, sc);
                // R maps J2000→LOF directly
                Ok(FrameTransform::from_rotation(r))
            }
            FrameAxes::Unknown => Err(LeibnizError::validation(
                "cannot compute transform for Unknown axes",
            )),
        }
    }

    /// Compute the origin shift between two origins, expressed in J2000.
    ///
    /// Returns a pure-translation FrameTransform where the translation is the
    /// position+velocity of the source origin relative to the target origin in J2000.
    pub(crate) fn origin_shift_j2000(
        &self,
        source: &FrameOrigin,
        target: &FrameOrigin,
        et: f64,
    ) -> LeibnizResult<FrameTransform> {
        if source == target {
            return Ok(FrameTransform::identity());
        }

        // We need the position of the source origin relative to the target origin
        // in J2000, to be SUBTRACTED from the state. Since p_target = p_source + offset
        // where offset = pos(source_origin wrt target_origin), and our convention is
        // p' = p - T, we need T = -offset. I.e., we query spkezr(target, source).
        //
        // SPICE convention: spkezr(target, observer) = state of target relative to observer.
        // So spkezr(TARGET_ORIGIN, SOURCE_ORIGIN) gives the position of target's origin
        // relative to source's origin — which is what we subtract.
        let t = match (source, target) {
            (FrameOrigin::CentralBody(a), FrameOrigin::CentralBody(b)) => {
                if a == b {
                    return Ok(FrameTransform::identity());
                }
                // State of target origin (B) relative to source origin (A)
                // We subtract this: p_B = p_A - spkezr(B, A)  =>  p_A + spkezr(A, B)
                // Actually: p_target_centered = p_source_centered - spkezr(target, source)
                // Wait, let's derive carefully:
                //   p_absolute = p_source_centered + pos_source_origin
                //   p_target_centered = p_absolute - pos_target_origin
                //                     = p_source_centered + (pos_source_origin - pos_target_origin)
                //                     = p_source_centered - (pos_target_origin - pos_source_origin)
                //                     = p_source_centered - spkezr(target_origin, source_origin)
                //
                // So T = spkezr(B, A) = state of B relative to A.
                self.spice
                    .spkezr(&b.to_uppercase(), et, "J2000", "NONE", &a.to_uppercase())?
            }
            (FrameOrigin::CentralBody(a), FrameOrigin::Sun) => {
                // T = spkezr(SUN, A) = state of Sun relative to A
                self.spice
                    .spkezr("SUN", et, "J2000", "NONE", &a.to_uppercase())?
            }
            (FrameOrigin::Sun, FrameOrigin::CentralBody(b)) => {
                // T = spkezr(B, SUN) = state of B relative to Sun
                self.spice
                    .spkezr(&b.to_uppercase(), et, "J2000", "NONE", "SUN")?
            }
            (FrameOrigin::Sun, FrameOrigin::Sun) => return Ok(FrameTransform::identity()),
            (FrameOrigin::SystemBarycenter { primary, secondary }, target_origin) => {
                // T = pos(target) - pos(barycenter) = -(pos(bary) - pos(target))
                let bary = self.barycenter_offset(primary, secondary, target_origin, et)?;
                [-bary[0], -bary[1], -bary[2], -bary[3], -bary[4], -bary[5]]
            }
            (source_origin, FrameOrigin::SystemBarycenter { primary, secondary }) => {
                // T = pos(bary) - pos(source)
                self.barycenter_offset(primary, secondary, source_origin, et)?
            }
        };

        Ok(FrameTransform::from_translation(t))
    }

    /// Compute state of barycenter{primary, secondary} relative to `target` in J2000.
    fn barycenter_offset(
        &self,
        primary: &str,
        secondary: &str,
        target: &FrameOrigin,
        et: f64,
    ) -> LeibnizResult<[f64; 6]> {
        let target_name = match target {
            FrameOrigin::CentralBody(b) => b.to_uppercase(),
            FrameOrigin::Sun => "SUN".to_string(),
            FrameOrigin::SystemBarycenter { .. } => {
                return Err(LeibnizError::validation(
                    "barycenter-to-barycenter origin shift not yet supported",
                ));
            }
        };
        let p_state =
            self.spice
                .spkezr(&primary.to_uppercase(), et, "J2000", "NONE", &target_name)?;
        let s_state =
            self.spice
                .spkezr(&secondary.to_uppercase(), et, "J2000", "NONE", &target_name)?;
        // Simple average (equal weighting; could use mu-weighted later)
        Ok([
            (p_state[0] + s_state[0]) * 0.5,
            (p_state[1] + s_state[1]) * 0.5,
            (p_state[2] + s_state[2]) * 0.5,
            (p_state[3] + s_state[3]) * 0.5,
            (p_state[4] + s_state[4]) * 0.5,
            (p_state[5] + s_state[5]) * 0.5,
        ])
    }

    /// Compute synodic rotation matrix and its time derivative at a single epoch.
    ///
    /// The synodic rotation matrix R maps J2000 → synodic frame.
    /// R_dot is computed via finite differencing at ±δt.
    fn synodic_rotation_at(
        &self,
        primary: &str,
        secondary: &str,
        et: f64,
    ) -> LeibnizResult<([[f64; 3]; 3], [[f64; 3]; 3])> {
        let p_up = primary.to_uppercase();
        let s_up = secondary.to_uppercase();

        let p_state = self.spice.spkezr(&p_up, et, "J2000", "NONE", "SUN")?;
        let s_state = self.spice.spkezr(&s_up, et, "J2000", "NONE", "SUN")?;

        let p_pos = [p_state[0], p_state[1], p_state[2]];
        let s_pos = [s_state[0], s_state[1], s_state[2]];
        let p_vel = [p_state[3], p_state[4], p_state[5]];
        let s_vel = [s_state[3], s_state[4], s_state[5]];

        let r = synodic_rotation_matrix(p_pos, s_pos, p_vel, s_vel);

        // Finite-difference R_dot: R_dot ≈ (R(t+dt) - R(t-dt)) / (2*dt)
        let dt = 60.0; // 60 seconds step for numerical derivative
        let p_fwd = self.spice.spkezr(&p_up, et + dt, "J2000", "NONE", "SUN")?;
        let s_fwd = self.spice.spkezr(&s_up, et + dt, "J2000", "NONE", "SUN")?;
        let r_fwd = synodic_rotation_matrix(
            [p_fwd[0], p_fwd[1], p_fwd[2]],
            [s_fwd[0], s_fwd[1], s_fwd[2]],
            [p_fwd[3], p_fwd[4], p_fwd[5]],
            [s_fwd[3], s_fwd[4], s_fwd[5]],
        );

        let p_bwd = self.spice.spkezr(&p_up, et - dt, "J2000", "NONE", "SUN")?;
        let s_bwd = self.spice.spkezr(&s_up, et - dt, "J2000", "NONE", "SUN")?;
        let r_bwd = synodic_rotation_matrix(
            [p_bwd[0], p_bwd[1], p_bwd[2]],
            [s_bwd[0], s_bwd[1], s_bwd[2]],
            [p_bwd[3], p_bwd[4], p_bwd[5]],
            [s_bwd[3], s_bwd[4], s_bwd[5]],
        );

        let inv_2dt = 1.0 / (2.0 * dt);
        let mut r_dot = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                r_dot[i][j] = (r_fwd[i][j] - r_bwd[i][j]) * inv_2dt;
            }
        }

        Ok((r, r_dot))
    }

    /// Compute local orbital basis (rows are LOF axes in J2000).
    fn local_orbital_basis(&self, lot: LocalOrbitalType, sc_state: &[f64; 6]) -> [[f64; 3]; 3] {
        let r = [sc_state[0], sc_state[1], sc_state[2]];
        let v = [sc_state[3], sc_state[4], sc_state[5]];
        match lot {
            LocalOrbitalType::Lvlh | LocalOrbitalType::Rtn | LocalOrbitalType::Qsw => {
                rsw_basis_from_rv(r, v)
            }
            LocalOrbitalType::Vnb => vnb_basis_from_rv(r, v),
            LocalOrbitalType::Tnw => {
                // TNW: Tangent (velocity direction), Normal, W (cross-track)
                // Same basis vectors as VNB but different naming convention.
                vnb_basis_from_rv(r, v)
            }
        }
    }

    /// Compute transforms for a sequence of epochs.
    ///
    /// This is the batch counterpart to [`Self::compute`]. Each per-epoch
    /// transform carries whatever rotation rate the underlying axes provider
    /// produces (exact for BodyFixed/Synodic via SPICE, none for LocalOrbital).
    ///
    /// `spacecraft_states` supplies per-epoch spacecraft state vectors, required
    /// when either the source or target frame has `LocalOrbital` axes. Pass
    /// `None` if neither frame is state-dependent.
    pub fn compute_batch(
        &self,
        source: &Frame,
        target: &Frame,
        epochs: &[f64],
        spacecraft_states: Option<&[&[f64; 6]]>,
    ) -> LeibnizResult<Vec<FrameTransform>> {
        let mut transforms = Vec::with_capacity(epochs.len());
        for (i, &et) in epochs.iter().enumerate() {
            let sc = spacecraft_states.map(|ss| ss[i]);
            transforms.push(self.compute(source, target, et, sc)?);
        }
        Ok(transforms)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    use super::*;

    const TOL: f64 = 1e-12;

    fn assert_state_eq(a: &[f64; 6], b: &[f64; 6], tol: f64, msg: &str) {
        for i in 0..6 {
            assert!(
                (a[i] - b[i]).abs() < tol,
                "{msg}: component {i}: {} != {} (diff={})",
                a[i],
                b[i],
                (a[i] - b[i]).abs()
            );
        }
    }

    /// Rotation by angle `theta` about the Z axis.
    fn rot_z(theta: f64) -> [[f64; 3]; 3] {
        let (s, c) = theta.sin_cos();
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    }

    /// dR/dt for constant angular velocity `omega` about Z: R_dot = omega * dRz/dtheta.
    fn rot_z_dot(theta: f64, omega: f64) -> [[f64; 3]; 3] {
        let (s, c) = theta.sin_cos();
        [
            [-s * omega, -c * omega, 0.0],
            [c * omega, -s * omega, 0.0],
            [0.0, 0.0, 0.0],
        ]
    }

    #[test]
    fn identity_does_nothing() {
        let tf = FrameTransform::identity();
        let s = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        assert_state_eq(&tf.apply(&s), &s, TOL, "identity");
        assert!(tf.is_identity(TOL));
    }

    #[test]
    fn pure_rotation_90_deg_z() {
        // 90° rotation about Z: [1,0,0] → [0,1,0]
        let tf = FrameTransform::from_rotation(rot_z(FRAC_PI_2));
        let s = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let result = tf.apply(&s);
        assert_state_eq(
            &result,
            &[0.0, 1.0, 0.0, -1.0, 0.0, 0.0],
            TOL,
            "90° Z rotation",
        );
    }

    #[test]
    fn pure_translation() {
        let tf = FrameTransform::from_translation([10.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
        let s = [15.0, 0.0, 0.0, 3.0, 0.0, 0.0];
        let result = tf.apply(&s);
        // r' = r - d = [15-10, 0, 0] = [5, 0, 0]
        // v' = v - d_dot = [3-1, 0, 0] = [2, 0, 0]
        assert_state_eq(&result, &[5.0, 0.0, 0.0, 2.0, 0.0, 0.0], TOL, "translation");
    }

    #[test]
    fn translate_then_rotate() {
        // Translate by [10,0,0], then rotate 90° about Z
        let tf = FrameTransform {
            rotation: rot_z(FRAC_PI_2),
            rotation_rate: None,
            translation: Some([10.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        };
        let s = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        // After translate: [0,0,0], after rotate: [0,0,0]
        let result = tf.apply(&s);
        assert_state_eq(&result, &[0.0; 6], TOL, "translate+rotate at origin");

        let s2 = [11.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        // After translate: [1,0,0], after 90° Z rotate: [0,1,0]
        let result2 = tf.apply(&s2);
        assert_state_eq(
            &result2,
            &[0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            TOL,
            "translate+rotate offset",
        );
    }

    #[test]
    fn rotation_rate_adds_velocity() {
        // Constant spin at omega=1 rad/s about Z, at t=0 (theta=0 → R=I)
        let omega = 1.0;
        let tf = FrameTransform::from_rotation_with_rate(rot_z(0.0), rot_z_dot(0.0, omega));
        // A stationary point at [r, 0, 0] with zero velocity
        let r = 100.0;
        let s = [r, 0.0, 0.0, 0.0, 0.0, 0.0];
        let result = tf.apply(&s);
        // r' = R*r = [r, 0, 0] (R = I at t=0)
        // v' = Rdot*r + R*v = Rdot*[r,0,0] + 0
        //    = omega*[-r*sin(0), r*cos(0), 0]  ... wait, Rdot at theta=0:
        //    = [[0, -omega, 0], [omega, 0, 0], [0, 0, 0]] * [r, 0, 0]
        //    = [0, omega*r, 0]
        assert_state_eq(
            &result,
            &[r, 0.0, 0.0, 0.0, omega * r, 0.0],
            TOL,
            "rotation rate",
        );
    }

    #[test]
    fn inverse_undoes_transform() {
        let tf = FrameTransform {
            rotation: rot_z(FRAC_PI_4),
            rotation_rate: None,
            translation: Some([100.0, 200.0, 300.0, 1.0, 2.0, 3.0]),
        };
        let s = [500.0, 600.0, 700.0, 10.0, 20.0, 30.0];
        let forward = tf.apply(&s);
        let back = tf.inverse().apply(&forward);
        assert_state_eq(&back, &s, 1e-10, "inverse round-trip");
    }

    #[test]
    fn inverse_with_rotation_rate() {
        let omega = 0.5;
        let theta = 1.0;
        let tf = FrameTransform {
            rotation: rot_z(theta),
            rotation_rate: Some(rot_z_dot(theta, omega)),
            translation: Some([50.0, 30.0, 10.0, 2.0, 1.0, 0.5]),
        };
        let s = [200.0, 300.0, 100.0, 5.0, 10.0, 15.0];
        let forward = tf.apply(&s);
        let back = tf.inverse().apply(&forward);
        assert_state_eq(&back, &s, 1e-9, "inverse with Rdot round-trip");
    }

    #[test]
    fn compose_two_rotations() {
        // 45° + 45° = 90°
        let tf1 = FrameTransform::from_rotation(rot_z(FRAC_PI_4));
        let tf2 = FrameTransform::from_rotation(rot_z(FRAC_PI_4));
        let composed = tf1.then(&tf2);

        let s = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let direct_90 = FrameTransform::from_rotation(rot_z(FRAC_PI_2)).apply(&s);
        let via_compose = composed.apply(&s);
        assert_state_eq(&via_compose, &direct_90, TOL, "compose 45+45=90");
    }

    #[test]
    fn compose_rotation_then_translation() {
        // Step 1: rotate 90° about Z
        // Step 2: translate [10, 0, 0] (in the rotated frame)
        let r1 = FrameTransform::from_rotation(rot_z(FRAC_PI_2));
        let t2 = FrameTransform::from_translation([10.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let composed = r1.then(&t2);

        let s = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        // Sequential: r1 maps [1,0,0] → [0,1,0], then t2 subtracts [10,0,0] → [-10,1,0]
        let sequential = t2.apply(&r1.apply(&s));
        let via_compose = composed.apply(&s);
        assert_state_eq(
            &via_compose,
            &sequential,
            TOL,
            "compose rotation+translation",
        );
    }

    #[test]
    fn compose_is_associative() {
        let a = FrameTransform {
            rotation: rot_z(0.3),
            rotation_rate: None,
            translation: Some([10.0, 20.0, 30.0, 1.0, 2.0, 3.0]),
        };
        let b = FrameTransform::from_rotation(rot_z(0.7));
        let c = FrameTransform::from_translation([5.0, 10.0, 15.0, 0.5, 1.0, 1.5]);

        let s = [100.0, 200.0, 300.0, 10.0, 20.0, 30.0];
        let ab_c = a.then(&b).then(&c).apply(&s);
        let a_bc = a.then(&b.then(&c)).apply(&s);
        assert_state_eq(&ab_c, &a_bc, 1e-9, "associativity");
    }

    #[test]
    fn compose_equals_sequential_apply() {
        let a = FrameTransform {
            rotation: rot_z(1.2),
            rotation_rate: Some(rot_z_dot(1.2, 0.3)),
            translation: Some([50.0, 30.0, 10.0, 2.0, 1.0, 0.5]),
        };
        let b = FrameTransform {
            rotation: rot_z(-0.5),
            rotation_rate: Some(rot_z_dot(-0.5, -0.2)),
            translation: Some([20.0, 10.0, 5.0, 1.0, 0.5, 0.25]),
        };

        let s = [200.0, 300.0, 100.0, 5.0, 10.0, 15.0];
        let sequential = b.apply(&a.apply(&s));
        let composed = a.then(&b).apply(&s);
        assert_state_eq(&composed, &sequential, 1e-8, "compose == sequential apply");
    }

    #[test]
    fn from_sxform_identity() {
        let mut m = [[0.0f64; 6]; 6];
        for i in 0..6 {
            m[i][i] = 1.0;
        }
        let tf = FrameTransform::from_sxform(&m);
        assert!(tf.is_identity(TOL));
        assert!(tf.rotation_rate.is_none());
    }

    #[test]
    fn from_sxform_with_rate() {
        // Build a 6x6 with [[R, 0], [Rdot, R]] where R = Rz(pi/4)
        let theta = FRAC_PI_4;
        let omega = 0.1;
        let r = rot_z(theta);
        let rd = rot_z_dot(theta, omega);
        let mut m = [[0.0f64; 6]; 6];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = r[i][j]; // upper-left: R
                m[i + 3][j] = rd[i][j]; // lower-left: Rdot
                m[i + 3][j + 3] = r[i][j]; // lower-right: R
            }
        }
        let tf = FrameTransform::from_sxform(&m);
        assert!(tf.rotation_rate.is_some());
        // Apply should match manual computation
        let s = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let result = tf.apply(&s);
        let expected = FrameTransform::from_rotation_with_rate(r, rd).apply(&s);
        assert_state_eq(&result, &expected, TOL, "sxform matches manual");
    }

    // -----------------------------------------------------------------------
    // FrameTransformService tests (with mock SPICE)
    // -----------------------------------------------------------------------

    /// Mock SPICE that returns identity rotations and configurable body offsets.
    struct MockSpice {
        earth_sun_offset: [f64; 6],
    }

    impl MockSpice {
        fn new() -> Self {
            Self {
                earth_sun_offset: [1.5e8, 0.0, 0.0, 0.0, 30.0, 0.0],
            }
        }
    }

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok(IDENTITY_3)
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0f64; 6]; 6];
            for i in 0..6 {
                m[i][i] = 1.0;
            }
            Ok(m)
        }

        fn spkezr(
            &self,
            target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            // Return the Earth-Sun offset for relevant queries
            match (target, observer) {
                ("EARTH", "SUN") => Ok(self.earth_sun_offset),
                ("SUN", "EARTH") => Ok([
                    -self.earth_sun_offset[0],
                    -self.earth_sun_offset[1],
                    -self.earth_sun_offset[2],
                    -self.earth_sun_offset[3],
                    -self.earth_sun_offset[4],
                    -self.earth_sun_offset[5],
                ]),
                _ => Ok([0.0; 6]),
            }
        }
    }

    #[test]
    fn service_same_frame_is_identity() {
        let mock = MockSpice::new();
        let service = FrameTransformService::new(&mock);
        let frame = Frame::body_j2000("earth");
        let tf = service.compute(&frame, &frame, 0.0, None).unwrap();
        assert!(tf.is_identity(TOL));
    }

    #[test]
    fn service_same_axes_different_origin_shifts_position() {
        let mock = MockSpice::new();
        let service = FrameTransformService::new(&mock);
        let earth_j2000 = Frame::body_j2000("earth");
        let sun_j2000 = Frame::new(FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000));

        let tf = service
            .compute(&earth_j2000, &sun_j2000, 0.0, None)
            .unwrap();

        // Earth is at [1.5e8, 0, 0, 0, 30, 0] relative to Sun (mock).
        // A point at Earth's center in Earth-J2000 is [0,0,0].
        // In Sun-J2000, that point should appear at [1.5e8, 0, 0, 0, 30, 0].
        //
        // Service computes T = spkezr(SUN, EARTH) = [-1.5e8, 0, 0, 0, -30, 0].
        // p' = p - T = [0,...] - [-1.5e8,...] = [1.5e8, 0, 0, 0, 30, 0].
        let s = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let result = tf.apply(&s);
        assert!(
            (result[0] - 1.5e8).abs() < 1.0,
            "expected x ≈ 1.5e8, got {}",
            result[0]
        );
        assert!(
            (result[4] - 30.0).abs() < 1e-6,
            "expected vy ≈ 30, got {}",
            result[4]
        );
    }

    #[test]
    fn service_rejects_unknown_axes() {
        let mock = MockSpice::new();
        let service = FrameTransformService::new(&mock);
        let unknown_frame = Frame::new(FrameOrigin::Sun, FrameAxes::Unknown);
        let j2000 = Frame::body_j2000("earth");
        assert!(service.compute(&unknown_frame, &j2000, 0.0, None).is_err());
    }

    // -----------------------------------------------------------------------
    // compute_batch tests
    // -----------------------------------------------------------------------

    #[test]
    fn compute_batch_matches_individual_computes() {
        let mock = MockSpice::new();
        let service = FrameTransformService::new(&mock);
        let source = Frame::body_j2000("earth");
        let target = Frame::new(FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000));

        let epochs = [0.0, 100.0, 200.0, 300.0];
        let batch = service
            .compute_batch(&source, &target, &epochs, None)
            .unwrap();
        assert_eq!(batch.len(), 4);

        // Each batch result should match an individual compute
        let s = [1000.0, 2000.0, 3000.0, 1.0, 2.0, 3.0];
        for (i, &et) in epochs.iter().enumerate() {
            let individual = service.compute(&source, &target, et, None).unwrap();
            let batch_result = batch[i].apply(&s);
            let ind_result = individual.apply(&s);
            assert_state_eq(
                &batch_result,
                &ind_result,
                TOL,
                &format!("batch[{i}] vs individual at et={et}"),
            );
        }
    }

    #[test]
    fn compute_batch_empty_epochs() {
        let mock = MockSpice::new();
        let service = FrameTransformService::new(&mock);
        let frame = Frame::body_j2000("earth");
        let batch = service.compute_batch(&frame, &frame, &[], None).unwrap();
        assert!(batch.is_empty());
    }

    #[test]
    fn compute_batch_single_epoch() {
        let mock = MockSpice::new();
        let service = FrameTransformService::new(&mock);
        let source = Frame::body_j2000("earth");
        let target = Frame::new(FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000));
        let batch = service
            .compute_batch(&source, &target, &[42.0], None)
            .unwrap();
        assert_eq!(batch.len(), 1);
    }

    // -----------------------------------------------------------------------
    // FrameAxes::is_time_dependent tests
    // -----------------------------------------------------------------------

    #[test]
    fn axes_time_dependency() {
        assert!(!FrameAxes::Inertial(InertialAxes::J2000).is_time_dependent());
        assert!(!FrameAxes::Inertial(InertialAxes::EclipJ2000).is_time_dependent());
        assert!(!FrameAxes::Unknown.is_time_dependent());

        assert!(FrameAxes::BodyFixed("earth".into()).is_time_dependent());
        assert!(FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh).is_time_dependent());
        assert!(FrameAxes::LocalOrbital(LocalOrbitalType::Vnb).is_time_dependent());
        assert!(
            FrameAxes::Synodic {
                primary: "earth".into(),
                secondary: "moon".into()
            }
            .is_time_dependent()
        );
    }
}
