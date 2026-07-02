//! Standalone orientation (rotation) providers for frame axes.
//!
//! These functions compute the rotation between any [`FrameAxes`] and J2000,
//! extracted from the former `FrameTransformService` private methods so they
//! can be reused without requiring a service instance.

use super::transform::FrameTransform;
use crate::{
    environment::frames::{
        frame::{FrameAxes, InertialAxes, LocalOrbitalType},
        rsw_basis_from_rv, synodic_rotation_matrix, vnb_basis_from_rv,
    },
    math::numerics::math::{mul_mat3, transpose3},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute the rotation FROM the given `axes` TO J2000.
///
/// This is the "upward" direction in the orientation tree: it transforms
/// vectors expressed in `axes` into J2000.
///
/// * `ctx` — required for `Inertial` (non-J2000/ICRF), `BodyFixed`, and
///   `Synodic` axes. Pass `None` only when the axes are J2000/ICRF or
///   `LocalOrbital`.
/// * `spacecraft_state` — required for `LocalOrbital` axes.
pub fn axes_rotation_to_j2000(
    axes: &FrameAxes,
    et: f64,
    ctx: &Context<'_>,
    spacecraft_state: Option<&[f64; 6]>,
) -> LeibnizResult<FrameTransform> {
    match axes {
        FrameAxes::Inertial(ia) => {
            if *ia == InertialAxes::J2000 || *ia == InertialAxes::Icrf {
                return Ok(FrameTransform::identity());
            }
            // Rotation from this inertial frame to J2000
            let m = ctx.spice().sxform(ia.spice_name(), "J2000", et)?;
            Ok(FrameTransform::from_sxform(&m))
        }
        FrameAxes::BodyFixed(body) => {
            let sp = ctx.spice();
            let fixed_frame = sp.validate_body_fixed_frame(body)?;
            let m = sp.sxform(&fixed_frame, "J2000", et)?;
            Ok(FrameTransform::from_sxform(&m))
        }
        FrameAxes::Synodic { primary, secondary } => {
            let (r, r_dot) = synodic_rotation_at(ctx, primary, secondary, et)?;
            // synodic_rotation_matrix rows are the synodic axes in J2000,
            // so R maps J2000->synodic. To go synodic->J2000, use R^T.
            Ok(FrameTransform::from_rotation_with_rate(
                transpose3(r),
                transpose3(r_dot),
            ))
        }
        FrameAxes::LocalOrbital(lot) => {
            let sc = spacecraft_state.ok_or_else(|| {
                LeibnizError::validation(
                    "local orbital frame requires spacecraft_state for axes computation",
                )
            })?;
            let r = local_orbital_basis(*lot, sc);
            // Local orbital basis rows are the LOF axes in J2000 (like synodic).
            // R maps J2000->LOF, so LOF->J2000 is R^T.
            Ok(FrameTransform::from_rotation(transpose3(r)))
        }
        FrameAxes::Unknown => Err(LeibnizError::validation(
            "cannot compute transform for Unknown axes",
        )),
    }
}

/// Compute rotation matrices (axes -> J2000) at multiple epochs.
///
/// For `BodyFixed` axes, uses `pxform_batch` under a single SPICE lock.
/// For `LocalOrbital` axes, `spacecraft_states[i]` supplies the state at `epochs[i]`.
/// For all other axes, loops over [`axes_rotation_to_j2000`].
///
/// # Errors
///
/// Returns [`LeibnizError::validation`] when `spacecraft_states` is `Some` but
/// its length does not match `epochs.len()`; each epoch index is used to key
/// into `spacecraft_states`, so a shorter slice must be rejected rather than
/// indexed out of bounds.
pub fn axes_rotation_to_j2000_batch(
    axes: &FrameAxes,
    epochs: &[f64],
    ctx: &Context<'_>,
    spacecraft_states: Option<&[&[f64; 6]]>,
) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
    if let Some(states) = spacecraft_states {
        if states.len() != epochs.len() {
            return Err(LeibnizError::validation(format!(
                "spacecraft_states length {} does not match epochs length {}",
                states.len(),
                epochs.len()
            )));
        }
    }

    // Body-fixed fast path: pxform_batch under single lock
    if let FrameAxes::BodyFixed(body) = axes {
        let sp = ctx.spice();
        let fixed_frame = sp.validate_body_fixed_frame(body)?;
        // pxform(fixed_frame, "J2000") gives body_fixed->J2000
        return sp.pxform_batch(&fixed_frame, "J2000", epochs);
    }

    // General path
    epochs
        .iter()
        .enumerate()
        .map(|(i, &et)| {
            let sc = spacecraft_states.map(|ss| ss[i]);
            Ok(axes_rotation_to_j2000(axes, et, ctx, sc)?.rotation)
        })
        .collect()
}

/// Compute the rotation FROM J2000 TO the given `axes`.
///
/// This is the inverse of [`axes_rotation_to_j2000`].
pub fn j2000_to_axes_rotation(
    axes: &FrameAxes,
    et: f64,
    ctx: &Context<'_>,
    spacecraft_state: Option<&[f64; 6]>,
) -> LeibnizResult<FrameTransform> {
    axes_rotation_to_j2000(axes, et, ctx, spacecraft_state).map(|xf| xf.inverse())
}

/// Compute the 3x3 rotation matrix from `source` axes to `target` axes.
///
/// Composes source->J2000 with J2000->target internally. Callers never need
/// to know that J2000 is the pivot frame.
pub fn rotation_between(
    source: &FrameAxes,
    target: &FrameAxes,
    et: f64,
    ctx: &Context<'_>,
    spacecraft_state: Option<&[f64; 6]>,
) -> LeibnizResult<[[f64; 3]; 3]> {
    // Short-circuit: same axes
    if source == target {
        return Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }

    let src_to_j2000 = axes_rotation_to_j2000(source, et, ctx, spacecraft_state)?.rotation;
    let tgt_to_j2000 = axes_rotation_to_j2000(target, et, ctx, spacecraft_state)?.rotation;
    // source->target = (target->J2000)^T * (source->J2000)
    //               = J2000->target * source->J2000
    Ok(mul_mat3(transpose3(tgt_to_j2000), src_to_j2000))
}

/// Batch variant of [`rotation_between`].
///
/// For `BodyFixed` target axes, uses `pxform_batch` internally.
///
/// # Errors
///
/// Returns [`LeibnizError::validation`] when `spacecraft_states` is `Some` but
/// its length does not match `epochs.len()`; each epoch index is used to key
/// into `spacecraft_states`, so a length mismatch must be rejected rather than
/// indexed out of bounds.
pub fn rotation_between_batch(
    source: &FrameAxes,
    target: &FrameAxes,
    epochs: &[f64],
    ctx: &Context<'_>,
    spacecraft_states: Option<&[&[f64; 6]]>,
) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
    if let Some(states) = spacecraft_states {
        if states.len() != epochs.len() {
            return Err(LeibnizError::validation(format!(
                "spacecraft_states length {} does not match epochs length {}",
                states.len(),
                epochs.len()
            )));
        }
    }

    if source == target {
        let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        return Ok(vec![id; epochs.len()]);
    }

    // If source is constant (inertial), compute it once
    let src_to_j2000 = axes_rotation_to_j2000(source, 0.0, ctx, None)?.rotation;
    let src_is_constant = !source.is_time_dependent();

    let tgt_to_j2000_batch = axes_rotation_to_j2000_batch(target, epochs, ctx, spacecraft_states)?;

    tgt_to_j2000_batch
        .into_iter()
        .enumerate()
        .map(|(i, tgt_to_j2000)| {
            let s2j = if src_is_constant {
                src_to_j2000
            } else {
                let sc = spacecraft_states.map(|ss| ss[i]);
                axes_rotation_to_j2000(source, epochs[i], ctx, sc)?.rotation
            };
            Ok(mul_mat3(transpose3(tgt_to_j2000), s2j))
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Compute synodic rotation matrix and its time derivative at a single epoch.
///
/// The synodic rotation matrix R maps J2000 -> synodic frame.
/// R_dot is computed via finite differencing at +/-dt.
pub(crate) fn synodic_rotation_at(
    ctx: &Context<'_>,
    primary: &str,
    secondary: &str,
    et: f64,
) -> LeibnizResult<([[f64; 3]; 3], [[f64; 3]; 3])> {
    let p_up = primary.to_uppercase();
    let s_up = secondary.to_uppercase();

    let spice = ctx.spice();
    let p_state = spice.spkezr(&p_up, et, "J2000", "NONE", "SUN")?;
    let s_state = spice.spkezr(&s_up, et, "J2000", "NONE", "SUN")?;

    let p_pos = [p_state[0], p_state[1], p_state[2]];
    let s_pos = [s_state[0], s_state[1], s_state[2]];
    let p_vel = [p_state[3], p_state[4], p_state[5]];
    let s_vel = [s_state[3], s_state[4], s_state[5]];

    let r = synodic_rotation_matrix(p_pos, s_pos, p_vel, s_vel);

    // Finite-difference R_dot: R_dot ~ (R(t+dt) - R(t-dt)) / (2*dt)
    let dt = 60.0; // 60 seconds step for numerical derivative
    let p_fwd = spice.spkezr(&p_up, et + dt, "J2000", "NONE", "SUN")?;
    let s_fwd = spice.spkezr(&s_up, et + dt, "J2000", "NONE", "SUN")?;
    let r_fwd = synodic_rotation_matrix(
        [p_fwd[0], p_fwd[1], p_fwd[2]],
        [s_fwd[0], s_fwd[1], s_fwd[2]],
        [p_fwd[3], p_fwd[4], p_fwd[5]],
        [s_fwd[3], s_fwd[4], s_fwd[5]],
    );

    let p_bwd = spice.spkezr(&p_up, et - dt, "J2000", "NONE", "SUN")?;
    let s_bwd = spice.spkezr(&s_up, et - dt, "J2000", "NONE", "SUN")?;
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
fn local_orbital_basis(lot: LocalOrbitalType, sc_state: &[f64; 6]) -> [[f64; 3]; 3] {
    let r = [sc_state[0], sc_state[1], sc_state[2]];
    let v = [sc_state[3], sc_state[4], sc_state[5]];
    match lot {
        LocalOrbitalType::Lvlh | LocalOrbitalType::Rtn | LocalOrbitalType::Qsw => {
            rsw_basis_from_rv(r, v)
        }
        LocalOrbitalType::Vnb | LocalOrbitalType::Tnw => vnb_basis_from_rv(r, v),
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::{bodies::BodyRegistry, spice::SpiceBackend};

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn context() -> Context<'static> {
        let spice: &'static MockSpice = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        Context::new(spice, bodies)
    }

    #[test]
    fn j2000_to_j2000_is_identity() {
        let axes = FrameAxes::Inertial(InertialAxes::J2000);
        let ctx = context();
        let xf = axes_rotation_to_j2000(&axes, 0.0, &ctx, None).unwrap();
        assert_eq!(
            xf.rotation,
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
        assert!(xf.rotation_rate.is_none());
        assert!(xf.translation.is_none());
    }

    #[test]
    fn icrf_to_j2000_is_identity() {
        let axes = FrameAxes::Inertial(InertialAxes::Icrf);
        let ctx = context();
        let xf = axes_rotation_to_j2000(&axes, 0.0, &ctx, None).unwrap();
        assert_eq!(
            xf.rotation,
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        );
        assert!(xf.rotation_rate.is_none());
        assert!(xf.translation.is_none());
    }

    #[test]
    fn unknown_axes_errors() {
        let axes = FrameAxes::Unknown;
        let ctx = context();
        let result = axes_rotation_to_j2000(&axes, 0.0, &ctx, None);
        assert!(result.is_err());
        let msg = result.unwrap_err().to_string();
        assert!(
            msg.contains("Unknown"),
            "expected 'Unknown' in error: {msg}"
        );
    }

    #[test]
    fn local_orbital_requires_spacecraft_state() {
        let axes = FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh);
        let ctx = context();
        let result = axes_rotation_to_j2000(&axes, 0.0, &ctx, None);
        assert!(result.is_err());
        let msg = result.unwrap_err().to_string();
        assert!(
            msg.contains("spacecraft_state"),
            "expected 'spacecraft_state' in error: {msg}"
        );
    }

    #[test]
    fn batch_j2000_all_identity() {
        let times = [0.0, 100.0, 200.0];
        let ctx = context();
        let result = axes_rotation_to_j2000_batch(
            &FrameAxes::Inertial(InertialAxes::J2000),
            &times,
            &ctx,
            None,
        )
        .unwrap();
        assert_eq!(result.len(), 3);
        for r in &result {
            for i in 0..3 {
                for j in 0..3 {
                    let expected = if i == j { 1.0 } else { 0.0 };
                    assert!((r[i][j] - expected).abs() < 1e-12);
                }
            }
        }
    }

    #[test]
    fn batch_empty_epochs() {
        let ctx = context();
        let result = axes_rotation_to_j2000_batch(
            &FrameAxes::Inertial(InertialAxes::J2000),
            &[],
            &ctx,
            None,
        )
        .unwrap();
        assert!(result.is_empty());
    }

    #[test]
    fn batch_local_orbital_uses_per_epoch_state() {
        let ctx = context();
        let sc1 = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let sc2 = [0.0, 7000.0, 0.0, -7.5, 0.0, 0.0];
        let states: Vec<&[f64; 6]> = vec![&sc1, &sc2];
        let result = axes_rotation_to_j2000_batch(
            &FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
            &[0.0, 100.0],
            &ctx,
            Some(&states),
        )
        .unwrap();
        assert_eq!(result.len(), 2);
        // Different spacecraft states should produce different rotation matrices
        assert!((result[0][0][0] - result[1][0][0]).abs() > 0.1);
    }

    #[test]
    fn rotation_between_same_axes_is_identity() {
        let axes = FrameAxes::Inertial(InertialAxes::J2000);
        let ctx = context();
        let r = rotation_between(&axes, &axes, 0.0, &ctx, None).unwrap();
        for i in 0..3 {
            for j in 0..3 {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!((r[i][j] - expected).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn rotation_between_j2000_and_lvlh() {
        let ctx = context();
        let sc = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let source = FrameAxes::Inertial(InertialAxes::J2000);
        let target = FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh);
        let r = rotation_between(&source, &target, 0.0, &ctx, Some(&sc)).unwrap();
        // Applying to [7000, 0, 0] should give [7000, 0, 0] in LVLH (radial)
        let pos = [7000.0, 0.0, 0.0];
        let result = crate::math::numerics::math::mul_mat3_vec3(r, pos);
        assert!((result[0] - 7000.0).abs() < 1e-6, "radial: {}", result[0]);
        assert!(result[1].abs() < 1e-6, "along-track: {}", result[1]);
        assert!(result[2].abs() < 1e-6, "cross-track: {}", result[2]);
    }

    #[test]
    fn local_orbital_lvlh_produces_rotation() {
        let ctx = context();
        let state: [f64; 6] = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let axes = FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh);
        let xf = axes_rotation_to_j2000(&axes, 0.0, &ctx, Some(&state)).unwrap();

        // Should be a pure rotation (no rate, no translation)
        assert!(xf.rotation_rate.is_none());
        assert!(xf.translation.is_none());

        // Should NOT be identity (the orbital basis differs from J2000)
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert_ne!(
            xf.rotation, identity,
            "LVLH rotation should not be identity"
        );

        // Verify orthogonality: R * R^T = I
        let rt = transpose3(xf.rotation);
        let product = crate::math::numerics::math::mul_mat3(xf.rotation, rt);
        for i in 0..3 {
            for j in 0..3 {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (product[i][j] - expected).abs() < 1e-12,
                    "R*R^T[{i}][{j}] = {} (expected {expected})",
                    product[i][j]
                );
            }
        }
    }
}
