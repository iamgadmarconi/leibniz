use crate::{
    dynamics::dynamics::perturbations::AccelDiagnostics,
    environment::frames::{
        Frame, FrameBundle,
        frame::{FrameAxes, InertialAxes},
    },
    math::numerics::{
        interpolation::interp_vector_at,
        math::{mul_mat3_vec3, sub3},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Batch entry point
// ---------------------------------------------------------------------------

/// Shared context for a batch of acceleration diagnostics reframe operations.
///
/// Rotation matrices depend on the frame and body ephemeris (or the
/// reference trajectory for LVLH), **not** on per-spacecraft diagnostics.
/// The batch function computes them once and applies to every trajectory.
pub(crate) struct BatchAccelReframeRequest<'a> {
    pub frame: &'a Frame,
    pub body_ephemeris: &'a FrameBundle,
    pub ephemeris_times: &'a [f64],
    /// Per-trajectory diagnostics (``None`` if a spacecraft had diagnostics
    /// disabled).  The rotation is applied independently to each non-``None``
    /// entry using the shared rotation matrices.
    pub diagnostics_list: &'a [Option<AccelDiagnostics>],
    /// Reference spacecraft trajectory states -- used only for LVLH, where the
    /// reference spacecraft defines the frame orientation for all others.
    pub reference_states: Option<&'a [Vec<f64>]>,
    pub reference_times: Option<&'a [f64]>,
}

/// Reframe acceleration diagnostics for N spacecraft in one call.
///
/// Rotation matrices are computed **once** from the shared frame context
/// (body ephemeris for most frames, reference trajectory for LVLH).  They
/// are then applied identically to every spacecraft's diagnostics.
///
/// Each spacecraft may have different sample times (e.g. different adaptive
/// step sizes), so matrices are computed per unique sample-time set.  In
/// practice most simulations share a single set.
pub(crate) fn batch_reframe_accel_diagnostics(
    ctx: &Context<'_>,
    request: &BatchAccelReframeRequest<'_>,
) -> LeibnizResult<Vec<Option<AccelDiagnostics>>> {
    // Identity frames: clone everything unchanged.
    if is_identity_frame(request.frame) {
        return Ok(request.diagnostics_list.iter().map(|d| d.clone()).collect());
    }

    // For the common case where all trajectories share the same diagnostic
    // sample times, compute rotation matrices once.  If any trajectory has
    // different sample times, fall back to per-trajectory computation.
    //
    // Collect the unique sample-time slices (by pointer equality first,
    // then by value).
    let first_diag = request.diagnostics_list.iter().find_map(|d| d.as_ref());
    let Some(first) = first_diag else {
        // All None -- nothing to reframe.
        return Ok(request.diagnostics_list.iter().map(|d| d.clone()).collect());
    };

    let shared_times = &first.sample_times;
    let all_share_times = request.diagnostics_list.iter().all(|d| {
        d.as_ref()
            .map_or(true, |diag| diag.sample_times == *shared_times)
    });

    if all_share_times {
        // Fast path: one set of rotation matrices for all trajectories.
        let rotations = compute_rotation_matrices(
            ctx,
            request.frame,
            request.body_ephemeris,
            request.ephemeris_times,
            shared_times,
            request.reference_states,
            request.reference_times,
        )?;
        request
            .diagnostics_list
            .iter()
            .map(|d| {
                d.as_ref()
                    .map(|diag| apply_rotations(diag, &rotations))
                    .transpose()
            })
            .collect()
    } else {
        // Slow path: per-trajectory rotation matrices.
        request
            .diagnostics_list
            .iter()
            .map(|d| {
                let Some(diag) = d else {
                    return Ok(None);
                };
                let rotations = compute_rotation_matrices(
                    ctx,
                    request.frame,
                    request.body_ephemeris,
                    request.ephemeris_times,
                    &diag.sample_times,
                    request.reference_states,
                    request.reference_times,
                )?;
                Ok(Some(apply_rotations(diag, &rotations)?))
            })
            .collect()
    }
}

// ---------------------------------------------------------------------------
// Constant SPICE frame rotation (single pxform call)
// ---------------------------------------------------------------------------

/// Rotate all acceleration vectors using a constant rotation matrix.
///
/// Computes the 3×3 rotation from `from_axes` to `to_axes` at `epoch_et`
/// once via [`orientation::rotation_between`], then applies it to every
/// sample in the diagnostics.  This is the right tool for fixed-orientation
/// frame pairs (e.g. J2000 → ECLIPJ2000).
pub(crate) fn reframe_accel_constant(
    ctx: &Context<'_>,
    diagnostics: &AccelDiagnostics,
    from_axes: &FrameAxes,
    to_axes: &FrameAxes,
    epoch_et: f64,
) -> LeibnizResult<AccelDiagnostics> {
    if diagnostics.sample_times.is_empty()
        || diagnostics.term_ids.is_empty()
        || diagnostics.values_flat.is_empty()
    {
        return Ok(diagnostics.clone());
    }
    let rot = crate::environment::frames::orientation::rotation_between(
        from_axes, to_axes, epoch_et, ctx, None,
    )?;
    let n_samples = diagnostics.sample_times.len();
    let rotations = vec![rot; n_samples];
    apply_rotations(diagnostics, &rotations)
}

// ---------------------------------------------------------------------------
// Single-trajectory entry point (thin wrapper)
// ---------------------------------------------------------------------------

/// Input context for reframing a single trajectory's acceleration diagnostics.
pub(crate) struct AccelReframeContext<'a> {
    pub diagnostics: &'a AccelDiagnostics,
    pub frame: &'a Frame,
    pub body_ephemeris: &'a FrameBundle,
    pub ephemeris_times: &'a [f64],
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub trajectory_times: Option<&'a [f64]>,
}

/// Rotate a single trajectory's acceleration diagnostics into the target frame.
pub(crate) fn reframe_accel_diagnostics(
    ctx: &Context<'_>,
    reframe_ctx: &AccelReframeContext<'_>,
) -> LeibnizResult<AccelDiagnostics> {
    let diag = reframe_ctx.diagnostics;
    if diag.sample_times.is_empty() || diag.term_ids.is_empty() || diag.values_flat.is_empty() {
        return Ok(diag.clone());
    }

    if is_identity_frame(reframe_ctx.frame) {
        return Ok(diag.clone());
    }

    let rotations = compute_rotation_matrices(
        ctx,
        reframe_ctx.frame,
        reframe_ctx.body_ephemeris,
        reframe_ctx.ephemeris_times,
        &diag.sample_times,
        reframe_ctx.trajectory_states,
        reframe_ctx.trajectory_times,
    )?;
    apply_rotations(diag, &rotations)
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Whether this frame is the propagation frame (ECLIPJ2000) and needs no rotation.
fn is_identity_frame(frame: &Frame) -> bool {
    matches!(frame.axes, FrameAxes::Inertial(InertialAxes::EclipJ2000))
}

// ---------------------------------------------------------------------------
// Rotation matrix computation (shared by single and batch paths)
// ---------------------------------------------------------------------------

/// Compute rotation matrices from ECLIPJ2000 (the propagation frame) to the
/// target display frame at the given diagnostic sample times.
///
/// Accelerations during propagation are computed in ECLIPJ2000 (see
/// `dynamics/n_body.rs`).  Every arm must produce rotations FROM ECLIPJ2000
/// TO the target frame.
fn compute_rotation_matrices(
    ctx: &Context<'_>,
    frame: &Frame,
    body_ephemeris: &FrameBundle,
    ephemeris_times: &[f64],
    diag_times: &[f64],
    reference_states: Option<&[Vec<f64>]>,
    reference_times: Option<&[f64]>,
) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
    let source_axes = FrameAxes::Inertial(InertialAxes::EclipJ2000);

    // Fast path: ECLIPJ2000 is the propagation frame — identity.
    // (Also handled by rotation_between's short-circuit, but avoids SPICE requirement.)
    if source_axes == frame.axes {
        return Ok(vec![
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            diag_times.len()
        ]);
    }

    // For LocalOrbital: pre-extract interpolation arrays from the reference
    // trajectory and body ephemeris so we can compute the relative spacecraft
    // state at each diagnostic time.
    let lo_context = if let FrameAxes::LocalOrbital(_) = &frame.axes {
        let reference_body = frame.origin.body_name().ok_or_else(|| {
            LeibnizError::ValueError("local orbital frame requires a reference body".into())
        })?;
        let ref_states = reference_states.ok_or_else(|| {
            LeibnizError::ValueError(
                "local orbital accel reframe requires reference trajectory states".into(),
            )
        })?;
        let ref_times = reference_times.ok_or_else(|| {
            LeibnizError::ValueError(
                "local orbital accel reframe requires reference trajectory times".into(),
            )
        })?;
        let ref_positions = body_ephemeris
            .body_positions(reference_body)
            .ok_or_else(|| {
                LeibnizError::ValueError(format!(
                    "reference body '{reference_body}' not in cached ephemeris"
                ))
            })?;
        let ref_velocities = body_ephemeris.body_velocities(reference_body);
        let sc_positions: Vec<[f64; 3]> = ref_states.iter().map(|s| [s[0], s[1], s[2]]).collect();
        let sc_velocities: Vec<[f64; 3]> = ref_states
            .iter()
            .map(|s| {
                if s.len() >= 6 {
                    [s[3], s[4], s[5]]
                } else {
                    [0.0; 3]
                }
            })
            .collect();
        Some((
            sc_positions,
            sc_velocities,
            ref_positions,
            ref_velocities,
            ref_times,
            ephemeris_times,
        ))
    } else {
        None
    };

    diag_times
        .iter()
        .map(|&t| {
            // For LocalOrbital, compute the relative spacecraft state via
            // interpolation (spacecraft minus reference body).
            let sc_state_buf;
            let sc_state = if let Some((
                sc_pos_arr,
                sc_vel_arr,
                body_pos_arr,
                body_vel_opt,
                traj_times,
                eph_times,
            )) = &lo_context
            {
                let sc_pos = interp_vector_at(sc_pos_arr, traj_times, t);
                let sc_vel = interp_vector_at(sc_vel_arr, traj_times, t);
                let ref_pos = interp_vector_at(body_pos_arr, eph_times, t);
                let ref_vel = body_vel_opt
                    .map(|v| interp_vector_at(v, eph_times, t))
                    .unwrap_or([0.0; 3]);
                let rel_pos = sub3(sc_pos, ref_pos);
                let rel_vel = sub3(sc_vel, ref_vel);
                sc_state_buf = [
                    rel_pos[0], rel_pos[1], rel_pos[2], rel_vel[0], rel_vel[1], rel_vel[2],
                ];
                Some(&sc_state_buf)
            } else {
                None
            };

            crate::environment::frames::orientation::rotation_between(
                &source_axes,
                &frame.axes,
                t,
                ctx,
                sc_state,
            )
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Rotation application
// ---------------------------------------------------------------------------

/// Apply per-sample rotation matrices to all acceleration 3-vectors.
///
/// Layout of `values_flat`: for sample `i`, term `j` the offset is
/// `(i * n_terms + j) * 3`.  Each rotation matrix is shared across all
/// terms at the same sample index.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] when `diag.values_flat.len()` does not
/// equal `sample_times.len() * term_ids.len() * 3`. `AccelDiagnostics` has
/// all-public fields and no enforced invariant tying these lengths together, so
/// a caller-constructed diagnostics with a mismatched buffer is validated here
/// rather than triggering an out-of-bounds slice index.
fn apply_rotations(
    diag: &AccelDiagnostics,
    rotations: &[[[f64; 3]; 3]],
) -> LeibnizResult<AccelDiagnostics> {
    let n_terms = diag.term_ids.len();
    let n_samples = diag.sample_times.len();
    let expected_len = n_samples * n_terms * 3;
    if diag.values_flat.len() != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "AccelDiagnostics values_flat length {} does not match sample_times ({}) * term_ids ({}) * 3 = {}",
            diag.values_flat.len(),
            n_samples,
            n_terms,
            expected_len
        )));
    }

    let mut values_flat = Vec::with_capacity(diag.values_flat.len());

    for (i, rotation) in rotations.iter().enumerate().take(n_samples) {
        for j in 0..n_terms {
            let offset = (i * n_terms + j) * 3;
            let accel = [
                diag.values_flat[offset],
                diag.values_flat[offset + 1],
                diag.values_flat[offset + 2],
            ];
            let rotated = mul_mat3_vec3(*rotation, accel);
            values_flat.extend_from_slice(&rotated);
        }
    }

    Ok(AccelDiagnostics {
        sample_times: diag.sample_times.clone(),
        term_ids: diag.term_ids.clone(),
        values_flat,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, frames::frame::FrameOrigin, spice::SpiceBackend},
        math::numerics::math::norm3,
        runtime::errors::LeibnizResult,
    };

    fn make_diagnostics(
        sample_times: Vec<f64>,
        term_ids: Vec<String>,
        values_flat: Vec<f64>,
    ) -> AccelDiagnostics {
        AccelDiagnostics {
            sample_times,
            term_ids,
            values_flat,
        }
    }

    /// Mock SPICE backend for synodic tests.
    ///
    /// `spkezr` returns states such that EARTH is at [1, 0, 0] (vel [0, 1, 0])
    /// and SUN is at the origin, giving a synodic x-axis along +x with angular
    /// momentum along +z.  The result is a non-trivial but deterministic
    /// rotation.
    struct SynodicMockSpice;
    impl SpiceBackend for SynodicMockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _body: &str) -> LeibnizResult<String> {
            Ok(String::new())
        }
        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            // Identity rotation (tests don't distinguish ECLIPJ2000 from J2000)
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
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
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            match target {
                "EARTH" => Ok([1.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
                "SUN" => Ok([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                other => Err(LeibnizError::ValueError(format!(
                    "unknown body '{other}' in mock"
                ))),
            }
        }
    }

    fn domain_context() -> Context<'static> {
        let spice: &'static SynodicMockSpice = Box::leak(Box::new(SynodicMockSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        Context::new(spice, bodies)
    }

    #[test]
    fn identity_for_eclipj2000() {
        let domain_ctx = domain_context();
        let diag = make_diagnostics(
            vec![0.0, 1.0],
            vec!["total".into()],
            vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        );
        let bundle = FrameBundle::new(vec![]).unwrap();
        // ECLIPJ2000 is the propagation frame — identity, no SPICE needed
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::environment::frames::frame::InertialAxes::EclipJ2000),
        );
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(&domain_ctx, &ctx).unwrap();
        assert_eq!(result.values_flat, diag.values_flat);
    }

    #[test]
    fn j2000_inertial_uses_obliquity_rotation() {
        let domain_ctx = domain_context();
        let diag = make_diagnostics(vec![0.0], vec!["total".into()], vec![1.0, 0.0, 0.0]);
        let bundle = FrameBundle::new(vec![]).unwrap();
        // J2000 is NOT the propagation frame — needs ECLIPJ2000→J2000 rotation
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::environment::frames::frame::InertialAxes::J2000),
        );
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(&domain_ctx, &ctx).unwrap();
        // Mock pxform returns identity, so values unchanged
        assert_eq!(result.values_flat, diag.values_flat);
    }

    #[test]
    fn batch_identity_clones_all() {
        let domain_ctx = domain_context();
        let d1 = make_diagnostics(vec![0.0], vec!["a".into()], vec![1.0, 2.0, 3.0]);
        let d2 = make_diagnostics(vec![0.0], vec!["a".into()], vec![4.0, 5.0, 6.0]);
        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::environment::frames::frame::InertialAxes::EclipJ2000),
        );
        let req = BatchAccelReframeRequest {
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            diagnostics_list: &[Some(d1.clone()), None, Some(d2.clone())],
            reference_states: None,
            reference_times: None,
        };
        let results = batch_reframe_accel_diagnostics(&domain_ctx, &req).unwrap();
        assert_eq!(results.len(), 3);
        assert_eq!(results[0].as_ref().unwrap().values_flat, d1.values_flat);
        assert!(results[1].is_none());
        assert_eq!(results[2].as_ref().unwrap().values_flat, d2.values_flat);
    }

    #[test]
    fn batch_shared_times_computes_once() {
        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Synodic {
                primary: "earth".into(),
                secondary: "sun".into(),
            },
        );
        let times = [100.0];

        let d1 = make_diagnostics(vec![100.0], vec!["a".into()], vec![1.0, 0.0, 0.0]);
        let d2 = make_diagnostics(vec![100.0], vec!["a".into()], vec![0.0, 1.0, 0.0]);
        let req = BatchAccelReframeRequest {
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &times,
            diagnostics_list: &[Some(d1), Some(d2)],
            reference_states: None,
            reference_times: None,
        };
        let domain_ctx = domain_context();
        let results = batch_reframe_accel_diagnostics(&domain_ctx, &req).unwrap();
        assert_eq!(results.len(), 2);
        // Both should be rotated; norms preserved
        let n1 = norm3([
            results[0].as_ref().unwrap().values_flat[0],
            results[0].as_ref().unwrap().values_flat[1],
            results[0].as_ref().unwrap().values_flat[2],
        ]);
        let n2 = norm3([
            results[1].as_ref().unwrap().values_flat[0],
            results[1].as_ref().unwrap().values_flat[1],
            results[1].as_ref().unwrap().values_flat[2],
        ]);
        assert!((n1 - 1.0).abs() < 1e-12);
        assert!((n2 - 1.0).abs() < 1e-12);
    }

    #[test]
    fn rotation_preserves_norm() {
        let diag = make_diagnostics(vec![100.0], vec!["total".into()], vec![3.0, 4.0, 5.0]);
        let orig_norm = norm3([3.0, 4.0, 5.0]);

        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Synodic {
                primary: "earth".into(),
                secondary: "sun".into(),
            },
        );
        let times = [100.0];
        let domain_ctx = domain_context();
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &times,
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(&domain_ctx, &ctx).unwrap();
        let rotated_norm = norm3([
            result.values_flat[0],
            result.values_flat[1],
            result.values_flat[2],
        ]);
        assert!((rotated_norm - orig_norm).abs() < 1e-12);
    }

    #[test]
    fn apply_rotations_known_angle() {
        let diag = make_diagnostics(vec![0.0], vec!["a".into()], vec![1.0, 0.0, 0.0]);
        let rotations = vec![[[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]];
        let result = apply_rotations(&diag, &rotations).unwrap();
        assert!((result.values_flat[0] - 0.0).abs() < 1e-12);
        assert!((result.values_flat[1] - 1.0).abs() < 1e-12);
        assert!((result.values_flat[2] - 0.0).abs() < 1e-12);
    }

    #[test]
    fn empty_diagnostics_returns_clone() {
        let domain_ctx = domain_context();
        let diag = make_diagnostics(vec![], vec![], vec![]);
        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::environment::frames::frame::InertialAxes::J2000),
        );
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(&domain_ctx, &ctx).unwrap();
        assert!(result.values_flat.is_empty());
    }

    #[test]
    fn multiple_terms_per_sample() {
        let diag = make_diagnostics(
            vec![0.0],
            vec!["gravity".into(), "drag".into()],
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        );
        let identity = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let result = apply_rotations(&diag, &identity).unwrap();
        assert_eq!(result.values_flat, diag.values_flat);
    }

    #[test]
    fn constant_rotates_all_samples() {
        // J2000 → ECLIPJ2000 is a constant obliquity rotation.
        // rotation_between calls axes_rotation_to_j2000 which uses sxform,
        // so the mock must implement sxform.
        //
        // rotation_between(J2000, ECLIPJ2000) = transpose(eclip_to_j2000) * I
        // We want the result to be Rz(90°), so sxform must return R^T in upper-left.
        struct MockSpice;
        impl SpiceBackend for MockSpice {
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, _body: &str) -> LeibnizResult<String> {
                Ok(String::new())
            }
            fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                unimplemented!()
            }
            fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
                // Upper-left 3x3 = transpose of Rz(90°), so rotation_between
                // produces Rz(90°) after transposing.
                let r_t = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
                let mut m = [[0.0f64; 6]; 6];
                for i in 0..3 {
                    for j in 0..3 {
                        m[i][j] = r_t[i][j];
                        m[i + 3][j + 3] = r_t[i][j];
                    }
                }
                Ok(m)
            }
            fn spkezr(
                &self,
                _target: &str,
                _et: f64,
                _frame: &str,
                _abcorr: &str,
                _observer: &str,
            ) -> LeibnizResult<[f64; 6]> {
                unimplemented!()
            }
        }

        let diag = make_diagnostics(
            vec![0.0, 1.0],
            vec!["total".into()],
            vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        );

        let from = FrameAxes::Inertial(InertialAxes::J2000);
        let to = FrameAxes::Inertial(InertialAxes::EclipJ2000);
        let bodies = BodyRegistry::new();
        let domain_ctx = Context::new(&MockSpice, &bodies);
        let result = reframe_accel_constant(&domain_ctx, &diag, &from, &to, 0.0).unwrap();

        // [1,0,0] rotated 90 degrees about Z => [0,1,0]
        assert!((result.values_flat[0]).abs() < 1e-12);
        assert!((result.values_flat[1] - 1.0).abs() < 1e-12);
        assert!((result.values_flat[2]).abs() < 1e-12);

        // [0,1,0] rotated 90 degrees about Z => [-1,0,0]
        assert!((result.values_flat[3] + 1.0).abs() < 1e-12);
        assert!((result.values_flat[4]).abs() < 1e-12);
        assert!((result.values_flat[5]).abs() < 1e-12);
    }

    #[test]
    fn synodic_requires_successful_spice_lookup() {
        struct FailingSpice;
        impl SpiceBackend for FailingSpice {
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, _body: &str) -> LeibnizResult<String> {
                Ok(String::new())
            }
            fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            }
            fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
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
                Err(LeibnizError::runtime("spice lookup failed"))
            }
        }

        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Synodic {
                primary: "earth".into(),
                secondary: "sun".into(),
            },
        );
        let diag = make_diagnostics(vec![0.0], vec!["a".into()], vec![1.0, 0.0, 0.0]);
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[0.0],
            trajectory_states: None,
            trajectory_times: None,
        };
        let spice: &'static FailingSpice = Box::leak(Box::new(FailingSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        let failing_ctx = Context::new(spice, bodies);
        let result = reframe_accel_diagnostics(&failing_ctx, &ctx);
        assert!(result.is_err());
    }
}
