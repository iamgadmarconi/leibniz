use crate::{
    dynamics::perturbations::AccelDiagnostics,
    errors::{LeibnizError, LeibnizResult},
    frames::{
        Frame, FrameBundle,
        frame::{FrameAxes, LocalOrbitalType},
        rsw_basis_from_rv, vnb_basis_from_rv,
    },
    numerics::{
        interpolation::interp_vector_at,
        math::{mul_mat3, mul_mat3_vec3, sub3, transpose3},
    },
    spice::SpiceBackend,
};

// ---------------------------------------------------------------------------
// Batch entry point
// ---------------------------------------------------------------------------

/// Shared context for a batch of acceleration diagnostics reframe operations.
///
/// Rotation matrices depend on the frame and body ephemeris (or the
/// reference trajectory for LVLH), **not** on per-spacecraft diagnostics.
/// The batch function computes them once and applies to every trajectory.
pub struct BatchAccelReframeRequest<'a> {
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
pub fn batch_reframe_accel_diagnostics(
    spice: Option<&dyn SpiceBackend>,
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
            spice,
            request.frame,
            request.body_ephemeris,
            request.ephemeris_times,
            shared_times,
            request.reference_states,
            request.reference_times,
        )?;
        Ok(request
            .diagnostics_list
            .iter()
            .map(|d| d.as_ref().map(|diag| apply_rotations(diag, &rotations)))
            .collect())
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
                    spice,
                    request.frame,
                    request.body_ephemeris,
                    request.ephemeris_times,
                    &diag.sample_times,
                    request.reference_states,
                    request.reference_times,
                )?;
                Ok(Some(apply_rotations(diag, &rotations)))
            })
            .collect()
    }
}

// ---------------------------------------------------------------------------
// Constant SPICE frame rotation (single pxform call)
// ---------------------------------------------------------------------------

/// Rotate all acceleration vectors using a constant SPICE rotation matrix.
///
/// Computes the 3x3 rotation from `from_frame` to `to_frame` at `epoch_et`
/// once, then applies it to every sample in the diagnostics.  This is the
/// right tool for fixed-orientation frame pairs (e.g. J2000 -> ECLIPJ2000).
pub fn reframe_accel_spice_constant(
    spice: &dyn SpiceBackend,
    diagnostics: &AccelDiagnostics,
    from_frame: &str,
    to_frame: &str,
    epoch_et: f64,
) -> LeibnizResult<AccelDiagnostics> {
    if diagnostics.sample_times.is_empty()
        || diagnostics.term_ids.is_empty()
        || diagnostics.values_flat.is_empty()
    {
        return Ok(diagnostics.clone());
    }
    let rot = spice.pxform(from_frame, to_frame, epoch_et)?;
    let n_samples = diagnostics.sample_times.len();
    let rotations = vec![rot; n_samples];
    Ok(apply_rotations(diagnostics, &rotations))
}

// ---------------------------------------------------------------------------
// Single-trajectory entry point (thin wrapper)
// ---------------------------------------------------------------------------

/// Input context for reframing a single trajectory's acceleration diagnostics.
pub struct AccelReframeContext<'a> {
    pub diagnostics: &'a AccelDiagnostics,
    pub frame: &'a Frame,
    pub body_ephemeris: &'a FrameBundle,
    pub ephemeris_times: &'a [f64],
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub trajectory_times: Option<&'a [f64]>,
}

/// Rotate a single trajectory's acceleration diagnostics into the target frame.
pub fn reframe_accel_diagnostics(
    spice: Option<&dyn SpiceBackend>,
    ctx: &AccelReframeContext<'_>,
) -> LeibnizResult<AccelDiagnostics> {
    let diag = ctx.diagnostics;
    if diag.sample_times.is_empty() || diag.term_ids.is_empty() || diag.values_flat.is_empty() {
        return Ok(diag.clone());
    }

    if is_identity_frame(ctx.frame) {
        return Ok(diag.clone());
    }

    let rotations = compute_rotation_matrices(
        spice,
        ctx.frame,
        ctx.body_ephemeris,
        ctx.ephemeris_times,
        &diag.sample_times,
        ctx.trajectory_states,
        ctx.trajectory_times,
    )?;
    Ok(apply_rotations(diag, &rotations))
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Whether this frame is the propagation frame (ECLIPJ2000) and needs no rotation.
fn is_identity_frame(frame: &Frame) -> bool {
    use crate::frames::frame::InertialAxes;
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
    spice: Option<&dyn SpiceBackend>,
    frame: &Frame,
    body_ephemeris: &FrameBundle,
    ephemeris_times: &[f64],
    diag_times: &[f64],
    reference_states: Option<&[Vec<f64>]>,
    reference_times: Option<&[f64]>,
) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
    match (&frame.origin, &frame.axes) {
        // Inertial frames: ECLIPJ2000→target rotation (constant).
        (_, FrameAxes::Inertial(ia)) => {
            use crate::frames::frame::InertialAxes;
            if *ia == InertialAxes::EclipJ2000 {
                // Same as propagation frame: identity
                return Ok(vec![
                    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                    diag_times.len()
                ]);
            }
            // Constant rotation ECLIPJ2000→target (e.g. J2000 obliquity)
            let sp = spice.ok_or_else(|| {
                LeibnizError::Runtime(
                    "non-ECLIPJ2000 inertial accel reframe requires SPICE backend".into(),
                )
            })?;
            let rot = sp.pxform("ECLIPJ2000", ia.spice_name(), 0.0)?;
            Ok(vec![rot; diag_times.len()])
        }

        // CR3BP synodic and body-orbital rotating: orientation module gives
        // synodic→J2000.  We need ECLIPJ2000→synodic, so compose:
        //   ECLIPJ2000→J2000  (constant obliquity, from SPICE)
        //   J2000→synodic     (inverse of orientation module output)
        (_, FrameAxes::Synodic { .. }) => {
            let sp = spice.ok_or_else(|| {
                LeibnizError::Runtime(
                    "synodic accel reframe requires SPICE backend".into(),
                )
            })?;
            // Constant rotation ECLIPJ2000→J2000 (time-independent obliquity)
            let eclip_to_j2000 = sp.pxform("ECLIPJ2000", "J2000", 0.0)?;
            diag_times
                .iter()
                .map(|&t| {
                    let xf = crate::frames::orientation::axes_rotation_to_j2000(
                        &frame.axes, t, Some(sp), None,
                    )?;
                    // xf.rotation: synodic→J2000.  Transpose: J2000→synodic.
                    let j2000_to_synodic = transpose3(xf.rotation);
                    // Compose: ECLIPJ2000→synodic = J2000→synodic * ECLIPJ2000→J2000
                    Ok(mul_mat3(j2000_to_synodic, eclip_to_j2000))
                })
                .collect()
        }

        // Body fixed rotating.
        (_, FrameAxes::BodyFixed(_)) => {
            let reference_body = frame.origin.body_name().ok_or_else(|| {
                LeibnizError::ValueError("body_fixed_rotating requires a reference body".into())
            })?;
            let spice = spice.ok_or_else(|| {
                LeibnizError::Runtime(
                    "body_fixed_rotating accel reframe requires SPICE backend".into(),
                )
            })?;
            spice.load_kernels()?;
            let fixed_frame = spice.validate_body_fixed_frame(reference_body)?;
            spice.pxform_batch("ECLIPJ2000", &fixed_frame, diag_times)
        }

        // Local orbital: LVLH/RTN use RSW basis, VNB uses VNB basis.
        (_, FrameAxes::LocalOrbital(lot)) => {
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
            let basis_fn: fn([f64; 3], [f64; 3]) -> [[f64; 3]; 3] = match lot {
                LocalOrbitalType::Lvlh | LocalOrbitalType::Rtn | LocalOrbitalType::Qsw => {
                    rsw_basis_from_rv
                }
                LocalOrbitalType::Vnb | LocalOrbitalType::Tnw => vnb_basis_from_rv,
            };
            compute_local_orbital_accel_matrices(
                reference_body,
                body_ephemeris,
                ephemeris_times,
                ref_states,
                ref_times,
                diag_times,
                basis_fn,
            )
        }

        (origin, axes) => Err(LeibnizError::validation(format!(
            "unsupported frame combination for accel reframe: origin={origin}, axes={axes}"
        ))),
    }
}

// ---------------------------------------------------------------------------
// Rotation application
// ---------------------------------------------------------------------------

/// Apply per-sample rotation matrices to all acceleration 3-vectors.
///
/// Layout of `values_flat`: for sample `i`, term `j` the offset is
/// `(i * n_terms + j) * 3`.  Each rotation matrix is shared across all
/// terms at the same sample index.
fn apply_rotations(diag: &AccelDiagnostics, rotations: &[[[f64; 3]; 3]]) -> AccelDiagnostics {
    let n_terms = diag.term_ids.len();
    let n_samples = diag.sample_times.len();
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

    AccelDiagnostics {
        sample_times: diag.sample_times.clone(),
        term_ids: diag.term_ids.clone(),
        values_flat,
    }
}

// ---------------------------------------------------------------------------
// Per-frame rotation matrix computation
// ---------------------------------------------------------------------------

fn compute_local_orbital_accel_matrices(
    reference_body: &str,
    body_ephemeris: &FrameBundle,
    ephemeris_times: &[f64],
    trajectory_states: &[Vec<f64>],
    trajectory_times: &[f64],
    diag_times: &[f64],
    basis_fn: fn([f64; 3], [f64; 3]) -> [[f64; 3]; 3],
) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
    let ref_positions = body_ephemeris
        .body_positions(reference_body)
        .ok_or_else(|| {
            LeibnizError::ValueError(format!(
                "reference body '{reference_body}' not in cached ephemeris"
            ))
        })?;
    let ref_velocities = body_ephemeris.body_velocities(reference_body);

    let sc_positions: Vec<[f64; 3]> = trajectory_states
        .iter()
        .map(|s| [s[0], s[1], s[2]])
        .collect();
    let sc_velocities: Vec<[f64; 3]> = trajectory_states
        .iter()
        .map(|s| {
            if s.len() >= 6 {
                [s[3], s[4], s[5]]
            } else {
                [0.0; 3]
            }
        })
        .collect();

    Ok(diag_times
        .iter()
        .map(|&t| {
            let sc_pos = interp_vector_at(&sc_positions, trajectory_times, t);
            let sc_vel = interp_vector_at(&sc_velocities, trajectory_times, t);
            let ref_pos = interp_vector_at(ref_positions, ephemeris_times, t);
            let ref_vel = ref_velocities
                .map(|v| interp_vector_at(v, ephemeris_times, t))
                .unwrap_or([0.0; 3]);

            let rel_pos = sub3(sc_pos, ref_pos);
            let rel_vel = sub3(sc_vel, ref_vel);
            basis_fn(rel_pos, rel_vel)
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{errors::LeibnizResult, frames::frame::FrameOrigin, numerics::math::norm3};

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

    #[test]
    fn identity_for_eclipj2000() {
        let diag = make_diagnostics(
            vec![0.0, 1.0],
            vec!["total".into()],
            vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        );
        let bundle = FrameBundle::new(vec![]).unwrap();
        // ECLIPJ2000 is the propagation frame — identity, no SPICE needed
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::frames::frame::InertialAxes::EclipJ2000),
        );
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(None, &ctx).unwrap();
        assert_eq!(result.values_flat, diag.values_flat);
    }

    #[test]
    fn j2000_inertial_uses_obliquity_rotation() {
        let diag = make_diagnostics(
            vec![0.0],
            vec!["total".into()],
            vec![1.0, 0.0, 0.0],
        );
        let bundle = FrameBundle::new(vec![]).unwrap();
        // J2000 is NOT the propagation frame — needs ECLIPJ2000→J2000 rotation
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::frames::frame::InertialAxes::J2000),
        );
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            trajectory_states: None,
            trajectory_times: None,
        };
        // Without SPICE, should error (need pxform for obliquity)
        assert!(reframe_accel_diagnostics(None, &ctx).is_err());
        // With mock SPICE (identity pxform), should succeed
        let mock = SynodicMockSpice;
        let result = reframe_accel_diagnostics(Some(&mock), &ctx).unwrap();
        // Mock pxform returns identity, so values unchanged
        assert_eq!(result.values_flat, diag.values_flat);
    }

    #[test]
    fn batch_identity_clones_all() {
        let d1 = make_diagnostics(vec![0.0], vec!["a".into()], vec![1.0, 2.0, 3.0]);
        let d2 = make_diagnostics(vec![0.0], vec!["a".into()], vec![4.0, 5.0, 6.0]);
        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::frames::frame::InertialAxes::EclipJ2000),
        );
        let req = BatchAccelReframeRequest {
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            diagnostics_list: &[Some(d1.clone()), None, Some(d2.clone())],
            reference_states: None,
            reference_times: None,
        };
        let results = batch_reframe_accel_diagnostics(None, &req).unwrap();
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
        let mock = SynodicMockSpice;
        let results = batch_reframe_accel_diagnostics(Some(&mock), &req).unwrap();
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
        let mock = SynodicMockSpice;
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &times,
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(Some(&mock), &ctx).unwrap();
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
        let result = apply_rotations(&diag, &rotations);
        assert!((result.values_flat[0] - 0.0).abs() < 1e-12);
        assert!((result.values_flat[1] - 1.0).abs() < 1e-12);
        assert!((result.values_flat[2] - 0.0).abs() < 1e-12);
    }

    #[test]
    fn empty_diagnostics_returns_clone() {
        let diag = make_diagnostics(vec![], vec![], vec![]);
        let bundle = FrameBundle::new(vec![]).unwrap();
        let frame = Frame::new(
            FrameOrigin::Sun,
            FrameAxes::Inertial(crate::frames::frame::InertialAxes::J2000),
        );
        let ctx = AccelReframeContext {
            diagnostics: &diag,
            frame: &frame,
            body_ephemeris: &bundle,
            ephemeris_times: &[],
            trajectory_states: None,
            trajectory_times: None,
        };
        let result = reframe_accel_diagnostics(None, &ctx).unwrap();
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
        let result = apply_rotations(&diag, &identity);
        assert_eq!(result.values_flat, diag.values_flat);
    }

    #[test]
    fn spice_constant_rotates_all_samples() {
        struct MockSpice;
        impl SpiceBackend for MockSpice {
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, _body: &str) -> LeibnizResult<String> {
                Ok(String::new())
            }
            fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                // 90 degree rotation about Z
                Ok([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
            }
            fn pxform_batch(
                &self,
                _from: &str,
                _to: &str,
                _ets: &[f64],
            ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
                unimplemented!()
            }
            fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
                unimplemented!()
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

        let result =
            reframe_accel_spice_constant(&MockSpice, &diag, "J2000", "ECLIPJ2000", 0.0).unwrap();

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
    fn synodic_requires_spice() {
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
        // Without SPICE, synodic reframe should fail.
        let result = reframe_accel_diagnostics(None, &ctx);
        assert!(result.is_err());
    }
}
