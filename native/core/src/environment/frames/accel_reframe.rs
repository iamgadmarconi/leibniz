use crate::{
    dynamics::dynamics::perturbations::{AccelDiagnostics, AccelDiagnosticsBatchBudget},
    environment::frames::{
        Frame, FrameBundle,
        frame::{FrameAxes, InertialAxes},
        sample_vec3_series, validate_frame_epochs,
    },
    math::numerics::math::{mul_mat3_vec3, sub3},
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
    AccelDiagnosticsBatchBudget.validate(request.diagnostics_list)?;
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
    let first_diag = request
        .diagnostics_list
        .iter()
        .filter_map(|diagnostics| diagnostics.as_ref())
        .find(|diagnostics| !diagnostics_is_empty(diagnostics));
    let Some(first) = first_diag else {
        // All None -- nothing to reframe.
        return Ok(request.diagnostics_list.iter().map(|d| d.clone()).collect());
    };

    let shared_times = first.sample_times();
    let all_share_times = request.diagnostics_list.iter().all(|d| {
        d.as_ref().map_or(true, |diag| {
            diagnostics_is_empty(diag) || diag.sample_times() == shared_times
        })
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
                    .map(|diag| {
                        if diagnostics_is_empty(diag) {
                            Ok(diag.clone())
                        } else {
                            apply_rotations(diag, &rotations)
                        }
                    })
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
                if diagnostics_is_empty(diag) {
                    return Ok(Some(diag.clone()));
                }
                let rotations = compute_rotation_matrices(
                    ctx,
                    request.frame,
                    request.body_ephemeris,
                    request.ephemeris_times,
                    diag.sample_times(),
                    request.reference_states,
                    request.reference_times,
                )?;
                Ok(Some(apply_rotations(diag, &rotations)?))
            })
            .collect()
    }
}

fn diagnostics_is_empty(diagnostics: &AccelDiagnostics) -> bool {
    diagnostics.sample_times().is_empty()
        && diagnostics.term_ids().is_empty()
        && diagnostics.values_flat().is_empty()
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
    diagnostics.validate()?;
    if diagnostics.sample_times().is_empty()
        || diagnostics.term_ids().is_empty()
        || diagnostics.values_flat().is_empty()
    {
        return Ok(diagnostics.clone());
    }
    let rot = crate::environment::frames::orientation::rotation_between(
        from_axes, to_axes, epoch_et, ctx, None,
    )?;
    let n_samples = diagnostics.sample_times().len();
    let rotations = vec![rot; n_samples];
    apply_rotations(diagnostics, &rotations)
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
    validate_frame_epochs(
        "acceleration diagnostic epochs",
        diag_times,
        diag_times.len(),
    )?;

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
        let reference_body = frame.origin.body_key().ok_or_else(|| {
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
        validate_frame_epochs(
            "local-orbital reference epochs",
            ref_times,
            ref_states.len(),
        )?;
        validate_frame_epochs(
            "local-orbital ephemeris epochs",
            ephemeris_times,
            ref_positions.len(),
        )?;
        let ref_velocities = body_ephemeris
            .body_velocities(reference_body)
            .ok_or_else(|| {
                LeibnizError::ValueError(format!(
                    "reference body '{reference_body}' requires authoritative velocity samples"
                ))
            })?;
        if ref_velocities.len() != ref_positions.len() {
            return Err(LeibnizError::ValueError(format!(
                "reference body '{reference_body}' velocity count {} does not match position count {}",
                ref_velocities.len(),
                ref_positions.len()
            )));
        }
        let mut sc_positions = Vec::with_capacity(ref_states.len());
        let mut sc_velocities = Vec::with_capacity(ref_states.len());
        for (index, state) in ref_states.iter().enumerate() {
            if state.len() < 6 {
                return Err(LeibnizError::ValueError(format!(
                    "local-orbital reference_states[{index}] requires six position/velocity components"
                )));
            }
            if state[..6].iter().any(|component| !component.is_finite()) {
                return Err(LeibnizError::ValueError(format!(
                    "local-orbital reference_states[{index}] must contain finite position/velocity components"
                )));
            }
            sc_positions.push([state[0], state[1], state[2]]);
            sc_velocities.push([state[3], state[4], state[5]]);
        }
        let sampled_sc_positions = sample_vec3_series(
            "local-orbital spacecraft positions",
            &sc_positions,
            ref_times,
            diag_times,
        )?;
        let sampled_sc_velocities = sample_vec3_series(
            "local-orbital spacecraft velocities",
            &sc_velocities,
            ref_times,
            diag_times,
        )?;
        let sampled_ref_positions = sample_vec3_series(
            "local-orbital reference-body positions",
            ref_positions,
            ephemeris_times,
            diag_times,
        )?;
        let sampled_ref_velocities = sample_vec3_series(
            "local-orbital reference-body velocities",
            ref_velocities,
            ephemeris_times,
            diag_times,
        )?;
        Some((
            sampled_sc_positions,
            sampled_sc_velocities,
            sampled_ref_positions,
            sampled_ref_velocities,
        ))
    } else {
        None
    };

    diag_times
        .iter()
        .enumerate()
        .map(|(index, &t)| {
            // For LocalOrbital, compute the relative spacecraft state via
            // interpolation (spacecraft minus reference body).
            let sc_state_buf;
            let sc_state =
                if let Some((sc_pos_arr, sc_vel_arr, body_pos_arr, body_vel_arr)) = &lo_context {
                    let sc_pos = sc_pos_arr[index];
                    let sc_vel = sc_vel_arr[index];
                    let ref_pos = body_pos_arr[index];
                    let ref_vel = body_vel_arr[index];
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
/// Returns [`LeibnizError::ValueError`] when the rotation count does not match
/// the diagnostics' canonical sample shape. The diagnostics constructor owns
/// all remaining shape and finiteness invariants.
fn apply_rotations(
    diag: &AccelDiagnostics,
    rotations: &[[[f64; 3]; 3]],
) -> LeibnizResult<AccelDiagnostics> {
    let n_terms = diag.term_ids().len();
    let n_samples = diag.sample_times().len();
    if rotations.len() != n_samples {
        return Err(LeibnizError::ValueError(format!(
            "rotation count {} does not match diagnostic sample count {n_samples}",
            rotations.len()
        )));
    }
    let expected_len = n_samples * n_terms * 3;
    if diag.values_flat().len() != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "AccelDiagnostics values_flat length {} does not match sample_times ({}) * term_ids ({}) * 3 = {}",
            diag.values_flat().len(),
            n_samples,
            n_terms,
            expected_len
        )));
    }

    let mut values_flat = Vec::with_capacity(diag.values_flat().len());

    for (i, rotation) in rotations.iter().enumerate().take(n_samples) {
        for j in 0..n_terms {
            let offset = (i * n_terms + j) * 3;
            let accel = [
                diag.values_flat()[offset],
                diag.values_flat()[offset + 1],
                diag.values_flat()[offset + 2],
            ];
            let rotated = mul_mat3_vec3(*rotation, accel);
            values_flat.extend_from_slice(&rotated);
        }
    }

    AccelDiagnostics::try_new(
        diag.sample_times().to_vec(),
        diag.term_ids().to_vec(),
        values_flat,
        diag.density_provenance().to_vec(),
    )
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
        AccelDiagnostics::try_new(sample_times, term_ids, values_flat, Vec::new())
            .expect("diagnostics fixture should validate")
    }

    #[test]
    fn malformed_diagnostics_cannot_reach_identity_fast_path() {
        let error = AccelDiagnostics::try_new(
            vec![0.0],
            vec!["gravity".to_owned()],
            vec![0.0; 2],
            Vec::new(),
        )
        .expect_err("malformed diagnostics must fail canonical construction");
        assert!(error.to_string().contains("expected 3"));
    }

    /// Mock SPICE backend for synodic tests.
    ///
    /// `spkezr` returns states such that EARTH is at [1, 0, 0] (vel [0, 1, 0])
    /// and SUN is at the origin, giving a synodic x-axis along +x with angular
    /// momentum along +z.  The result is a non-trivial but deterministic
    /// rotation.
    struct SynodicMockSpice;
    impl SpiceBackend for SynodicMockSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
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

    fn batch_one(
        ctx: &Context<'_>,
        diagnostics: &AccelDiagnostics,
        frame: &Frame,
        body_ephemeris: &FrameBundle,
        ephemeris_times: &[f64],
        reference_states: Option<&[Vec<f64>]>,
        reference_times: Option<&[f64]>,
    ) -> LeibnizResult<Option<AccelDiagnostics>> {
        let diagnostics_list = [Some(diagnostics.clone())];
        let request = BatchAccelReframeRequest {
            frame,
            body_ephemeris,
            ephemeris_times,
            diagnostics_list: &diagnostics_list,
            reference_states,
            reference_times,
        };
        Ok(batch_reframe_accel_diagnostics(ctx, &request)?
            .pop()
            .flatten())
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
        let result = batch_one(&domain_ctx, &diag, &frame, &bundle, &[], None, None)
            .unwrap()
            .unwrap();
        assert_eq!(result.values_flat(), diag.values_flat());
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
        let result = batch_one(&domain_ctx, &diag, &frame, &bundle, &[], None, None)
            .unwrap()
            .unwrap();
        // Mock pxform returns identity, so values unchanged
        assert_eq!(result.values_flat(), diag.values_flat());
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
        assert_eq!(results[0].as_ref().unwrap().values_flat(), d1.values_flat());
        assert!(results[1].is_none());
        assert_eq!(results[2].as_ref().unwrap().values_flat(), d2.values_flat());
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
            results[0].as_ref().unwrap().values_flat()[0],
            results[0].as_ref().unwrap().values_flat()[1],
            results[0].as_ref().unwrap().values_flat()[2],
        ]);
        let n2 = norm3([
            results[1].as_ref().unwrap().values_flat()[0],
            results[1].as_ref().unwrap().values_flat()[1],
            results[1].as_ref().unwrap().values_flat()[2],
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
        let result = batch_one(&domain_ctx, &diag, &frame, &bundle, &times, None, None)
            .unwrap()
            .unwrap();
        let rotated_norm = norm3([
            result.values_flat()[0],
            result.values_flat()[1],
            result.values_flat()[2],
        ]);
        assert!((rotated_norm - orig_norm).abs() < 1e-12);
    }

    #[test]
    fn apply_rotations_known_angle() {
        let diag = make_diagnostics(vec![0.0], vec!["a".into()], vec![1.0, 0.0, 0.0]);
        let rotations = vec![[[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]];
        let result = apply_rotations(&diag, &rotations).unwrap();
        assert!((result.values_flat()[0] - 0.0).abs() < 1e-12);
        assert!((result.values_flat()[1] - 1.0).abs() < 1e-12);
        assert!((result.values_flat()[2] - 0.0).abs() < 1e-12);
    }

    #[test]
    fn local_orbital_accel_reframe_requires_authoritative_aligned_motion_series() {
        let domain_ctx = domain_context();
        let frame = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::LocalOrbital(crate::environment::frames::frame::LocalOrbitalType::Lvlh),
        );
        let reference_states = vec![
            vec![7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            vec![7_000.0, 7.5, 0.0, 0.0, 7.5, 0.0],
        ];
        let reference_times = [0.0, 1.0];
        let diagnostics = make_diagnostics(vec![0.5], vec!["total".into()], vec![1.0, 0.0, 0.0]);

        let missing_velocity_bundle =
            FrameBundle::new(vec![crate::environment::frames::FrameBody {
                name: "earth".into(),
                positions: vec![[0.0; 3]; 2],
                velocities: None,
            }])
            .unwrap();
        assert!(
            batch_one(
                &domain_ctx,
                &diagnostics,
                &frame,
                &missing_velocity_bundle,
                &reference_times,
                Some(&reference_states),
                Some(&reference_times),
            )
            .is_err()
        );

        let aligned_bundle = FrameBundle::new(vec![crate::environment::frames::FrameBody {
            name: "earth".into(),
            positions: vec![[0.0; 3]; 2],
            velocities: Some(vec![[0.0; 3]; 2]),
        }])
        .unwrap();
        let out_of_range_diagnostics =
            make_diagnostics(vec![1.1], vec!["total".into()], vec![1.0, 0.0, 0.0]);
        assert!(
            batch_one(
                &domain_ctx,
                &out_of_range_diagnostics,
                &frame,
                &aligned_bundle,
                &reference_times,
                Some(&reference_states),
                Some(&reference_times),
            )
            .is_err()
        );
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
        let result = batch_one(&domain_ctx, &diag, &frame, &bundle, &[], None, None)
            .unwrap()
            .unwrap();
        assert!(result.values_flat().is_empty());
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
        assert_eq!(result.values_flat(), diag.values_flat());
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
            fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
                crate::environment::spice::SpiceCapabilities::only(
                    crate::environment::spice::SpiceCapability::EphemerisStates,
                )
                .with(crate::environment::spice::SpiceCapability::FrameTransforms)
            }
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
        assert!((result.values_flat()[0]).abs() < 1e-12);
        assert!((result.values_flat()[1] - 1.0).abs() < 1e-12);
        assert!((result.values_flat()[2]).abs() < 1e-12);

        // [0,1,0] rotated 90 degrees about Z => [-1,0,0]
        assert!((result.values_flat()[3] + 1.0).abs() < 1e-12);
        assert!((result.values_flat()[4]).abs() < 1e-12);
        assert!((result.values_flat()[5]).abs() < 1e-12);
    }

    #[test]
    fn synodic_requires_successful_spice_lookup() {
        struct FailingSpice;
        impl SpiceBackend for FailingSpice {
            fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
                crate::environment::spice::SpiceCapabilities::only(
                    crate::environment::spice::SpiceCapability::EphemerisStates,
                )
                .with(crate::environment::spice::SpiceCapability::FrameTransforms)
            }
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
        let spice: &'static FailingSpice = Box::leak(Box::new(FailingSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        let failing_ctx = Context::new(spice, bodies);
        let result = batch_one(&failing_ctx, &diag, &frame, &bundle, &[0.0], None, None);
        assert!(result.is_err());
    }
}
