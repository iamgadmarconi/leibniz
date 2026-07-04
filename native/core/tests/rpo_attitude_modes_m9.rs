//! M9 RPO attitude guidance mode tests (owned by the rpo-attitude-modes
//! package): target-pointing and port-alignment modes driven through the
//! public API (direct constructors, `GuidanceModeRegistry::build`, and
//! `ModeManager::resolve` with the per-tick RPO target slot).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`); translational km, km/s;
//! rotational SI (rad, rad/s).

use native_core::{
    adcs::{
        AttitudeGuidance, GuidanceContext, GuidanceModeConfig, GuidanceModeRegistry, ModeManager,
        ModeTimeline, ModeTimelineEntry, NavigationState, RpoGuidanceTarget, TargetPortGeometry,
    },
    dynamics::rpo::{PortAlignment, TargetPointing},
    math::numerics::{
        math::{cross3, norm3, normalize3, scale3, sub3, transpose_mul_mat3_vec3},
        quaternion::{
            QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_kinematics, quat_mul, quat_norm,
            quat_rotate,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
/// Circular equatorial target orbit radius, km.
const TARGET_RADIUS_KM: f64 = 7000.0;
/// Chaser trailing separation along the v-bar, km.
const VBAR_TRAIL_KM: f64 = 2.0;

/// Target mean motion, rad/s.
fn mean_motion_rad_s() -> f64 {
    (MU_EARTH_KM3_S2 / TARGET_RADIUS_KM.powi(3)).sqrt()
}

/// Analytic circular equatorial orbit state at phase angle `phase_rad`.
fn circular_state_at(phase_rad: f64) -> ([f64; 3], [f64; 3]) {
    let n = mean_motion_rad_s();
    let (sin, cos) = phase_rad.sin_cos();
    (
        [TARGET_RADIUS_KM * cos, TARGET_RADIUS_KM * sin, 0.0],
        [-TARGET_RADIUS_KM * n * sin, TARGET_RADIUS_KM * n * cos, 0.0],
    )
}

/// Target state at `t_s` (phase `n t`).
fn target_rv_at(t_s: f64) -> ([f64; 3], [f64; 3]) {
    circular_state_at(mean_motion_rad_s() * t_s)
}

/// Chaser state at `t_s`: same circular orbit, trailing the target by
/// 2 km along the v-bar (phase lag 2 km / 7000 km).
fn chaser_rv_at(t_s: f64) -> ([f64; 3], [f64; 3]) {
    let phase_lag_rad = VBAR_TRAIL_KM / TARGET_RADIUS_KM;
    circular_state_at(mean_motion_rad_s() * t_s - phase_lag_rad)
}

fn nav_stub() -> NavigationState {
    NavigationState {
        t_s: 0.0,
        q_bi: QUAT_IDENTITY,
        omega_b_rad_s: [0.0; 3],
        gyro_bias_rad_s: None,
        covariance: None,
    }
}

/// Guidance context at `t_s` with the chaser on its analytic orbit and the
/// given RPO target slot.
fn guidance_ctx<'a>(
    nav: &'a NavigationState,
    t_s: f64,
    target: Option<&'a RpoGuidanceTarget>,
) -> GuidanceContext<'a> {
    let (r, v) = chaser_rv_at(t_s);
    GuidanceContext {
        t_s,
        nav,
        orbit_r_i_km: r,
        orbit_v_i_km_s: v,
        sun_direction_i: None,
        target,
    }
}

/// RPO target slot at `t_s` on the analytic target orbit.
fn rpo_target_at(t_s: f64, q_bi: Quat, omega_b_rad_s: [f64; 3]) -> RpoGuidanceTarget {
    let (position_i_km, velocity_i_km_s) = target_rv_at(t_s);
    RpoGuidanceTarget {
        position_i_km,
        velocity_i_km_s,
        q_bi,
        omega_b_rad_s,
        port: None,
    }
}

/// Sign-align `q` onto the hemisphere of `reference`: q and -q encode the
/// same rotation and the modes canonicalize the sign, so difference
/// quotients are only meaningful on a continuous sign chain.
fn align_sign(q: Quat, reference: Quat) -> Quat {
    let dot: f64 = q.iter().zip(reference.iter()).map(|(a, b)| a * b).sum();
    if dot < 0.0 {
        [-q[0], -q[1], -q[2], -q[3]]
    } else {
        q
    }
}

fn assert_vec3_close(actual: [f64; 3], expected: [f64; 3], tol: f64, label: &str) {
    for i in 0..3 {
        assert!(
            (actual[i] - expected[i]).abs() <= tol,
            "{label}: component {i} is {} but expected {} (tol {tol:e})",
            actual[i],
            expected[i],
        );
    }
}

fn assert_quat_close(actual: Quat, expected: Quat, tol: f64, label: &str) {
    for i in 0..4 {
        assert!(
            (actual[i] - expected[i]).abs() <= tol,
            "{label}: component {i} is {} but expected {} (tol {tol:e})",
            actual[i],
            expected[i],
        );
    }
}

/// Assert a validation error whose message names `mode_id`.
fn assert_validation_names_mode<T: std::fmt::Debug>(result: LeibnizResult<T>, mode_id: &str) {
    match result {
        Err(LeibnizError::Validation(message)) => {
            assert!(
                message.contains(mode_id),
                "validation message must contain the mode id {mode_id:?}, got: {message}"
            );
        }
        Err(other) => panic!("expected a validation error naming {mode_id}, got {other:?}"),
        Ok(value) => panic!("expected a validation error naming {mode_id}, got Ok({value:?})"),
    }
}

/// Frozen TRIAD oracle: columns `t1 = primary`,
/// `t2 = normalize(cross(primary, secondary))`, `t3 = cross(t1, t2)`.
fn triad_columns_oracle(primary: [f64; 3], secondary: [f64; 3]) -> [[f64; 3]; 3] {
    let t2 = normalize3(cross3(primary, secondary)).expect("non-parallel triad pair");
    let t3 = cross3(primary, t2);
    [
        [primary[0], t2[0], t3[0]],
        [primary[1], t2[1], t3[1]],
        [primary[2], t2[2], t3[2]],
    ]
}

/// Oracle for the port-alignment chaser-body-to-target-body DCM:
/// A = M_target(minus port boresight, port reference) * M_chaser^T.
fn port_alignment_dcm_oracle(
    port_boresight_b: [f64; 3],
    port_reference_b: [f64; 3],
    chaser_boresight_b: [f64; 3],
    chaser_reference_b: [f64; 3],
) -> [[f64; 3]; 3] {
    let m_target = triad_columns_oracle(scale3(port_boresight_b, -1.0), port_reference_b);
    let m_chaser = triad_columns_oracle(chaser_boresight_b, chaser_reference_b);
    let mut a = [[0.0; 3]; 3];
    for (row, a_row) in a.iter_mut().enumerate() {
        for (col, entry) in a_row.iter_mut().enumerate() {
            // A[row][col] = sum_k m_target[row][k] * m_chaser^T[k][col]
            //             = sum_k m_target[row][k] * m_chaser[col][k]
            *entry = (0..3).map(|k| m_target[row][k] * m_chaser[col][k]).sum();
        }
    }
    a
}

// ---------------------------------------------------------------------
// TargetPointing geometry
// ---------------------------------------------------------------------

#[test]
fn target_pointing_boresight_hits_line_of_sight() {
    let boresight_b = [1.0, 0.0, 0.0];
    let secondary_b = [0.0, 0.0, 1.0];
    let mode = TargetPointing::new(boresight_b, secondary_b).expect("valid axes");
    assert_eq!(mode.mode_id(), "target_pointing");

    let nav = nav_stub();
    for &t_s in &[0.0, 137.5, 1000.25, 2500.0] {
        let target = rpo_target_at(t_s, QUAT_IDENTITY, [0.0; 3]);
        let ctx = guidance_ctx(&nav, t_s, Some(&target));
        let reference = mode.reference(&ctx).expect("target-pointing reference");

        assert!(
            (quat_norm(reference.q_ri) - 1.0).abs() <= 1e-12,
            "t = {t_s}: q_ri must be unit within 1e-12"
        );

        let d = sub3(target.position_i_km, ctx.orbit_r_i_km);
        let u_los = scale3(d, 1.0 / norm3(d));
        let pointed = quat_rotate(reference.q_ri, boresight_b);
        assert_vec3_close(
            pointed,
            u_los,
            1e-12,
            &format!("t = {t_s}: rotated boresight must hit the chaser-to-target LOS"),
        );

        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
    }
}

// ---------------------------------------------------------------------
// TargetPointing rate kinematic consistency
// ---------------------------------------------------------------------

#[test]
fn target_pointing_rate_is_kinematically_consistent() {
    let mode = TargetPointing::new([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]).expect("valid axes");
    let nav = nav_stub();
    let h = 0.1_f64;

    // Advance BOTH the target and the chaser along their analytic circular
    // orbits; the target slot at each sample time carries the target state
    // at that same time.
    let q_ri_at = |t_s: f64| -> Quat {
        let target = rpo_target_at(t_s, QUAT_IDENTITY, [0.0; 3]);
        let ctx = guidance_ctx(&nav, t_s, Some(&target));
        mode.reference(&ctx)
            .expect("reference on the sign chain")
            .q_ri
    };

    for &t_s in &[100.5, 600.25, 1200.75, 2000.4] {
        let target = rpo_target_at(t_s, QUAT_IDENTITY, [0.0; 3]);
        let ctx = guidance_ctx(&nav, t_s, Some(&target));
        let reference = mode.reference(&ctx).expect("center reference");
        let q_c = reference.q_ri;

        // Sign-align the outer samples onto q(t)'s hemisphere.
        let q_p = align_sign(q_ri_at(t_s + h), q_c);
        let q_m = align_sign(q_ri_at(t_s - h), q_c);
        let qdot_fd: Quat = [
            (q_p[0] - q_m[0]) / (2.0 * h),
            (q_p[1] - q_m[1]) / (2.0 * h),
            (q_p[2] - q_m[2]) / (2.0 * h),
            (q_p[3] - q_m[3]) / (2.0 * h),
        ];
        let qdot_kin = quat_kinematics(q_c, reference.omega_ref_b_rad_s);
        assert_quat_close(
            qdot_fd,
            qdot_kin,
            1e-6,
            &format!("target_pointing q_dot consistency at t = {t_s}"),
        );
    }
}

// ---------------------------------------------------------------------
// PortAlignment geometry
// ---------------------------------------------------------------------

#[test]
fn port_alignment_anti_aligns_port_axes() {
    let port_boresight_b = [1.0, 0.0, 0.0];
    let port_reference_b = [0.0, 1.0, 0.0];
    let chaser_boresight_b = [0.0, 0.0, 1.0];
    let chaser_reference_b = [1.0, 0.0, 0.0];

    let mode = PortAlignment::new(chaser_boresight_b, chaser_reference_b).expect("valid axes");
    assert_eq!(mode.mode_id(), "port_alignment");

    // Fixed target attitude: 30 degree rotation about z.
    let q_t = quat_from_axis_angle([0.0, 0.0, 1.0], 30.0_f64.to_radians()).expect("valid axis");
    let mut target = rpo_target_at(0.0, q_t, [0.0; 3]);
    target.port = Some(TargetPortGeometry {
        position_b_m: [0.0, 0.0, 2.0],
        boresight_b: port_boresight_b,
        reference_b: port_reference_b,
    });

    let nav = nav_stub();
    let ctx = guidance_ctx(&nav, 0.0, Some(&target));
    let reference = mode.reference(&ctx).expect("port-alignment reference");

    assert!(
        (quat_norm(reference.q_ri) - 1.0).abs() <= 1e-12,
        "q_ri must be unit within 1e-12"
    );

    // Chaser port boresight anti-aligns with the target port boresight,
    // both expressed on inertial axes.
    let chaser_axis_i = quat_rotate(reference.q_ri, chaser_boresight_b);
    let target_axis_i = quat_rotate(q_t, port_boresight_b);
    assert_vec3_close(
        chaser_axis_i,
        scale3(target_axis_i, -1.0),
        1e-12,
        "chaser boresight must anti-align with the target port boresight",
    );

    // Chaser reference aligns with the target port reference.
    let chaser_ref_i = quat_rotate(reference.q_ri, chaser_reference_b);
    let target_ref_i = quat_rotate(q_t, port_reference_b);
    assert_vec3_close(
        chaser_ref_i,
        target_ref_i,
        1e-12,
        "chaser reference must align with the target port reference",
    );

    // Static target: zero reference rate and acceleration.
    assert_vec3_close(
        reference.omega_ref_b_rad_s,
        [0.0; 3],
        1e-15,
        "static target commands zero reference rate",
    );
    assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
}

// ---------------------------------------------------------------------
// PortAlignment rate tracking of a spinning target
// ---------------------------------------------------------------------

#[test]
fn port_alignment_rate_tracks_spinning_target() {
    let port_boresight_b = [1.0, 0.0, 0.0];
    let port_reference_b = [0.0, 1.0, 0.0];
    let chaser_boresight_b = [0.0, 0.0, 1.0];
    let chaser_reference_b = [1.0, 0.0, 0.0];
    let mode = PortAlignment::new(chaser_boresight_b, chaser_reference_b).expect("valid axes");

    // Target spinning at 0.02 rad/s about body z (Spin scripted semantics:
    // the body-fixed spin increment right-multiplies q0).
    let rate_rad_s = 0.02_f64;
    let omega_target_b = [0.0, 0.0, rate_rad_s];
    let q0 = quat_from_axis_angle([1.0, 0.0, 0.0], 0.3).expect("valid axis");
    let q_t_at = |t_s: f64| -> Quat {
        let spin =
            quat_from_axis_angle([0.0, 0.0, 1.0], rate_rad_s * t_s).expect("valid spin axis");
        quat_mul(q0, spin)
    };

    let port = TargetPortGeometry {
        position_b_m: [0.0, 0.0, 2.0],
        boresight_b: port_boresight_b,
        reference_b: port_reference_b,
    };
    let nav = nav_stub();
    let q_ri_at = |t_s: f64| -> Quat {
        let mut target = rpo_target_at(t_s, q_t_at(t_s), omega_target_b);
        target.port = Some(port);
        let ctx = guidance_ctx(&nav, t_s, Some(&target));
        mode.reference(&ctx)
            .expect("spinning-target reference")
            .q_ri
    };

    // Exact rigid-chase rate: omega_ref_b = A^T omega_target within 1e-12.
    let a = port_alignment_dcm_oracle(
        port_boresight_b,
        port_reference_b,
        chaser_boresight_b,
        chaser_reference_b,
    );
    let expected_omega = transpose_mul_mat3_vec3(&a, omega_target_b);

    let h = 0.1_f64;
    for &t_s in &[0.0, 12.5, 100.25, 314.0] {
        let mut target = rpo_target_at(t_s, q_t_at(t_s), omega_target_b);
        target.port = Some(port);
        let ctx = guidance_ctx(&nav, t_s, Some(&target));
        let reference = mode.reference(&ctx).expect("spinning-target reference");

        assert_vec3_close(
            reference.omega_ref_b_rad_s,
            expected_omega,
            1e-12,
            &format!("t = {t_s}: omega_ref_b must equal A^T omega_target"),
        );

        // Finite-difference kinematic consistency of q_ri.
        let q_c = reference.q_ri;
        let q_p = align_sign(q_ri_at(t_s + h), q_c);
        let q_m = align_sign(q_ri_at(t_s - h), q_c);
        let qdot_fd: Quat = [
            (q_p[0] - q_m[0]) / (2.0 * h),
            (q_p[1] - q_m[1]) / (2.0 * h),
            (q_p[2] - q_m[2]) / (2.0 * h),
            (q_p[3] - q_m[3]) / (2.0 * h),
        ];
        let qdot_kin = quat_kinematics(q_c, reference.omega_ref_b_rad_s);
        assert_quat_close(
            qdot_fd,
            qdot_kin,
            1e-6,
            &format!("port_alignment q_dot consistency at t = {t_s}"),
        );
    }
}

// ---------------------------------------------------------------------
// Missing target slot / missing port errors
// ---------------------------------------------------------------------

#[test]
fn missing_slot_and_missing_port_error() {
    let nav = nav_stub();

    // Both modes reject a missing target slot with a validation error
    // naming the mode.
    let target_pointing =
        TargetPointing::new([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]).expect("valid axes");
    let ctx_no_target = guidance_ctx(&nav, 0.0, None);
    assert_validation_names_mode(target_pointing.reference(&ctx_no_target), "target_pointing");

    let port_alignment = PortAlignment::new([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]).expect("valid axes");
    assert_validation_names_mode(port_alignment.reference(&ctx_no_target), "port_alignment");

    // PortAlignment with a target slot whose port is None errors, naming
    // the mode.
    let target_without_port = rpo_target_at(0.0, QUAT_IDENTITY, [0.0; 3]);
    let ctx_no_port = guidance_ctx(&nav, 0.0, Some(&target_without_port));
    assert_validation_names_mode(port_alignment.reference(&ctx_no_port), "port_alignment");

    // TargetPointing works fine without a port: only the slot is required.
    target_pointing
        .reference(&ctx_no_port)
        .expect("target pointing needs no port geometry");
}

// ---------------------------------------------------------------------
// Registry build + config validation
// ---------------------------------------------------------------------

#[test]
fn registry_builds_and_validates_new_variants() {
    let target_pointing = GuidanceModeRegistry::build(&GuidanceModeConfig::TargetPointing {
        boresight_b: [1.0, 0.0, 0.0],
        secondary_b: [0.0, 0.0, 1.0],
    })
    .expect("target pointing builds");
    assert_eq!(target_pointing.mode_id(), "target_pointing");

    let port_alignment = GuidanceModeRegistry::build(&GuidanceModeConfig::PortAlignment {
        chaser_boresight_b: [0.0, 0.0, 1.0],
        chaser_reference_b: [1.0, 0.0, 0.0],
    })
    .expect("port alignment builds");
    assert_eq!(port_alignment.mode_id(), "port_alignment");

    // Non-unit boresight rejected.
    assert!(matches!(
        GuidanceModeConfig::TargetPointing {
            boresight_b: [1.1, 0.0, 0.0],
            secondary_b: [0.0, 0.0, 1.0],
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    assert!(matches!(
        GuidanceModeConfig::PortAlignment {
            chaser_boresight_b: [0.0, 0.0, 0.5],
            chaser_reference_b: [1.0, 0.0, 0.0],
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));

    // Parallel (and anti-parallel) axis pairs rejected.
    assert!(matches!(
        GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [1.0, 0.0, 0.0],
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    assert!(matches!(
        GuidanceModeConfig::PortAlignment {
            chaser_boresight_b: [0.0, 0.0, 1.0],
            chaser_reference_b: [0.0, 0.0, -1.0],
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));

    // Registry build rejects the same degenerate configs.
    assert!(matches!(
        GuidanceModeRegistry::build(&GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [1.0, 0.0, 0.0],
        }),
        Err(LeibnizError::Validation(_))
    ));
    assert!(matches!(
        GuidanceModeRegistry::build(&GuidanceModeConfig::PortAlignment {
            chaser_boresight_b: [0.0, 0.0, 1.0],
            chaser_reference_b: [f64::NAN, 0.0, 0.0],
        }),
        Err(LeibnizError::Validation(_))
    ));
}

// ---------------------------------------------------------------------
// ModeManager resolution through the target slot
// ---------------------------------------------------------------------

#[test]
fn mode_manager_resolve_through_slot() {
    let timeline = ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::TargetPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 0.0, 1.0],
        },
    }])
    .expect("single-entry timeline");
    let mut manager = ModeManager::new(&timeline, None).expect("manager builds");
    let nav = nav_stub();

    // Context carrying the target slot: resolves to a reference with no
    // error and reports the frozen mode id.
    let target = rpo_target_at(0.0, QUAT_IDENTITY, [0.0; 3]);
    let ctx = guidance_ctx(&nav, 0.0, Some(&target));
    let (reference, record) = manager.resolve(&ctx).expect("resolve with target slot");
    assert!(record.is_none(), "first activation emits no record");
    assert_eq!(manager.active_mode_id(), Some("target_pointing"));
    assert!(
        (quat_norm(reference.q_ri) - 1.0).abs() <= 1e-12,
        "resolved reference quaternion must be unit"
    );

    // Context without the target slot: the mode's validation error
    // surfaces through the manager.
    let ctx_no_target = guidance_ctx(&nav, 1.0, None);
    assert_validation_names_mode(
        manager
            .resolve(&ctx_no_target)
            .map(|(reference, _)| reference),
        "target_pointing",
    );
}
