//! M8 integration tests: trajectory-backed target ephemeris, scripted and
//! recorded target attitudes, and quat_slerp-based interpolation.
//!
//! Public API only. Frozen conventions: scalar-first Hamilton
//! `[qw, qx, qy, qz]` body-to-inertial quaternions; translational km/km/s;
//! rotational SI (rad, rad/s).

use std::{f64::consts::PI, sync::Arc};

use native_core::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        rpo::{
            RecordedAttitudeSource, ScriptedAttitudeMode, SunPositionFn, TargetAttitudeSource,
            TargetEphemeris, TrajectoryTargetEphemeris,
        },
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::Frame,
    math::numerics::quaternion::{
        QUAT_IDENTITY, Quat, quat_angle, quat_error, quat_from_axis_angle, quat_kinematics,
        quat_rotate, quat_rotation_vector, quat_to_dcm,
    },
    mission::spacecraft::DockingPort,
    runtime::errors::LeibnizError,
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const R_KM: f64 = 7000.0;

// -----------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------

fn mean_motion() -> f64 {
    (MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM)).sqrt()
}

/// Analytic circular orbit in the inertial x-y plane: position, velocity,
/// acceleration at `t` (km, km/s, km/s^2).
fn circular_state(t: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let n = mean_motion();
    let v_c = (MU_EARTH_KM3_S2 / R_KM).sqrt();
    let (s, c) = (n * t).sin_cos();
    let r = [R_KM * c, R_KM * s, 0.0];
    let v = [-v_c * s, v_c * c, 0.0];
    let k = -MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM);
    let a = [k * r[0], k * r[1], k * r[2]];
    (r, v, a)
}

/// Circular-orbit trajectory with velocity-and-acceleration derivative rows
/// (Hermite interpolation), J2000 inertial axes, dimensional km.
fn circular_trajectory(step_s: f64, duration_s: f64) -> Arc<Trajectory> {
    let n_points = (duration_s / step_s).round() as usize + 1;
    let times: Vec<f64> = (0..n_points).map(|i| i as f64 * step_s).collect();
    let mut states = Vec::with_capacity(6 * n_points);
    let mut derivs = Vec::with_capacity(6 * n_points);
    for &t in &times {
        let (r, v, a) = circular_state(t);
        states.extend_from_slice(&r);
        states.extend_from_slice(&v);
        derivs.extend_from_slice(&v);
        derivs.extend_from_slice(&a);
    }
    Arc::new(
        Trajectory::new(
            times,
            states,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            Some(derivs),
        )
        .expect("circular test trajectory builds"),
    )
}

fn scripted_ephemeris(
    step_s: f64,
    duration_s: f64,
    mode: ScriptedAttitudeMode,
) -> TrajectoryTargetEphemeris {
    TrajectoryTargetEphemeris::new(
        circular_trajectory(step_s, duration_s),
        TargetAttitudeSource::Scripted(mode),
        None,
    )
    .expect("scripted ephemeris builds")
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn unit3(v: [f64; 3]) -> [f64; 3] {
    let m = norm3(v);
    [v[0] / m, v[1] / m, v[2] / m]
}

fn dot4(a: Quat, b: Quat) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
}

/// Sign-align `q` onto the same hemisphere as `reference` (q and -q encode
/// the same rotation).
fn align_sign(q: Quat, reference: Quat) -> Quat {
    if dot4(q, reference) < 0.0 {
        [-q[0], -q[1], -q[2], -q[3]]
    } else {
        q
    }
}

fn assert_vec3_close(actual: [f64; 3], expected: [f64; 3], tol: f64, label: &str) {
    for k in 0..3 {
        assert!(
            (actual[k] - expected[k]).abs() <= tol,
            "{label}: component {k} differs: actual {actual:?}, expected {expected:?}, \
             |err| = {:e} > {tol:e}",
            (actual[k] - expected[k]).abs(),
        );
    }
}

fn assert_quat_close(actual: Quat, expected: Quat, tol: f64, label: &str) {
    for k in 0..4 {
        assert!(
            (actual[k] - expected[k]).abs() <= tol,
            "{label}: component {k} differs: actual {actual:?}, expected {expected:?}, \
             |err| = {:e} > {tol:e}",
            (actual[k] - expected[k]).abs(),
        );
    }
}

fn test_docking_port() -> DockingPort {
    // Unit, mutually orthogonal boresight/reference; non-empty name.
    DockingPort::new(
        "forward-port",
        [0.0, 1.5, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    )
    .expect("test docking port builds")
}

// -----------------------------------------------------------------------
// (6) Trajectory-backed translational state
// -----------------------------------------------------------------------

#[test]
fn trajectory_backed_state_matches_analytic_circular_orbit() {
    // Cubic Hermite error budget: |e| <= (h^4 / 384) * R * n^4. At h = 10 s
    // this is ~2.5e-7 km, inside the 1e-6 km plan tolerance (a 60 s grid has
    // a theoretical cubic-Hermite floor of ~3e-4 km and cannot meet 1e-6).
    let eph = TrajectoryTargetEphemeris::new(
        circular_trajectory(10.0, 3600.0),
        TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
        Some(test_docking_port()),
    )
    .expect("ephemeris builds");

    // Off-knot query times.
    for &t in &[4.3, 123.456, 605.5, 1801.25, 3595.9] {
        let (r, v) = eph.state_at(t).expect("in-span state query succeeds");
        let (r_ref, v_ref, _) = circular_state(t);
        assert_vec3_close(r, r_ref, 1.0e-6, &format!("position at t = {t}"));
        assert_vec3_close(v, v_ref, 1.0e-6, &format!("velocity at t = {t}"));
    }

    // Out-of-span times are rejected by the trajectory itself.
    for &t in &[-0.1, 3600.1] {
        assert!(
            eph.state_at(t).is_err(),
            "out-of-span t = {t} must be rejected",
        );
    }

    assert_eq!(eph.time_bounds(), (0.0, 3600.0));
    assert_eq!(
        eph.docking_port().map(DockingPort::name),
        Some("forward-port")
    );
}

// -----------------------------------------------------------------------
// (7) Construction rejections mirror ReferenceOrbit::Sampled
// -----------------------------------------------------------------------

#[test]
fn construction_rejects_bad_layout_units_and_axes() {
    let times = vec![0.0, 60.0, 120.0];
    let states: Vec<f64> = (0..18).map(|i| 100.0 + i as f64).collect();
    let build = |frame: Frame, units: UnitSystem, layout: StateLayout| {
        Trajectory::new(
            times.clone(),
            states.clone(),
            6,
            frame,
            units,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: layout,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            None,
        )
        .expect("raw trajectory builds")
    };

    // Hamiltonian6 layout.
    let hamiltonian = build(
        Frame::body_j2000("earth"),
        UnitSystem::DimensionalKm,
        StateLayout::Hamiltonian6,
    );
    assert!(matches!(
        TrajectoryTargetEphemeris::new(
            Arc::new(hamiltonian),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        ),
        Err(LeibnizError::Validation(_)),
    ));

    // Nondimensional units.
    let nondimensional = build(
        Frame::body_j2000("earth"),
        UnitSystem::Nondimensional,
        StateLayout::Translational6,
    );
    assert!(matches!(
        TrajectoryTargetEphemeris::new(
            Arc::new(nondimensional),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        ),
        Err(LeibnizError::Validation(_)),
    ));

    // Non-inertial axes (CR3BP synodic).
    let rotating = build(
        Frame::cr3bp_synodic("earth", "moon"),
        UnitSystem::DimensionalKm,
        StateLayout::Translational6,
    );
    assert!(matches!(
        TrajectoryTargetEphemeris::new(
            Arc::new(rotating),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        ),
        Err(LeibnizError::Validation(_)),
    ));
}

// -----------------------------------------------------------------------
// (8) LVLH hold vs the analytic RSW basis
// -----------------------------------------------------------------------

#[test]
fn lvlh_hold_attitude_columns_are_the_rsw_basis_vectors() {
    let eph = scripted_ephemeris(60.0, 3600.0, ScriptedAttitudeMode::LvlhHold);
    let n = mean_motion();
    let rate_lvlh = (MU_EARTH_KM3_S2 / R_KM).sqrt() * R_KM / (R_KM * R_KM); // |h| / r^2 = v_c / R

    // 10 sample times at knots so the interpolated state is analytic-exact.
    for i in 0..10 {
        let t = i as f64 * 360.0;
        let (r, v, _) = circular_state(t);
        let r_hat = unit3(r);
        let w_hat = unit3(cross3(r, v));
        let s_hat = cross3(w_hat, r_hat);

        let q = eph.attitude_at(t).expect("LVLH attitude");
        let dcm = quat_to_dcm(q); // columns are body (= LVLH) axes in inertial
        let col = |j: usize| [dcm[0][j], dcm[1][j], dcm[2][j]];
        assert_vec3_close(col(0), r_hat, 1.0e-12, &format!("R column at t = {t}"));
        assert_vec3_close(col(1), s_hat, 1.0e-12, &format!("S column at t = {t}"));
        assert_vec3_close(col(2), w_hat, 1.0e-12, &format!("W column at t = {t}"));

        // Planar Keplerian motion: body rate is exactly [0, 0, |h| / r^2].
        let omega = eph.angular_rate_at(t).expect("LVLH rate");
        assert_vec3_close(
            omega,
            [0.0, 0.0, rate_lvlh],
            1.0e-12,
            &format!("LVLH body rate at t = {t}"),
        );
        assert!(
            (rate_lvlh - n).abs() <= 1.0e-15,
            "circular orbit: rate == n"
        );
    }
}

// -----------------------------------------------------------------------
// (9) MILESTONE KEY TEST: kinematic consistency q_dot == quat_kinematics
// -----------------------------------------------------------------------

#[test]
fn scripted_attitude_rates_are_kinematically_consistent() {
    let h = 0.1_f64;
    let modes: Vec<(&str, ScriptedAttitudeMode)> = vec![
        ("LvlhHold", ScriptedAttitudeMode::LvlhHold),
        (
            "Spin",
            ScriptedAttitudeMode::Spin {
                q0_bi: quat_from_axis_angle([1.0, 0.0, 0.0], 0.3).unwrap(),
                axis_b: [0.0, 0.0, 1.0],
                rate_rad_s: 2.0 * PI / 240.0,
                t0_s: 0.0,
            },
        ),
    ];

    for (name, mode) in modes {
        let eph = scripted_ephemeris(60.0, 3600.0, mode);
        for &t in &[100.5, 600.25, 1200.75, 2000.4] {
            let q_c = eph.attitude_at(t).expect("center attitude");
            // Sign-align the outer samples onto q(t)'s hemisphere: q and -q
            // encode the same rotation and quat_from_dcm canonicalizes the
            // sign, so the raw difference quotient is only meaningful on a
            // continuous sign chain.
            let q_p = align_sign(eph.attitude_at(t + h).expect("q(t+h)"), q_c);
            let q_m = align_sign(eph.attitude_at(t - h).expect("q(t-h)"), q_c);
            let qdot_fd: Quat = [
                (q_p[0] - q_m[0]) / (2.0 * h),
                (q_p[1] - q_m[1]) / (2.0 * h),
                (q_p[2] - q_m[2]) / (2.0 * h),
                (q_p[3] - q_m[3]) / (2.0 * h),
            ];
            let omega = eph.angular_rate_at(t).expect("body rate");
            let qdot_kin = quat_kinematics(q_c, omega);
            assert_quat_close(
                qdot_fd,
                qdot_kin,
                1.0e-7,
                &format!("{name}: q_dot consistency at t = {t}"),
            );
        }
    }
}

// -----------------------------------------------------------------------
// (10) Spin quarter turn
// -----------------------------------------------------------------------

#[test]
fn spin_mode_executes_a_quarter_turn_in_sixty_seconds() {
    let rate = 2.0 * PI / 240.0;
    let eph = scripted_ephemeris(
        60.0,
        600.0,
        ScriptedAttitudeMode::Spin {
            q0_bi: QUAT_IDENTITY,
            axis_b: [0.0, 0.0, 1.0],
            rate_rad_s: rate,
            t0_s: 0.0,
        },
    );

    let expected = quat_from_axis_angle([0.0, 0.0, 1.0], PI / 2.0).unwrap();
    let actual = eph.attitude_at(60.0).expect("spin attitude");
    assert_quat_close(actual, expected, 1.0e-12, "quarter turn at t = 60 s");

    // The body rate is constant.
    for &t in &[0.0, 60.0, 333.3, 600.0] {
        assert_eq!(
            eph.angular_rate_at(t).expect("spin rate"),
            [0.0, 0.0, rate],
            "spin rate must be constant (t = {t})",
        );
    }
}

// -----------------------------------------------------------------------
// (11) Sun pointing
// -----------------------------------------------------------------------

#[test]
fn sun_point_boresight_tracks_the_sun_direction() {
    // Analytic sun on a circular path in the inertial x-y plane at 1.5e8 km,
    // one revolution per day (slowly varying vs the 0.5 s difference step).
    let sun_radius_km = 1.5e8;
    let sun_rate = 2.0 * PI / 86400.0;
    let sun_fn: SunPositionFn = Arc::new(move |t| {
        let (s, c) = (sun_rate * t).sin_cos();
        Ok([sun_radius_km * c, sun_radius_km * s, 0.0])
    });
    let boresight_b = [1.0, 0.0, 0.0];
    let eph = scripted_ephemeris(
        60.0,
        3600.0,
        ScriptedAttitudeMode::SunPoint {
            boresight_b,
            reference_b: [0.0, 0.0, 1.0],
            sun_position_km: Arc::clone(&sun_fn),
        },
    );

    for &t in &[0.0, 450.5, 900.0, 1801.3, 2700.0, 3600.0] {
        let q = eph.attitude_at(t).expect("sun-point attitude");
        let (r, _v) = eph.state_at(t).expect("target state");
        let sun = sun_fn(t).unwrap();
        let sun_dir = unit3(sub3(sun, r));
        assert_vec3_close(
            quat_rotate(q, boresight_b),
            sun_dir,
            1.0e-12,
            &format!("rotated boresight vs sun direction at t = {t}"),
        );
    }

    // Rate: finite, and consistent with an independent finite difference of
    // the attitude within 1e-6 rad/s.
    for &t in &[600.0, 1800.0] {
        let omega = eph.angular_rate_at(t).expect("sun-point rate");
        assert!(
            omega.iter().all(|w| w.is_finite()),
            "rate finite at t = {t}"
        );

        let delta = 0.05;
        let q_m = eph.attitude_at(t - delta).unwrap();
        let q_p = eph.attitude_at(t + delta).unwrap();
        let dq = quat_error(q_m, q_p);
        let phi = quat_rotation_vector(dq);
        let omega_fd = [
            phi[0] / (2.0 * delta),
            phi[1] / (2.0 * delta),
            phi[2] / (2.0 * delta),
        ];
        assert_vec3_close(
            omega,
            omega_fd,
            1.0e-6,
            &format!("sun-point rate vs finite difference at t = {t}"),
        );
    }

    // Parallel boresight/reference is rejected at construction.
    let parallel = TrajectoryTargetEphemeris::new(
        circular_trajectory(60.0, 600.0),
        TargetAttitudeSource::Scripted(ScriptedAttitudeMode::SunPoint {
            boresight_b: [1.0, 0.0, 0.0],
            reference_b: [1.0, 0.0, 0.0],
            sun_position_km: sun_fn,
        }),
        None,
    );
    assert!(matches!(parallel, Err(LeibnizError::Validation(_))));
}

#[test]
fn sun_point_roll_stays_continuous_when_the_sun_line_crosses_the_z_cone() {
    // Sun line drifting in the inertial x-z plane through the acos(0.99)
    // cone around +Z (crossing at eps = 0.141539 rad, t ~ 154 s). The two
    // candidate roll references (Z and X) project anti-parallel onto the
    // plane perpendicular to a sun line in the x-z plane, so a per-query
    // Z/X fallback flips the TRIAD attitude by a pi roll at the crossing;
    // the construction-time fixed reference must stay continuous instead.
    let sun_fn: SunPositionFn = Arc::new(|t| {
        let eps = 0.14 + 1.0e-5 * t;
        Ok([1.5e8 * eps.sin(), 0.0, 1.5e8 * eps.cos()])
    });
    let eph = scripted_ephemeris(
        60.0,
        3600.0,
        ScriptedAttitudeMode::SunPoint {
            boresight_b: [1.0, 0.0, 0.0],
            reference_b: [0.0, 0.0, 1.0],
            sun_position_km: sun_fn,
        },
    );

    // Dense sweep across the crossing: successive attitudes 0.2 s apart may
    // move only at the sun-line drift scale (1e-5 rad/s), never by a pi roll.
    let mut prev = eph.attitude_at(100.0).expect("attitude at sweep start");
    let mut max_step = 0.0_f64;
    let mut t = 100.2;
    while t <= 220.0 {
        let cur = eph.attitude_at(t).expect("attitude during sweep");
        max_step = max_step.max(quat_angle(quat_error(prev, cur)));
        prev = cur;
        t += 0.2;
    }
    assert!(
        max_step < 1.0e-2,
        "sun-point attitude must be continuous across the fallback cone \
         (max step {max_step} rad over 0.2 s samples)",
    );

    // The reported body rate near the crossing stays at the sun-line drift
    // scale, not the ~pi rad/s of a roll flip inside the finite-difference
    // bracket.
    let omega = eph.angular_rate_at(154.0).expect("rate near the crossing");
    assert!(
        norm3(omega) < 1.0e-3,
        "sun-point rate near the cone crossing must stay near the sun-line \
         drift rate (got |omega| = {} rad/s)",
        norm3(omega),
    );
}

#[test]
fn sun_point_construction_rejects_sun_lines_near_both_z_and_x() {
    // Sun line sweeping from +Z (t = 0) to +X (t = 3600 s): no fixed
    // inertial roll reference stays clear of the sun line over the span, so
    // construction must fail instead of silently producing a discontinuous
    // roll somewhere in the middle.
    let sun_fn: SunPositionFn = Arc::new(|t| {
        let a = (PI / 2.0) * t / 3600.0;
        Ok([1.5e8 * a.sin(), 0.0, 1.5e8 * a.cos()])
    });
    let result = TrajectoryTargetEphemeris::new(
        circular_trajectory(60.0, 3600.0),
        TargetAttitudeSource::Scripted(ScriptedAttitudeMode::SunPoint {
            boresight_b: [1.0, 0.0, 0.0],
            reference_b: [0.0, 0.0, 1.0],
            sun_position_km: sun_fn,
        }),
        None,
    );
    assert!(matches!(result, Err(LeibnizError::Validation(_))));
}

#[test]
fn sun_point_roll_and_rate_match_independent_analytic_oracles() {
    // Sun on a circular path in the inertial x-y plane: the sun line stays
    // exactly in the x-y plane, so the projected inertial roll reference is
    // exactly +Z and the TRIAD frame rotates exactly about inertial Z at
    // theta_dot = d/dt atan2(d_y, d_x) of the line-of-sight d = sun - r.
    // Both are closed-form oracles independent of the implementation's
    // TRIAD construction and finite-difference rate.
    let sun_radius_km = 1.5e8;
    let sun_rate = 2.0 * PI / 86400.0;
    let sun_fn: SunPositionFn = Arc::new(move |t| {
        let (s, c) = (sun_rate * t).sin_cos();
        Ok([sun_radius_km * c, sun_radius_km * s, 0.0])
    });
    let boresight_b = [1.0, 0.0, 0.0];
    let reference_b = [0.0, 0.0, 1.0];
    let eph = scripted_ephemeris(
        60.0,
        3600.0,
        ScriptedAttitudeMode::SunPoint {
            boresight_b,
            reference_b,
            sun_position_km: Arc::clone(&sun_fn),
        },
    );

    for &t in &[600.0, 1801.3, 2700.0] {
        let q = eph.attitude_at(t).expect("sun-point attitude");

        // Roll oracle: the body roll reference must map exactly onto +Z
        // (the projection of inertial Z perpendicular to an in-plane sun
        // line IS inertial Z). Mapping it onto -Z (a pi roll flip) or onto
        // the third TRIAD direction (a column swap) both fail this.
        assert_vec3_close(
            quat_rotate(q, reference_b),
            [0.0, 0.0, 1.0],
            1.0e-9,
            &format!("rotated roll reference vs projected inertial Z at t = {t}"),
        );

        // Rate oracle: analytic line-of-sight angular rate about inertial Z.
        let (r, v) = eph.state_at(t).expect("target state");
        let sun = sun_fn(t).unwrap();
        let (s, c) = (sun_rate * t).sin_cos();
        let sun_vel = [
            -sun_radius_km * sun_rate * s,
            sun_radius_km * sun_rate * c,
            0.0,
        ];
        let d = sub3(sun, r);
        let dv = sub3(sun_vel, v);
        let theta_dot = (d[0] * dv[1] - d[1] * dv[0]) / (d[0] * d[0] + d[1] * d[1]);

        let omega_b = eph.angular_rate_at(t).expect("sun-point rate");
        let omega_i = quat_rotate(q, omega_b);
        assert_vec3_close(
            omega_i,
            [0.0, 0.0, theta_dot],
            1.0e-9,
            &format!("inertial angular rate vs analytic line-of-sight rate at t = {t}"),
        );
    }
}

// -----------------------------------------------------------------------
// (11b) Time-bounds contract for trajectory-independent attitude modes
// -----------------------------------------------------------------------

#[test]
fn all_attitude_modes_reject_out_of_span_and_non_finite_times() {
    let modes: Vec<(&str, ScriptedAttitudeMode)> = vec![
        (
            "InertialHold",
            ScriptedAttitudeMode::InertialHold {
                q_bi: QUAT_IDENTITY,
            },
        ),
        (
            "Spin",
            ScriptedAttitudeMode::Spin {
                q0_bi: QUAT_IDENTITY,
                axis_b: [0.0, 0.0, 1.0],
                rate_rad_s: 0.01,
                t0_s: 0.0,
            },
        ),
    ];
    for (name, mode) in modes {
        let eph = scripted_ephemeris(60.0, 600.0, mode);
        for &t in &[-0.1, 600.1, 1.0e6, -1.0e6, f64::NAN, f64::INFINITY] {
            assert!(
                matches!(eph.attitude_at(t), Err(LeibnizError::Validation(_))),
                "{name}: attitude_at({t}) must reject out-of-span/non-finite t",
            );
            assert!(
                matches!(eph.angular_rate_at(t), Err(LeibnizError::Validation(_))),
                "{name}: angular_rate_at({t}) must reject out-of-span/non-finite t",
            );
        }
        // Span-inclusive queries keep working.
        for &t in &[0.0, 300.0, 600.0] {
            assert!(eph.attitude_at(t).is_ok(), "{name}: attitude_at({t})");
            assert!(
                eph.angular_rate_at(t).is_ok(),
                "{name}: angular_rate_at({t})"
            );
        }
    }

    // A recorded source wider than the trajectory must still be clamped to
    // the trajectory span (the documented ephemeris validity span).
    let quats = vec![QUAT_IDENTITY, QUAT_IDENTITY];
    let rates = vec![[0.0; 3], [0.0; 3]];
    let wide = RecordedAttitudeSource::new(vec![-60.0, 3660.0], quats, rates)
        .expect("wide recorded source builds");
    let eph = TrajectoryTargetEphemeris::new(
        circular_trajectory(60.0, 3600.0),
        TargetAttitudeSource::Recorded(wide),
        None,
    )
    .expect("recorded ephemeris builds");
    for &t in &[-30.0, 3650.0] {
        assert!(
            matches!(eph.attitude_at(t), Err(LeibnizError::Validation(_))),
            "recorded attitude_at({t}) must reject t outside the trajectory span",
        );
        assert!(
            matches!(eph.angular_rate_at(t), Err(LeibnizError::Validation(_))),
            "recorded angular_rate_at({t}) must reject t outside the trajectory span",
        );
    }
    assert!(eph.attitude_at(3600.0).is_ok());
}

// -----------------------------------------------------------------------
// (12) Recorded attitude source
// -----------------------------------------------------------------------

#[test]
fn recorded_attitude_interpolates_between_knots() {
    let q0 = QUAT_IDENTITY;
    let q90 = quat_from_axis_angle([1.0, 0.0, 0.0], PI / 2.0).unwrap();
    let q45 = quat_from_axis_angle([1.0, 0.0, 0.0], PI / 4.0).unwrap();
    let source = RecordedAttitudeSource::new(
        vec![0.0, 100.0],
        vec![q0, q90],
        vec![[0.01, 0.0, 0.0], [0.02, 0.0, 0.0]],
    )
    .expect("recorded source builds");

    // Exact at knots (stored, sign-fixed values).
    assert_eq!(source.attitude_at(0.0).unwrap(), q0);
    assert_eq!(source.attitude_at(100.0).unwrap(), q90);
    assert_eq!(source.angular_rate_at(0.0).unwrap(), [0.01, 0.0, 0.0]);

    // Midpoint slerp is the 45 degree rotation; rate is linear.
    assert_quat_close(
        source.attitude_at(50.0).unwrap(),
        q45,
        1.0e-12,
        "recorded midpoint",
    );
    assert_vec3_close(
        source.angular_rate_at(50.0).unwrap(),
        [0.015, 0.0, 0.0],
        1.0e-15,
        "recorded midpoint rate",
    );

    // Out-of-span times are rejected.
    for &t in &[-0.001, 100.001, f64::NAN] {
        assert!(matches!(
            source.attitude_at(t),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            source.angular_rate_at(t),
            Err(LeibnizError::Validation(_)),
        ));
    }
}

#[test]
fn recorded_attitude_survives_sign_flipped_knot_chains() {
    // Knots 0.3 rad apart about x, every 100 s; knot 2 stored with the
    // opposite sign. The constructor's sign-chain canonicalization must keep
    // the interpolation on the short arc.
    let knot_angles = [0.0, 0.3, 0.6, 0.9];
    let times: Vec<f64> = (0..4).map(|i| i as f64 * 100.0).collect();
    let mut quats: Vec<Quat> = knot_angles
        .iter()
        .map(|&a| quat_from_axis_angle([1.0, 0.0, 0.0], a).unwrap())
        .collect();
    quats[2] = [-quats[2][0], -quats[2][1], -quats[2][2], -quats[2][3]];
    let rates = vec![[0.003, 0.0, 0.0]; 4];
    let source =
        RecordedAttitudeSource::new(times, quats, rates).expect("sign-flipped chain builds");

    // Sampling every 10 s must advance the attitude by ~0.03 rad per step;
    // an antipode crossing would show up as a near-pi jump.
    let mut prev = source.attitude_at(0.0).unwrap();
    let mut max_step = 0.0_f64;
    let mut t = 10.0;
    while t <= 300.0 {
        let cur = source.attitude_at(t).unwrap();
        max_step = max_step.max(quat_angle(quat_error(prev, cur)));
        prev = cur;
        t += 10.0;
    }
    assert!(
        max_step < 0.05,
        "interpolation across a sign-flipped knot must stay smooth \
         (max angle step {max_step} rad >= 0.05, knot spacing bound 0.3)",
    );
}

#[test]
fn recorded_span_must_cover_the_trajectory_span() {
    let quats = vec![QUAT_IDENTITY, QUAT_IDENTITY];
    let rates = vec![[0.0; 3], [0.0; 3]];
    let short = RecordedAttitudeSource::new(vec![0.0, 1800.0], quats.clone(), rates.clone())
        .expect("short recorded source builds");
    let err = match TrajectoryTargetEphemeris::new(
        circular_trajectory(60.0, 3600.0),
        TargetAttitudeSource::Recorded(short),
        None,
    ) {
        Ok(_) => panic!("recorded span [0, 1800] must not cover trajectory span [0, 3600]"),
        Err(err) => err,
    };
    assert!(matches!(err, LeibnizError::Validation(_)));
    let message = err.to_string();
    assert!(
        message.contains("1800") && message.contains("3600"),
        "coverage error must name both spans (got: {message})",
    );

    // A covering recorded span is accepted.
    let covering = RecordedAttitudeSource::new(vec![-60.0, 3660.0], quats, rates)
        .expect("covering recorded source builds");
    assert!(
        TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 3600.0),
            TargetAttitudeSource::Recorded(covering),
            None,
        )
        .is_ok(),
    );
}

// -----------------------------------------------------------------------
// (13) Determinism
// -----------------------------------------------------------------------

#[test]
fn independently_constructed_ephemerides_are_bit_identical() {
    let sun_fn = || -> SunPositionFn {
        Arc::new(move |t| {
            let (s, c) = (2.0 * PI / 86400.0 * t).sin_cos();
            Ok([1.5e8 * c, 1.5e8 * s, 0.0])
        })
    };
    let build = |mode: ScriptedAttitudeMode| {
        TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 3600.0),
            TargetAttitudeSource::Scripted(mode),
            Some(test_docking_port()),
        )
        .expect("ephemeris builds")
    };
    let make_modes = || -> Vec<ScriptedAttitudeMode> {
        vec![
            ScriptedAttitudeMode::LvlhHold,
            ScriptedAttitudeMode::SunPoint {
                boresight_b: [1.0, 0.0, 0.0],
                reference_b: [0.0, 0.0, 1.0],
                sun_position_km: sun_fn(),
            },
        ]
    };

    for (a_mode, b_mode) in make_modes().into_iter().zip(make_modes()) {
        let label = format!("{a_mode:?}");
        let a = build(a_mode);
        let b = build(b_mode);
        for i in 0..20 {
            let t = 2.5 + i as f64 * 179.0;
            let (ra, va) = a.state_at(t).unwrap();
            let (rb, vb) = b.state_at(t).unwrap();
            let qa = a.attitude_at(t).unwrap();
            let qb = b.attitude_at(t).unwrap();
            let wa = a.angular_rate_at(t).unwrap();
            let wb = b.angular_rate_at(t).unwrap();
            for k in 0..3 {
                assert_eq!(
                    ra[k].to_bits(),
                    rb[k].to_bits(),
                    "{label}: r[{k}] at t = {t}"
                );
                assert_eq!(
                    va[k].to_bits(),
                    vb[k].to_bits(),
                    "{label}: v[{k}] at t = {t}"
                );
                assert_eq!(
                    wa[k].to_bits(),
                    wb[k].to_bits(),
                    "{label}: w[{k}] at t = {t}"
                );
            }
            for k in 0..4 {
                assert_eq!(
                    qa[k].to_bits(),
                    qb[k].to_bits(),
                    "{label}: q[{k}] at t = {t}"
                );
            }
        }
    }
}
