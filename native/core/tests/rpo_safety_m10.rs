//! M10 integration tests: RPO safety conditions, positive-safe margins,
//! event closures, bisection, and passive-abort screening.
//!
//! Public API only. Frozen conventions: scalar-first Hamilton
//! `[qw, qx, qy, qz]` body-to-inertial quaternions; translational km/km/s;
//! rotational SI; target LVLH from the RSW basis (rows R, S, W); safety
//! margins POSITIVE-SAFE (above 0 safe, at or below 0 violated).

use std::{f64::consts::FRAC_PI_2, sync::Arc};

use native_core::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        rpo::{
            ApproachProfile, CwModel, KeepOutZoneShape, PassiveAbortConfig, RelativeMotionModel,
            RelativeState, SafetyConditionSpec, SafetyConfig, SafetyEventKind, SafetyMonitor,
            ScriptedAttitudeMode, TargetAttitudeSource, TrajectoryTargetEphemeris, ViolationPolicy,
            bisect_margin_crossing, build_safety_event_fn, closing_rate_margin, corridor_margin,
            koz_margin, passive_abort_min_margin,
        },
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::Frame,
    math::numerics::math::{add3, cross3, norm3, scale3, transpose_mul_mat3_vec3},
    runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout},
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const R_KM: f64 = 7000.0;

// -----------------------------------------------------------------------
// Helpers (mirroring the rpo_target_ephemeris_m8 construction pattern)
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

/// RSW/LVLH basis rows (R, S, W) from an inertial state — the same
/// construction as the crate-private `rsw_basis_from_rv`.
fn rsw_rows(r: [f64; 3], v: [f64; 3]) -> [[f64; 3]; 3] {
    let r_hat = scale3(r, 1.0 / norm3(r));
    let h = cross3(r, v);
    let w_hat = scale3(h, 1.0 / norm3(h));
    let s_hat = cross3(w_hat, r_hat);
    [r_hat, s_hat, w_hat]
}

/// Relative state whose LVLH position/velocity are purely radial: exact
/// `range_km` and `range_rate_km_s` by construction (phase-0 circular
/// orbit, where the RSW basis is the identity).
fn rel_radial(range_km: f64, range_rate_km_s: f64) -> RelativeState {
    let (r_t, v_t, _) = circular_state(0.0);
    let r_c = [r_t[0] + range_km, r_t[1], r_t[2]];
    let v_c = [v_t[0] + range_rate_km_s, v_t[1], v_t[2]];
    RelativeState::compute_translational(r_t, v_t, r_c, v_c).expect("radial relative state")
}

/// Relative state with an exact LVLH offset (position and velocity) at
/// phase 0: the inverse frame construction `dr_I = C_LI^T dr_L`,
/// `dv_I = C_LI^T dv_L + omega_I x dr_I` (the RPO component prepare
/// pattern).
fn rel_lvlh_offset(dr_lvlh_km: [f64; 3], dv_lvlh_km_s: [f64; 3]) -> RelativeState {
    let (r_t, v_t, _) = circular_state(0.0);
    let c_li = rsw_rows(r_t, v_t);
    let dr_i = transpose_mul_mat3_vec3(&c_li, dr_lvlh_km);
    let omega_i = scale3(cross3(r_t, v_t), 1.0 / (R_KM * R_KM));
    let dv_i = add3(
        transpose_mul_mat3_vec3(&c_li, dv_lvlh_km_s),
        cross3(omega_i, dr_i),
    );
    RelativeState::compute_translational(r_t, v_t, add3(r_t, dr_i), add3(v_t, dv_i))
        .expect("LVLH-offset relative state")
}

/// Coupled rigid-body flat state at `t`: target circular state plus an
/// LVLH offset rotated to inertial (translational block first, identity
/// quaternion, zero rates).
fn chaser_flat_state(
    t: f64,
    dr_lvlh_km: [f64; 3],
    dv_lvlh_km_s: [f64; 3],
    layout: RigidBodyLayout,
) -> Vec<f64> {
    let (r_t, v_t, _) = circular_state(t);
    let c_li = rsw_rows(r_t, v_t);
    let dr_i = transpose_mul_mat3_vec3(&c_li, dr_lvlh_km);
    let omega_i = scale3(cross3(r_t, v_t), 1.0 / (R_KM * R_KM));
    let dv_i = add3(
        transpose_mul_mat3_vec3(&c_li, dv_lvlh_km_s),
        cross3(omega_i, dr_i),
    );
    let r_c = add3(r_t, dr_i);
    let v_c = add3(v_t, dv_i);
    let mut y = vec![0.0; layout.dim()];
    y[..3].copy_from_slice(&r_c);
    y[3..6].copy_from_slice(&v_c);
    // Identity quaternion at the quat block (scalar-first), zero rates.
    y[layout.quat_offset()] = 1.0;
    y
}

fn sphere(radius_km: f64, policy: ViolationPolicy) -> SafetyConditionSpec {
    SafetyConditionSpec::KeepOutZone {
        shape: KeepOutZoneShape::Sphere { radius_km },
        policy,
    }
}

// -----------------------------------------------------------------------
// (1) Margin closed forms
// -----------------------------------------------------------------------

#[test]
fn sphere_koz_margin_is_exact_signed_distance() {
    let shape = KeepOutZoneShape::Sphere { radius_km: 4.0 };
    let margin = koz_margin(&shape, [3.0, 4.0, 0.0]).expect("finite sphere margin");
    assert!(
        (margin - 1.0).abs() <= 1e-12,
        "sphere margin at norm-5 point with radius 4 should be 1.0, got {margin}"
    );
    // Boundary and inside.
    assert!(koz_margin(&shape, [0.0, 4.0, 0.0]).unwrap().abs() <= 1e-12);
    assert!(koz_margin(&shape, [1.0, 0.0, 0.0]).unwrap() < 0.0);
}

#[test]
fn ellipsoid_koz_margin_is_zero_on_surface_and_sign_consistent() {
    let semi_axes_km = [2.0, 1.0, 0.5];
    let shape = KeepOutZoneShape::Ellipsoid { semi_axes_km };
    // Surface point [a1, 0, 0]: rho = 1 exactly.
    let on_surface = koz_margin(&shape, [semi_axes_km[0], 0.0, 0.0]).unwrap();
    assert!(
        on_surface.abs() <= 1e-12,
        "ellipsoid margin on the surface should be 0, got {on_surface}"
    );
    // Just outside / just inside along the same axis.
    assert!(koz_margin(&shape, [semi_axes_km[0] + 1e-6, 0.0, 0.0]).unwrap() > 0.0);
    assert!(koz_margin(&shape, [semi_axes_km[0] - 1e-6, 0.0, 0.0]).unwrap() < 0.0);
    // Other surface points too.
    assert!(
        koz_margin(&shape, [0.0, 0.0, semi_axes_km[2]])
            .unwrap()
            .abs()
            <= 1e-12
    );
}

#[test]
fn corridor_margin_on_cone_boundary_is_max_of_zero_and_range_gate() {
    let axis = [1.0, 0.0, 0.0];
    let half_angle: f64 = 0.3;
    let applies_within = 10.0;
    // Point exactly on the cone at range 2 km (inside the activation
    // range): margin = max(0, 2 - 10) = 0.
    let range = 2.0;
    let p = [range * half_angle.cos(), range * half_angle.sin(), 0.0];
    let margin = corridor_margin(axis, half_angle, applies_within, p).unwrap();
    assert!(
        margin.abs() <= 1e-12,
        "on-cone margin inside the activation range should be 0, got {margin}"
    );
    // Same direction but outside the activation range: the gate term wins,
    // margin = max(0, 12 - 10) = 2.
    let range_out = 12.0;
    let p_out = [
        range_out * half_angle.cos(),
        range_out * half_angle.sin(),
        0.0,
    ];
    let margin_out = corridor_margin(axis, half_angle, applies_within, p_out).unwrap();
    assert!(
        (margin_out - 2.0).abs() <= 1e-12,
        "on-cone margin outside the activation range should be 2.0, got {margin_out}"
    );
    // Degenerate position at the target counts as inside the corridor.
    let degenerate = corridor_margin(axis, half_angle, applies_within, [0.0; 3]).unwrap();
    assert!((degenerate - half_angle).abs() <= 1e-15);
}

#[test]
fn closing_rate_margin_is_exact_at_knot_points() {
    // Envelope in the frozen ApproachProfile glideslope convention
    // (strictly decreasing ranges, negative rates): max closing 2e-3 km/s
    // at 2 km, 1e-3 km/s at 1 km.
    let profile = ApproachProfile::new(vec![(2.0, -2e-3), (1.0, -1e-3)]).expect("profile");
    // Closing exactly at the envelope at a knot: margin 0 exactly.
    let at_limit = closing_rate_margin(&profile, 1.0, -1e-3).unwrap();
    assert!(
        at_limit.abs() <= 1e-12,
        "margin at the envelope limit should be 0, got {at_limit}"
    );
    // Holding (zero range rate) at a knot: full headroom.
    let holding = closing_rate_margin(&profile, 2.0, 0.0).unwrap();
    assert!(
        (holding - 2e-3).abs() <= 1e-12,
        "holding margin at the 2 km knot should be 2e-3, got {holding}"
    );
    // Closing too fast: violated.
    assert!(closing_rate_margin(&profile, 1.0, -2e-3).unwrap() < 0.0);
    // Opening: safe.
    assert!(closing_rate_margin(&profile, 1.0, 1e-3).unwrap() > 0.0);
}

// -----------------------------------------------------------------------
// (2) Analytic KOZ crossing epoch via bisection
// -----------------------------------------------------------------------

#[test]
fn bisection_locates_analytic_koz_crossing_epoch_to_nanoseconds() {
    // Radial approach at constant speed: g(t) = x0 - v t - R with x0 = 2.0,
    // v = 1e-3 km/s, R = 0.5 km; root exactly at t* = 1500 s.
    let x0 = 2.0;
    let v = 1e-3;
    let radius = 0.5;
    let g = |t: f64| -> Result<f64, LeibnizError> { Ok(x0 - v * t - radius) };
    // On the inbound leg (x above 0) this g IS the sphere koz margin.
    let shape = KeepOutZoneShape::Sphere { radius_km: radius };
    for t in [0.0, 500.0, 1400.0] {
        let from_koz = koz_margin(&shape, [x0 - v * t, 0.0, 0.0]).unwrap();
        assert!((g(t).unwrap() - from_koz).abs() <= 1e-15);
    }
    let g_lo = g(0.0).unwrap();
    let g_hi = g(3000.0).unwrap();
    let t_star = bisect_margin_crossing(g, 0.0, 3000.0, g_lo, g_hi, 1e-9, 80)
        .expect("bracketed bisection succeeds");
    assert!(
        (t_star - 1500.0).abs() <= 1e-9,
        "KOZ crossing epoch should be 1500 s to 1e-9, got {t_star}"
    );
}

// -----------------------------------------------------------------------
// (3) Analytic cone crossing epoch via bisection
// -----------------------------------------------------------------------

#[test]
fn bisection_locates_analytic_cone_crossing_epoch_to_nanoseconds() {
    // In-plane rotation at constant rate w from theta0 = 0: theta(t) = w t,
    // so the half-angle 0.2 rad cone is crossed at t* = 200 s exactly.
    // Range 0.1 km stays below the 1.0 km activation range, so the gate
    // term stays negative and the margin is half_angle - theta.
    let axis = [1.0, 0.0, 0.0];
    let half_angle = 0.2;
    let applies_within = 1.0;
    let range = 0.1;
    let w = 1e-3;
    let g = |t: f64| -> Result<f64, LeibnizError> {
        let theta = w * t;
        let p = [range * theta.cos(), range * theta.sin(), 0.0];
        corridor_margin(axis, half_angle, applies_within, p)
    };
    let g_lo = g(0.0).unwrap();
    let g_hi = g(400.0).unwrap();
    assert!(g_lo > 0.0 && g_hi <= 0.0, "bracket must straddle the cone");
    let t_star = bisect_margin_crossing(g, 0.0, 400.0, g_lo, g_hi, 1e-9, 80)
        .expect("bracketed bisection succeeds");
    assert!(
        (t_star - 200.0).abs() <= 1e-9,
        "cone crossing epoch should be 200 s to 1e-9, got {t_star}"
    );
}

// -----------------------------------------------------------------------
// (4) Event closure over a real target ephemeris
// -----------------------------------------------------------------------

#[test]
fn event_closure_margin_matches_koz_margin_over_real_ephemeris() {
    let ephemeris = TrajectoryTargetEphemeris::new(
        circular_trajectory(10.0, 600.0),
        TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
        None,
    )
    .expect("scripted ephemeris builds");
    let layout = RigidBodyLayout::new(true, false, 0, 0).expect("coupled layout");

    let radius = 0.5;
    let config = SafetyConfig {
        conditions: vec![sphere(radius, ViolationPolicy::Terminate)],
        passive_abort: None,
    };
    let monitor = SafetyMonitor::new(&config).expect("monitor builds");
    let snapshot = monitor.armed_snapshot();
    assert_eq!(snapshot.len(), 1);
    assert!(
        build_safety_event_fn(Vec::new(), &ephemeris, layout).is_err(),
        "no armed condition is explicit absence, not an infinite event margin"
    );
    let attitude_only = RigidBodyLayout::new(false, false, 0, 0).expect("attitude-only layout");
    assert!(
        build_safety_event_fn(snapshot.clone(), &ephemeris, attitude_only).is_err(),
        "an event closure cannot index translation from an attitude-only layout"
    );
    let event_fn = build_safety_event_fn(snapshot, &ephemeris, layout)
        .expect("nonempty armed event closure builds");

    // Grid-time samples (exact trajectory rows): offset norms straddling
    // the sphere radius.
    let outside_offset = [1.0, 0.0, 0.0];
    let inside_offset = [0.3, 0.0, 0.0];
    let y_outside = chaser_flat_state(100.0, outside_offset, [0.0; 3], layout);
    let y_inside = chaser_flat_state(200.0, inside_offset, [0.0; 3], layout);

    let margin_outside = event_fn(100.0, &y_outside).expect("closure evaluates");
    let margin_inside = event_fn(200.0, &y_inside).expect("closure evaluates");
    assert!(event_fn(f64::NAN, &y_outside).is_err());
    let mut nonfinite_state = y_outside.clone();
    nonfinite_state[0] = f64::NAN;
    assert!(event_fn(100.0, &nonfinite_state).is_err());
    assert!(event_fn(100.0, &y_outside[..6]).is_err());

    assert!(
        margin_outside > 0.0 && margin_inside <= 0.0,
        "closure margin must flip sign across the sphere boundary \
         (got {margin_outside} then {margin_inside})"
    );

    // Frame round-trip: closure margin equals the direct koz margin of the
    // constructed LVLH offset within 1e-9.
    let shape = KeepOutZoneShape::Sphere { radius_km: radius };
    let expected_outside = koz_margin(&shape, outside_offset).unwrap();
    let expected_inside = koz_margin(&shape, inside_offset).unwrap();
    assert!(
        (margin_outside - expected_outside).abs() <= 1e-9,
        "closure margin {margin_outside} vs constructed offset margin {expected_outside}"
    );
    assert!(
        (margin_inside - expected_inside).abs() <= 1e-9,
        "closure margin {margin_inside} vs constructed offset margin {expected_inside}"
    );
}

// -----------------------------------------------------------------------
// (5) Monitor semantics
// -----------------------------------------------------------------------

#[test]
fn boundary_step_terminate_fires_at_margin_exactly_zero() {
    let config = SafetyConfig {
        conditions: vec![sphere(4.0, ViolationPolicy::Terminate)],
        passive_abort: None,
    };
    let mut monitor = SafetyMonitor::new(&config).expect("monitor builds");
    // Range exactly on the sphere surface: margin 0 exactly, and
    // at-or-below-zero fires.
    let rel = rel_radial(4.0, 0.0);
    let step = monitor.boundary_step(0.0, &rel).unwrap();
    assert_eq!(step.margins.len(), 1);
    assert_eq!(step.margins[0], 0.0, "on-surface margin must be exactly 0");
    assert_eq!(step.terminate, Some(0), "terminate fires at margin 0");
    assert_eq!(
        step.abort, None,
        "abort is not evaluated when terminate fires"
    );
}

#[test]
fn boundary_step_abort_fires_once_then_latches() {
    let config = SafetyConfig {
        conditions: vec![sphere(1.0, ViolationPolicy::Abort)],
        passive_abort: None,
    };
    let mut monitor = SafetyMonitor::new(&config).expect("monitor builds");
    assert_eq!(monitor.armed_indices(), vec![0]);

    // Safe step first, so the violation step records a boundary crossing.
    let step_safe = monitor.boundary_step(0.0, &rel_radial(2.0, 0.0)).unwrap();
    assert_eq!(step_safe.abort, None);
    assert!(
        step_safe.events.is_empty(),
        "first step has no previous margin"
    );

    let step_violated = monitor.boundary_step(10.0, &rel_radial(0.5, 0.0)).unwrap();
    assert_eq!(step_violated.abort, Some(0), "abort fires on the violation");
    assert_eq!(step_violated.terminate, None);
    assert_eq!(
        step_violated.events.len(),
        1,
        "one boundary-crossing record"
    );
    let event = &step_violated.events[0];
    assert_eq!(event.kind, SafetyEventKind::BoundaryCrossing);
    assert_eq!(event.condition_index, 0);
    assert_eq!(event.condition_id, "koz[0]");
    assert_eq!(event.policy, ViolationPolicy::Abort);
    assert!(event.margin <= 0.0);
    assert_eq!(event.t_s, 10.0);

    // The fired abort latches: still violated, but no re-fire and the
    // armed set shrinks.
    let step_again = monitor.boundary_step(20.0, &rel_radial(0.5, 0.0)).unwrap();
    assert_eq!(step_again.abort, None, "latched abort never re-fires");
    assert!(
        monitor.armed_indices().is_empty(),
        "latched condition disarms"
    );
    assert!(
        monitor
            .min_armed_margin(&rel_radial(0.5, 0.0))
            .unwrap()
            .is_none(),
        "no armed margin once everything is latched"
    );
}

#[test]
fn range_crossing_records_event_and_is_never_armed() {
    let config = SafetyConfig {
        conditions: vec![SafetyConditionSpec::RangeCrossing {
            range_km: 5.0,
            direction: -1,
            policy: ViolationPolicy::Log,
        }],
        passive_abort: None,
    };
    let mut monitor = SafetyMonitor::new(&config).expect("monitor builds");
    assert!(
        monitor.armed_indices().is_empty(),
        "range crossings never arm in-segment events"
    );

    let step_outside = monitor.boundary_step(0.0, &rel_radial(6.0, 0.0)).unwrap();
    assert!(step_outside.events.is_empty());

    let step_inbound = monitor.boundary_step(10.0, &rel_radial(4.0, 0.0)).unwrap();
    assert_eq!(step_inbound.events.len(), 1, "inbound crossing recorded");
    let event = &step_inbound.events[0];
    assert_eq!(event.kind, SafetyEventKind::RangeCrossing);
    assert_eq!(event.condition_id, "range_crossing[0]");
    assert_eq!(event.condition_index, 0);
    assert_eq!(step_inbound.terminate, None);
    assert_eq!(step_inbound.abort, None);

    // Moving back out is a rising crossing: direction -1 does not fire.
    let step_outbound = monitor.boundary_step(20.0, &rel_radial(6.0, 0.0)).unwrap();
    assert!(step_outbound.events.is_empty());
}

#[test]
fn range_crossing_with_abort_policy_is_rejected_at_validate() {
    let spec = SafetyConditionSpec::RangeCrossing {
        range_km: 5.0,
        direction: -1,
        policy: ViolationPolicy::Abort,
    };
    assert!(matches!(spec.validate(), Err(LeibnizError::Validation(_))));
    let config = SafetyConfig {
        conditions: vec![spec],
        passive_abort: None,
    };
    assert!(matches!(
        SafetyMonitor::new(&config),
        Err(LeibnizError::Validation(_))
    ));
}

#[test]
fn condition_ids_use_the_config_list_index() {
    let config = SafetyConfig {
        conditions: vec![
            sphere(1.0, ViolationPolicy::Log),
            SafetyConditionSpec::ApproachCorridor {
                axis_lvlh: [0.0, 1.0, 0.0],
                half_angle_rad: 0.2,
                applies_within_range_km: 1.0,
                policy: ViolationPolicy::Abort,
            },
            SafetyConditionSpec::ClosingRateEnvelope {
                knots: vec![(0.1, 1e-4), (2.0, 2e-3)],
                policy: ViolationPolicy::Terminate,
            },
        ],
        passive_abort: None,
    };
    let monitor = SafetyMonitor::new(&config).expect("monitor builds");
    assert_eq!(monitor.condition_id(0), "koz[0]");
    assert_eq!(monitor.condition_id(1), "corridor[1]");
    assert_eq!(monitor.condition_id(2), "closing_rate[2]");
    assert_eq!(monitor.policy(1), ViolationPolicy::Abort);
    // Log-policy conditions never arm; Abort/Terminate ones do.
    assert_eq!(monitor.armed_indices(), vec![1, 2]);
}

// -----------------------------------------------------------------------
// (6) Passive-abort screen
// -----------------------------------------------------------------------

#[test]
fn passive_abort_screen_matches_independent_cw_sample_minimum() {
    let n = 0.00113;
    let cw = CwModel::new(n).expect("cw model");
    let radius = 0.5;
    let config = SafetyConfig {
        conditions: vec![sphere(radius, ViolationPolicy::Log)],
        passive_abort: Some(PassiveAbortConfig {
            horizon_s: 300.0,
            sample_count: 61,
            policy: ViolationPolicy::Log,
        }),
    };
    let monitor = SafetyMonitor::new(&config).expect("monitor builds");

    // Along-track offset closing on the target (CW closed form drives the
    // sample states).
    let rel = rel_lvlh_offset([0.0, 2.0, 0.0], [0.0, -1e-2, 0.0]);
    let screen_config = config.passive_abort.as_ref().unwrap();
    let result = passive_abort_min_margin(&cw, &rel, &monitor, screen_config)
        .expect("screen runs")
        .expect("an unlatched keep-out zone is screened");

    // Independent check: the same CW closed-form samples' koz margins.
    let state0 = rel.lvlh_state6();
    let mut expected = f64::INFINITY;
    for j in 0..screen_config.sample_count {
        let t_j = j as f64 * screen_config.horizon_s / (screen_config.sample_count - 1) as f64;
        let state_j = cw.propagate(&state0, t_j).expect("cw propagates");
        let p_j = [state_j[0], state_j[1], state_j[2]];
        expected = expected.min(norm3(p_j) - radius);
    }
    assert!(
        (result - expected).abs() <= 1e-12,
        "screen margin {result} vs independent CW minimum {expected}"
    );
    // The horizon covers the predicted keep-out entry: nonpositive margin.
    assert!(
        result <= 0.0,
        "long-horizon screen should predict the violation, got {result}"
    );

    // A short horizon stays clear of the zone: positive margin.
    let short = PassiveAbortConfig {
        horizon_s: 50.0,
        sample_count: 11,
        policy: ViolationPolicy::Log,
    };
    let short_margin = passive_abort_min_margin(&cw, &rel, &monitor, &short)
        .expect("short screen runs")
        .expect("an unlatched keep-out zone is screened");
    assert!(
        short_margin > 0.0,
        "short-horizon screen should stay safe, got {short_margin}"
    );
}

// -----------------------------------------------------------------------
// (7) Validation rejections
// -----------------------------------------------------------------------

#[test]
fn structural_validation_rejects_malformed_safety_inputs() {
    // Non-unit corridor axis.
    assert!(matches!(
        SafetyConditionSpec::ApproachCorridor {
            axis_lvlh: [1.0, 1.0, 0.0],
            half_angle_rad: 0.2,
            applies_within_range_km: 1.0,
            policy: ViolationPolicy::Log,
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    // Half angle at (or above) pi/2.
    assert!(matches!(
        SafetyConditionSpec::ApproachCorridor {
            axis_lvlh: [1.0, 0.0, 0.0],
            half_angle_rad: FRAC_PI_2,
            applies_within_range_km: 1.0,
            policy: ViolationPolicy::Log,
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    // One-knot closing-rate envelope.
    assert!(matches!(
        SafetyConditionSpec::ClosingRateEnvelope {
            knots: vec![(1.0, 1e-3)],
            policy: ViolationPolicy::Log,
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    // Non-increasing envelope ranges and non-positive rates.
    assert!(matches!(
        SafetyConditionSpec::ClosingRateEnvelope {
            knots: vec![(2.0, 2e-3), (1.0, 1e-3)],
            policy: ViolationPolicy::Log,
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    assert!(matches!(
        SafetyConditionSpec::ClosingRateEnvelope {
            knots: vec![(1.0, -1e-3), (2.0, 2e-3)],
            policy: ViolationPolicy::Log,
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    // Passive-abort sample_count of 1.
    assert!(matches!(
        PassiveAbortConfig {
            horizon_s: 100.0,
            sample_count: 1,
            policy: ViolationPolicy::Log,
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
    // Passive abort configured without any keep-out zone condition.
    assert!(matches!(
        SafetyConfig {
            conditions: vec![SafetyConditionSpec::RangeCrossing {
                range_km: 1.0,
                direction: 0,
                policy: ViolationPolicy::Log,
            }],
            passive_abort: Some(PassiveAbortConfig {
                horizon_s: 100.0,
                sample_count: 10,
                policy: ViolationPolicy::Log,
            }),
        }
        .validate(),
        Err(LeibnizError::Validation(_))
    ));
}
