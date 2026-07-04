//! M8 milestone key tests for the Clohessy–Wiltshire relative-motion model.
//!
//! Frame convention (frozen): target-centered RSW/LVLH — x radial (R),
//! y along-track (S), z cross-track (W); relative state `[x, y, z, vx, vy,
//! vz]` in km and km/s. CW is a guidance/planning model ONLY; the truth
//! reference here is full nonlinear two-body propagation.

use native_core::dynamics::rpo::{CwModel, RelativeMotionModel};

const MU_KM3_S2: f64 = 398600.4418;
const A_KM: f64 = 7000.0;

// ---------------------------------------------------------------------------
// Test-local vector helpers (independent of core internals).
// ---------------------------------------------------------------------------

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(v: [f64; 3]) -> f64 {
    dot(v, v).sqrt()
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(v: [f64; 3], s: f64) -> [f64; 3] {
    [v[0] * s, v[1] * s, v[2] * s]
}

/// Independent RSW/LVLH oracle: rows [r_hat, s_hat, w_hat] map inertial
/// vectors to LVLH components (x radial, y along-track, z cross-track).
fn rsw_rows(r: [f64; 3], v: [f64; 3]) -> [[f64; 3]; 3] {
    let r_hat = scale(r, 1.0 / norm(r));
    let h = cross(r, v);
    let w_hat = scale(h, 1.0 / norm(h));
    let s_hat = cross(w_hat, r_hat);
    [r_hat, s_hat, w_hat]
}

fn to_lvlh(c: &[[f64; 3]; 3], v_inertial: [f64; 3]) -> [f64; 3] {
    [
        dot(c[0], v_inertial),
        dot(c[1], v_inertial),
        dot(c[2], v_inertial),
    ]
}

fn to_inertial(c: &[[f64; 3]; 3], v_lvlh: [f64; 3]) -> [f64; 3] {
    // C is orthonormal with rows [r_hat, s_hat, w_hat]; transpose maps LVLH
    // components back to inertial.
    [
        c[0][0] * v_lvlh[0] + c[1][0] * v_lvlh[1] + c[2][0] * v_lvlh[2],
        c[0][1] * v_lvlh[0] + c[1][1] * v_lvlh[1] + c[2][1] * v_lvlh[2],
        c[0][2] * v_lvlh[0] + c[1][2] * v_lvlh[1] + c[2][2] * v_lvlh[2],
    ]
}

// ---------------------------------------------------------------------------
// Test-local fixed-step RK4 integrators.
// ---------------------------------------------------------------------------

fn rk4_step<const N: usize>(f: &impl Fn(&[f64; N]) -> [f64; N], y: &[f64; N], h: f64) -> [f64; N] {
    let k1 = f(y);
    let mut y2 = *y;
    for i in 0..N {
        y2[i] = y[i] + 0.5 * h * k1[i];
    }
    let k2 = f(&y2);
    let mut y3 = *y;
    for i in 0..N {
        y3[i] = y[i] + 0.5 * h * k2[i];
    }
    let k3 = f(&y3);
    let mut y4 = *y;
    for i in 0..N {
        y4[i] = y[i] + h * k3[i];
    }
    let k4 = f(&y4);
    let mut out = *y;
    for i in 0..N {
        out[i] = y[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    out
}

/// Integrate to exactly `t_end` with fixed step `dt` and a final partial step.
fn rk4_integrate<const N: usize>(
    f: &impl Fn(&[f64; N]) -> [f64; N],
    y0: [f64; N],
    t_end: f64,
    dt: f64,
) -> [f64; N] {
    let mut y = y0;
    let mut t = 0.0;
    while t + dt < t_end {
        y = rk4_step(f, &y, dt);
        t += dt;
    }
    let remainder = t_end - t;
    if remainder > 0.0 {
        y = rk4_step(f, &y, remainder);
    }
    y
}

/// Linear HCW right-hand side for mean motion `n` (autonomous):
/// xdd - 2 n yd - 3 n^2 x = 0; ydd + 2 n xd = 0; zdd + n^2 z = 0.
fn hcw_rhs(n: f64) -> impl Fn(&[f64; 6]) -> [f64; 6] {
    move |y: &[f64; 6]| {
        [
            y[3],
            y[4],
            y[5],
            2.0 * n * y[4] + 3.0 * n * n * y[0],
            -2.0 * n * y[3],
            -n * n * y[2],
        ]
    }
}

/// Nonlinear two-body right-hand side (autonomous), km and km/s.
fn two_body_rhs(y: &[f64; 6]) -> [f64; 6] {
    let r = [y[0], y[1], y[2]];
    let r_norm = norm(r);
    let factor = -MU_KM3_S2 / (r_norm * r_norm * r_norm);
    [
        y[3],
        y[4],
        y[5],
        factor * y[0],
        factor * y[1],
        factor * y[2],
    ]
}

// ---------------------------------------------------------------------------
// Test-local LVLH <-> inertial state mappings (transport theorem).
// ---------------------------------------------------------------------------

/// Build an inertial chaser state from a desired LVLH relative state
/// (rho, rho_dot) about the given inertial target state.
fn chaser_from_relative(
    r_t: [f64; 3],
    v_t: [f64; 3],
    rho: [f64; 3],
    rho_dot: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let c = rsw_rows(r_t, v_t);
    let omega_i = scale(cross(r_t, v_t), 1.0 / (norm(r_t) * norm(r_t)));
    let delta_r = to_inertial(&c, rho);
    let r_c = add(r_t, delta_r);
    let v_c = add(add(v_t, to_inertial(&c, rho_dot)), cross(omega_i, delta_r));
    (r_c, v_c)
}

/// Recover the true LVLH relative state from inertial target/chaser states.
fn relative_from_inertial(
    r_t: [f64; 3],
    v_t: [f64; 3],
    r_c: [f64; 3],
    v_c: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let c = rsw_rows(r_t, v_t);
    let omega_i = scale(cross(r_t, v_t), 1.0 / (norm(r_t) * norm(r_t)));
    let delta_r = sub(r_c, r_t);
    let rho = to_lvlh(&c, delta_r);
    let rho_dot = to_lvlh(&c, sub(sub(v_c, v_t), cross(omega_i, delta_r)));
    (rho, rho_dot)
}

fn circular_target_state() -> ([f64; 3], [f64; 3]) {
    let speed = (MU_KM3_S2 / A_KM).sqrt();
    ([A_KM, 0.0, 0.0], [0.0, speed, 0.0])
}

fn split6(y: &[f64; 6]) -> ([f64; 3], [f64; 3]) {
    ([y[0], y[1], y[2]], [y[3], y[4], y[5]])
}

fn join6(r: [f64; 3], v: [f64; 3]) -> [f64; 6] {
    [r[0], r[1], r[2], v[0], v[1], v[2]]
}

// ---------------------------------------------------------------------------
// (7) MILESTONE KEY TEST: STM vs linear ODE at machine precision.
// ---------------------------------------------------------------------------

#[test]
fn cw_stm_matches_linear_ode_at_machine_precision_over_one_period() {
    let model = CwModel::from_mu_and_radius(MU_KM3_S2, A_KM).expect("model");
    let n = model.mean_motion_rad_s();
    let period = 2.0 * std::f64::consts::PI / n;

    let state0 = [0.5, -1.2, 0.3, 1e-4, 2e-4, -1e-4];
    let ode_state = rk4_integrate(&hcw_rhs(n), state0, period, 0.5);
    let stm_state = model.propagate(&state0, period).expect("propagate");

    for axis in 0..3 {
        assert!(
            (ode_state[axis] - stm_state[axis]).abs() < 1e-9,
            "position axis {axis}: ode {} vs stm {}",
            ode_state[axis],
            stm_state[axis]
        );
        assert!(
            (ode_state[axis + 3] - stm_state[axis + 3]).abs() < 1e-11,
            "velocity axis {axis}: ode {} vs stm {}",
            ode_state[axis + 3],
            stm_state[axis + 3]
        );
    }
}

// ---------------------------------------------------------------------------
// (8) MILESTONE KEY TEST: CW vs nonlinear truth, quadratic error scaling.
// ---------------------------------------------------------------------------

/// Nonlinear-truth CW position error norm at P/4 for a relative offset
/// scaled by `scale_factor`.
fn cw_position_error_at_quarter_period(model: &CwModel, scale_factor: f64) -> f64 {
    let period = 2.0 * std::f64::consts::PI / model.mean_motion_rad_s();
    let tof = period / 4.0;

    let (r_t0, v_t0) = circular_target_state();
    let rho0 = scale([0.3, -1.0, 0.2], scale_factor);
    let rho_dot0 = scale([1e-5, 2e-5, 0.0], scale_factor);
    let (r_c0, v_c0) = chaser_from_relative(r_t0, v_t0, rho0, rho_dot0);

    let target_f = rk4_integrate(&two_body_rhs, join6(r_t0, v_t0), tof, 1.0);
    let chaser_f = rk4_integrate(&two_body_rhs, join6(r_c0, v_c0), tof, 1.0);
    let (r_tf, v_tf) = split6(&target_f);
    let (r_cf, v_cf) = split6(&chaser_f);
    let (rho_true, _) = relative_from_inertial(r_tf, v_tf, r_cf, v_cf);

    let cw_state = model
        .propagate(&join6(rho0, rho_dot0), tof)
        .expect("CW propagate");
    let rho_cw = [cw_state[0], cw_state[1], cw_state[2]];

    norm(sub(rho_true, rho_cw))
}

#[test]
fn cw_error_vs_nonlinear_truth_scales_quadratically() {
    let model = CwModel::from_mu_and_radius(MU_KM3_S2, A_KM).expect("model");

    let err_small = cw_position_error_at_quarter_period(&model, 0.1);
    let err_large = cw_position_error_at_quarter_period(&model, 1.0);

    assert!(
        err_small < 1e-4,
        "absolute CW error at 0.1 km scale is {err_small} km, expected below 1e-4 km"
    );
    let ratio = err_large / err_small;
    assert!(
        (30.0..=300.0).contains(&ratio),
        "error ratio err(1.0)/err(0.1) = {ratio} (err_small {err_small}, err_large {err_large}), \
         expected within [30, 300] for quadratic scaling"
    );
}

// ---------------------------------------------------------------------------
// (9) Two-impulse solution executed in the nonlinear truth simulation.
// ---------------------------------------------------------------------------

#[test]
fn cw_two_impulse_solution_hits_target_in_nonlinear_truth() {
    let model = CwModel::from_mu_and_radius(MU_KM3_S2, A_KM).expect("model");
    let period = 2.0 * std::f64::consts::PI / model.mean_motion_rad_s();
    let tof = period / 4.0;

    // Same v-bar hop as the inline self-consistency test.
    let rho0 = [0.0, -2.0, 0.0];
    let rho_dot0 = [0.0; 3];
    let rf = [0.0, -0.5, 0.0];
    let vf = [0.0; 3];
    let solution = model
        .solve_two_impulse(rho0, rho_dot0, rf, vf, tof)
        .expect("two-impulse solution");

    let (r_t0, v_t0) = circular_target_state();
    let (r_c0, v_c0) = chaser_from_relative(r_t0, v_t0, rho0, rho_dot0);

    // Apply dv1 in inertial coordinates at the departure epoch.
    let c0 = rsw_rows(r_t0, v_t0);
    let v_c0_burned = add(v_c0, to_inertial(&c0, solution.dv1_lvlh_km_s));

    // Coast both vehicles through the nonlinear truth dynamics.
    let target_f = rk4_integrate(&two_body_rhs, join6(r_t0, v_t0), tof, 1.0);
    let chaser_f = rk4_integrate(&two_body_rhs, join6(r_c0, v_c0_burned), tof, 1.0);
    let (r_tf, v_tf) = split6(&target_f);
    let (r_cf, v_cf) = split6(&chaser_f);

    // Apply dv2 at the arrival epoch (position is unaffected by the burn).
    let c1 = rsw_rows(r_tf, v_tf);
    let v_cf_burned = add(v_cf, to_inertial(&c1, solution.dv2_lvlh_km_s));
    let (rho_final, _) = relative_from_inertial(r_tf, v_tf, r_cf, v_cf_burned);

    let miss = norm(sub(rho_final, rf));
    assert!(
        miss < 5e-3,
        "nonlinear two-impulse miss is {miss} km (final rho {rho_final:?}), expected below 5e-3 km"
    );

    // Sanity: the solution reports a positive, finite total delta-v.
    assert!(solution.total_dv_km_s.is_finite() && solution.total_dv_km_s > 0.0);
    assert_eq!(
        solution.transfer_departure_velocity_lvlh_km_s,
        [
            rho_dot0[0] + solution.dv1_lvlh_km_s[0],
            rho_dot0[1] + solution.dv1_lvlh_km_s[1],
            rho_dot0[2] + solution.dv1_lvlh_km_s[2],
        ]
    );
}
