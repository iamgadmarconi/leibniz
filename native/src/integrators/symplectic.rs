/// High-order explicit symplectic integrator for polynomial Hamiltonian systems.
///
/// Direct port of hiten's `symplectic.py` -- Tao recursive operator-splitting
/// in the extended phase space [Q, P, X, Y] with 3 DOF (hardcoded).
use pyo3::PyResult;

use crate::polynomial::PolynomialSystem;
use crate::utils::{bisection_update, bracket_converged, crossed_direction, event_crossed};

use super::{EventCallback, IntegrationResult};

const N_DOF: usize = 3;
const N_VARS: usize = 6;
const N_EXT: usize = 4 * N_DOF; // 12

// Q occupies indices 0..3, P occupies 3..6, X occupies 6..9, Y occupies 9..12
const Q_START: usize = 0;
const P_START: usize = N_DOF;
const X_START: usize = 2 * N_DOF;
const Y_START: usize = 3 * N_DOF;

// --------------------------------------------------------------------------
// Evaluation helpers
// --------------------------------------------------------------------------

/// Build a 6D evaluation point [q0,q1,q2,p0,p1,p2] from separate Q and P slices.
#[inline]
fn construct_eval_point(q: &[f64], p: &[f64]) -> [f64; N_VARS] {
    [q[0], q[1], q[2], p[0], p[1], p[2]]
}

/// Evaluate dH/dQ (length 3) at the given (Q, P).
#[inline]
fn eval_dh_dq(q: &[f64], p: &[f64], sys: &PolynomialSystem) -> [f64; N_DOF] {
    let pt = construct_eval_point(q, p);
    [
        sys.eval_dh_dq_component(0, &pt),
        sys.eval_dh_dq_component(1, &pt),
        sys.eval_dh_dq_component(2, &pt),
    ]
}

/// Evaluate dH/dP (length 3) at the given (Q, P).
#[inline]
fn eval_dh_dp(q: &[f64], p: &[f64], sys: &PolynomialSystem) -> [f64; N_DOF] {
    let pt = construct_eval_point(q, p);
    [
        sys.eval_dh_dp_component(0, &pt),
        sys.eval_dh_dp_component(1, &pt),
        sys.eval_dh_dp_component(2, &pt),
    ]
}

/// Compute the full Hamiltonian derivative dy/dt = [dH/dP, -dH/dQ] (length 6).
fn eval_hamiltonian_derivative(q: &[f64], p: &[f64], sys: &PolynomialSystem) -> Vec<f64> {
    let dh_dp = eval_dh_dp(q, p, sys);
    let dh_dq = eval_dh_dq(q, p, sys);
    vec![
        dh_dp[0], dh_dp[1], dh_dp[2], -dh_dq[0], -dh_dq[1], -dh_dq[2],
    ]
}

// --------------------------------------------------------------------------
// Tao frequency parameter
// --------------------------------------------------------------------------

/// omega = (c * delta)^(-order)
#[inline]
fn get_tao_omega(delta: f64, order: usize, c: f64) -> f64 {
    (c * delta).powi(-(order as i32))
}

// --------------------------------------------------------------------------
// Splitting operators (all mutate q_ext in-place)
// --------------------------------------------------------------------------

/// phi_a: P -= delta * dH/dQ(Q, Y);  X += delta * dH/dP(Q, Y)
fn phi_h_a_update(q_ext: &mut [f64; N_EXT], delta: f64, sys: &PolynomialSystem) {
    let q = &q_ext[Q_START..Q_START + N_DOF];
    let y = &q_ext[Y_START..Y_START + N_DOF];
    let dh_dq = eval_dh_dq(q, y, sys);
    let dh_dp = eval_dh_dp(q, y, sys);
    for i in 0..N_DOF {
        q_ext[P_START + i] -= delta * dh_dq[i];
        q_ext[X_START + i] += delta * dh_dp[i];
    }
}

/// phi_b: Q += delta * dH/dP(X, P);  Y -= delta * dH/dQ(X, P)
fn phi_h_b_update(q_ext: &mut [f64; N_EXT], delta: f64, sys: &PolynomialSystem) {
    let x = &q_ext[X_START..X_START + N_DOF];
    let p = &q_ext[P_START..P_START + N_DOF];
    let dh_dp = eval_dh_dp(x, p, sys);
    let dh_dq = eval_dh_dq(x, p, sys);
    for i in 0..N_DOF {
        q_ext[Q_START + i] += delta * dh_dp[i];
        q_ext[Y_START + i] -= delta * dh_dq[i];
    }
}

/// phi_c: rotation mixing (Q,X) and (P,Y) via cos/sin(2*omega*delta).
fn phi_omega_h_c_update(q_ext: &mut [f64; N_EXT], delta: f64, omega: f64) {
    let angle = 2.0 * omega * delta;
    let c = angle.cos();
    let s = angle.sin();

    for i in 0..N_DOF {
        let qi = q_ext[Q_START + i];
        let pi = q_ext[P_START + i];
        let xi = q_ext[X_START + i];
        let yi = q_ext[Y_START + i];

        let q_plus_x = qi + xi;
        let q_minus_x = qi - xi;
        let p_plus_y = pi + yi;
        let p_minus_y = pi - yi;

        q_ext[Q_START + i] = 0.5 * (q_plus_x + c * q_minus_x + s * p_minus_y);
        q_ext[P_START + i] = 0.5 * (p_plus_y - s * q_minus_x + c * p_minus_y);
        q_ext[X_START + i] = 0.5 * (q_plus_x - c * q_minus_x - s * p_minus_y);
        q_ext[Y_START + i] = 0.5 * (p_plus_y + s * q_minus_x - c * p_minus_y);
    }
}

// --------------------------------------------------------------------------
// Recursive composition
// --------------------------------------------------------------------------

/// Apply the recursive symplectic update of the given order.
///
/// order=2: a(dt/2) o b(dt/2) o c(dt) o b(dt/2) o a(dt/2)
/// order>2: triple composition with gamma = 1/(2 - 2^(1/(order+1)))
fn recursive_update(
    q_ext: &mut [f64; N_EXT],
    timestep: f64,
    order: usize,
    omega: f64,
    sys: &PolynomialSystem,
) {
    if order == 2 {
        phi_h_a_update(q_ext, 0.5 * timestep, sys);
        phi_h_b_update(q_ext, 0.5 * timestep, sys);
        phi_omega_h_c_update(q_ext, timestep, omega);
        phi_h_b_update(q_ext, 0.5 * timestep, sys);
        phi_h_a_update(q_ext, 0.5 * timestep, sys);
    } else {
        let gamma = 1.0 / (2.0 - 2.0_f64.powf(1.0 / (order as f64 + 1.0)));
        let lower = order - 2;
        recursive_update(q_ext, gamma * timestep, lower, omega, sys);
        recursive_update(q_ext, (1.0 - 2.0 * gamma) * timestep, lower, omega, sys);
        recursive_update(q_ext, gamma * timestep, lower, omega, sys);
    }
}

// --------------------------------------------------------------------------
// Hermite interpolation for event refinement
// --------------------------------------------------------------------------

/// Cubic Hermite interpolant between two states.
fn hermite_eval_dense(y0: &[f64], f0: &[f64], y1: &[f64], f1: &[f64], x: f64, h: f64) -> Vec<f64> {
    let dim = y0.len();
    let x2 = x * x;
    let x3 = x2 * x;
    let h00 = 2.0 * x3 - 3.0 * x2 + 1.0;
    let h10 = x3 - 2.0 * x2 + x;
    let h01 = -2.0 * x3 + 3.0 * x2;
    let h11 = x3 - x2;
    let mut y = vec![0.0; dim];
    for d in 0..dim {
        y[d] = h00 * y0[d] + h10 * (h * f0[d]) + h01 * y1[d] + h11 * (h * f1[d]);
    }
    y
}

/// Bisection on the Hermite interpolant to locate an event zero-crossing.
fn hermite_refine_event(
    event_fn: &mut EventCallback<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    _t1: f64,
    y1: &[f64],
    f1: &[f64],
    h: f64,
    direction: i32,
    xtol: f64,
    gtol: f64,
) -> PyResult<(f64, Vec<f64>)> {
    let mut a = 0.0_f64;
    let mut b = 1.0_f64;
    let mut g_left = event_fn(t0, y0)?;
    let max_iter = 128;

    for _ in 0..max_iter {
        let mid = 0.5 * (a + b);
        let y_mid = hermite_eval_dense(y0, f0, y1, f1, mid, h);
        let g_mid = event_fn(t0 + mid * h, &y_mid)?;

        if g_mid.abs() <= gtol {
            let t_hit = t0 + mid * h;
            let y_hit = hermite_eval_dense(y0, f0, y1, f1, mid, h);
            return Ok((t_hit, y_hit));
        }

        let crossed = crossed_direction(g_left, g_mid, direction);
        let (a2, b2, gl2) = bisection_update(a, b, g_left, mid, g_mid, crossed);
        a = a2;
        b = b2;
        g_left = gl2;

        if bracket_converged(a, b, h, xtol) {
            break;
        }
    }

    let x_hit = b;
    let t_hit = t0 + x_hit * h;
    let y_hit = hermite_eval_dense(y0, f0, y1, f1, x_hit, h);
    Ok((t_hit, y_hit))
}

// --------------------------------------------------------------------------
// Main integration loop (no events)
// --------------------------------------------------------------------------

pub fn integrate_symplectic(
    y0: &[f64],
    t_vals: &[f64],
    sys: &PolynomialSystem,
    order: usize,
    c_omega: f64,
) -> IntegrationResult {
    let n_pts = t_vals.len();
    let dim = 2 * N_DOF;

    let mut times = Vec::with_capacity(n_pts);
    let mut states: Vec<Vec<f64>> = Vec::with_capacity(n_pts);
    let mut derivatives: Vec<Vec<f64>> = Vec::with_capacity(n_pts);

    times.push(t_vals[0]);
    states.push(y0.to_vec());
    derivatives.push(eval_hamiltonian_derivative(
        &y0[..N_DOF],
        &y0[N_DOF..dim],
        sys,
    ));

    if n_pts <= 1 {
        return IntegrationResult {
            internal_times: times.clone(),
            internal_states: states.clone(),
            times,
            states,
            derivatives,
            accepted_steps: 0,
            rejected_steps: 0,
            event_hit: false,
            event_time: None,
            event_state: None,
        };
    }

    // Initialise extended phase space: [Q, P, X, Y] = [Q0, P0, Q0, P0]
    let mut q_ext = [0.0_f64; N_EXT];
    for i in 0..N_DOF {
        q_ext[Q_START + i] = y0[i];
        q_ext[P_START + i] = y0[N_DOF + i];
        q_ext[X_START + i] = y0[i];
        q_ext[Y_START + i] = y0[N_DOF + i];
    }

    for k in 1..n_pts {
        let dt = t_vals[k] - t_vals[k - 1];

        if dt == 0.0 {
            times.push(t_vals[k]);
            states.push(states.last().unwrap().clone());
            derivatives.push(derivatives.last().unwrap().clone());
            continue;
        }

        let omega = get_tao_omega(dt, order, c_omega);
        recursive_update(&mut q_ext, dt, order, omega, sys);

        let mut y_new = vec![0.0; dim];
        for i in 0..N_DOF {
            y_new[i] = q_ext[Q_START + i];
            y_new[N_DOF + i] = q_ext[P_START + i];
        }

        let f_new = eval_hamiltonian_derivative(&y_new[..N_DOF], &y_new[N_DOF..dim], sys);

        times.push(t_vals[k]);
        states.push(y_new);
        derivatives.push(f_new);
    }

    IntegrationResult {
        internal_times: times.clone(),
        internal_states: states.clone(),
        times,
        states,
        derivatives,
        accepted_steps: n_pts - 1,
        rejected_steps: 0,
        event_hit: false,
        event_time: None,
        event_state: None,
    }
}

// --------------------------------------------------------------------------
// Integration loop with event detection
// --------------------------------------------------------------------------

pub fn integrate_symplectic_until_event(
    y0: &[f64],
    t_vals: &[f64],
    sys: &PolynomialSystem,
    order: usize,
    c_omega: f64,
    event_fn: &mut EventCallback<'_>,
    direction: i32,
    xtol: f64,
    gtol: f64,
    terminal: bool,
) -> PyResult<IntegrationResult> {
    let n_pts = t_vals.len();
    let dim = 2 * N_DOF;

    let mut times = Vec::with_capacity(n_pts);
    let mut states: Vec<Vec<f64>> = Vec::with_capacity(n_pts);
    let mut deriv_store: Vec<Vec<f64>> = Vec::with_capacity(n_pts);

    times.push(t_vals[0]);
    states.push(y0.to_vec());

    let f0 = eval_hamiltonian_derivative(&y0[..N_DOF], &y0[N_DOF..dim], sys);
    deriv_store.push(f0.clone());

    let mut y_old = y0.to_vec();
    let mut f_old = f0;
    let mut g_old = event_fn(t_vals[0], &y_old)?;

    // Extended phase space
    let mut q_ext = [0.0_f64; N_EXT];
    for i in 0..N_DOF {
        q_ext[Q_START + i] = y0[i];
        q_ext[P_START + i] = y0[N_DOF + i];
        q_ext[X_START + i] = y0[i];
        q_ext[Y_START + i] = y0[N_DOF + i];
    }

    for k in 1..n_pts {
        let dt = t_vals[k] - t_vals[k - 1];
        let t_new = t_vals[k];

        if dt == 0.0 {
            times.push(t_new);
            states.push(states.last().unwrap().clone());
            deriv_store.push(deriv_store.last().unwrap().clone());
            continue;
        }

        let omega = get_tao_omega(dt, order, c_omega);
        recursive_update(&mut q_ext, dt, order, omega, sys);

        let mut y_new = vec![0.0; dim];
        for i in 0..N_DOF {
            y_new[i] = q_ext[Q_START + i];
            y_new[N_DOF + i] = q_ext[P_START + i];
        }

        let f_new = eval_hamiltonian_derivative(&y_new[..N_DOF], &y_new[N_DOF..dim], sys);
        let g_new = event_fn(t_new, &y_new)?;

        let crossed = event_crossed(g_old, g_new, direction);

        if crossed {
            let (t_hit, y_hit) = hermite_refine_event(
                event_fn,
                t_vals[k - 1],
                &y_old,
                &f_old,
                t_new,
                &y_new,
                &f_new,
                dt,
                direction,
                xtol,
                gtol,
            )?;

            if terminal {
                let f_hit = eval_hamiltonian_derivative(&y_hit[..N_DOF], &y_hit[N_DOF..dim], sys);
                times.push(t_hit);
                states.push(y_hit.clone());
                deriv_store.push(f_hit);

                return Ok(IntegrationResult {
                    internal_times: times.clone(),
                    internal_states: states.clone(),
                    times,
                    states,
                    derivatives: deriv_store,
                    accepted_steps: k,
                    rejected_steps: 0,
                    event_hit: true,
                    event_time: Some(t_hit),
                    event_state: Some(y_hit),
                });
            }
            // Non-terminal: record the event point and continue
            let f_hit = eval_hamiltonian_derivative(&y_hit[..N_DOF], &y_hit[N_DOF..dim], sys);
            times.push(t_hit);
            states.push(y_hit);
            deriv_store.push(f_hit);
        }

        // Record the end-of-step state
        times.push(t_new);
        states.push(y_new.clone());
        deriv_store.push(f_new.clone());

        y_old = y_new;
        f_old = f_new;
        g_old = g_new;
    }

    Ok(IntegrationResult {
        internal_times: times.clone(),
        internal_states: states.clone(),
        times,
        states,
        derivatives: deriv_store,
        accepted_steps: n_pts - 1,
        rejected_steps: 0,
        event_hit: false,
        event_time: None,
        event_state: None,
    })
}
