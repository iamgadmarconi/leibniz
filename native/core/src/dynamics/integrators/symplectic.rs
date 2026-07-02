//! High-order explicit symplectic integrator for polynomial Hamiltonian systems.
//!
//! Direct port of hiten's `symplectic.py` -- Tao recursive operator-splitting
//! in the extended phase space [Q, P, X, Y] with 3 DOF (hardcoded).

use super::{EventFn, IntegrationResult};
use crate::{
    dynamics::events::event_crossed,
    math::polynomial::PolynomialSystem,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Fixed to 3 degrees of freedom (position + momentum in 3D).
/// Generalising to N-DOF would require const-generic refactoring of the
/// recursive Tao splitting and operator update functions.
const N_DOF: usize = 3;
const N_VARS: usize = 2 * N_DOF;
const N_EXT: usize = 4 * N_DOF;

const Q_START: usize = 0;
const P_START: usize = N_DOF;
const X_START: usize = 2 * N_DOF;
const Y_START: usize = 3 * N_DOF;

#[inline]
fn construct_eval_point(q: &[f64], p: &[f64]) -> [f64; N_VARS] {
    [q[0], q[1], q[2], p[0], p[1], p[2]]
}

#[inline]
fn eval_hamiltonian_derivative(q: &[f64], p: &[f64], sys: &PolynomialSystem, out: &mut [f64]) {
    let pt = construct_eval_point(q, p);
    let (dh_dq, dh_dp) = sys.eval_gradient(&pt);
    out[0] = dh_dp[0];
    out[1] = dh_dp[1];
    out[2] = dh_dp[2];
    out[3] = -dh_dq[0];
    out[4] = -dh_dq[1];
    out[5] = -dh_dq[2];
}

#[inline]
fn get_tao_omega(delta: f64, order: usize, c: f64) -> f64 {
    (c * delta).powi(-(order as i32))
}

fn build_gamma_table(max_order: usize) -> Vec<f64> {
    let mut table = vec![0.0_f64; max_order + 1];
    let mut o = 4;
    while o <= max_order {
        table[o] = 1.0 / (2.0 - 2.0_f64.powf(1.0 / (o as f64 + 1.0)));
        o += 2;
    }
    table
}

#[inline]
fn phi_h_a_update(q_ext: &mut [f64; N_EXT], delta: f64, sys: &PolynomialSystem) {
    let pt = [
        q_ext[Q_START],
        q_ext[Q_START + 1],
        q_ext[Q_START + 2],
        q_ext[Y_START],
        q_ext[Y_START + 1],
        q_ext[Y_START + 2],
    ];
    let (dh_dq, dh_dp) = sys.eval_gradient(&pt);
    for i in 0..N_DOF {
        q_ext[P_START + i] -= delta * dh_dq[i];
        q_ext[X_START + i] += delta * dh_dp[i];
    }
}

#[inline]
fn phi_h_b_update(q_ext: &mut [f64; N_EXT], delta: f64, sys: &PolynomialSystem) {
    let pt = [
        q_ext[X_START],
        q_ext[X_START + 1],
        q_ext[X_START + 2],
        q_ext[P_START],
        q_ext[P_START + 1],
        q_ext[P_START + 2],
    ];
    let (dh_dq, dh_dp) = sys.eval_gradient(&pt);
    for i in 0..N_DOF {
        q_ext[Q_START + i] += delta * dh_dp[i];
        q_ext[Y_START + i] -= delta * dh_dq[i];
    }
}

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

fn recursive_update(
    q_ext: &mut [f64; N_EXT],
    timestep: f64,
    order: usize,
    omega: f64,
    sys: &PolynomialSystem,
    gamma_table: &[f64],
) {
    if order == 2 {
        phi_h_a_update(q_ext, 0.5 * timestep, sys);
        phi_h_b_update(q_ext, 0.5 * timestep, sys);
        phi_omega_h_c_update(q_ext, timestep, omega);
        phi_h_b_update(q_ext, 0.5 * timestep, sys);
        phi_h_a_update(q_ext, 0.5 * timestep, sys);
    } else {
        let gamma = gamma_table[order];
        let lower = order - 2;
        recursive_update(q_ext, gamma * timestep, lower, omega, sys, gamma_table);
        recursive_update(
            q_ext,
            (1.0 - 2.0 * gamma) * timestep,
            lower,
            omega,
            sys,
            gamma_table,
        );
        recursive_update(q_ext, gamma * timestep, lower, omega, sys, gamma_table);
    }
}

use super::utils::hermite_refine_in_step;

/// Validate the shared preconditions of the public symplectic integrators.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] when:
/// - `order` is less than 2 or odd (the Tao recursive splitting is only defined for
///   even orders `>= 2`; odd/`<2` orders would underflow `order - 2` and index the
///   gamma table out of bounds),
/// - `y0.len()` is not exactly `N_VARS` (2 * `N_DOF` = 6), or
/// - `t_vals` is empty (the integrators unconditionally read `t_vals[0]`).
fn validate_symplectic_inputs(y0: &[f64], t_vals: &[f64], order: usize) -> LeibnizResult<()> {
    if order < 2 || order % 2 != 0 {
        return Err(LeibnizError::ValueError(format!(
            "symplectic integrator order must be even and >= 2 (got {order})"
        )));
    }
    if y0.len() != N_VARS {
        return Err(LeibnizError::ValueError(format!(
            "symplectic integrator requires y0 of length {N_VARS} (got {})",
            y0.len()
        )));
    }
    if t_vals.is_empty() {
        return Err(LeibnizError::ValueError(
            "symplectic integrator requires a non-empty t_vals".into(),
        ));
    }
    Ok(())
}

/// Integrate a polynomial Hamiltonian system with the high-order explicit
/// symplectic (Tao operator-splitting) integrator over the sample grid `t_vals`.
///
/// `y0` is the 6-element extended-phase-space state `[q0, q1, q2, p0, p1, p2]`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] if `order` is odd or less than 2, if
/// `y0.len()` is not exactly `N_VARS` (6), or if `t_vals` is empty. See
/// [`validate_symplectic_inputs`]. Event evaluation errors are propagated.
///
/// # Panics
///
/// Does not panic for valid inputs; the preconditions above are validated up front.
pub fn integrate_symplectic(
    y0: &[f64],
    t_vals: &[f64],
    sys: &PolynomialSystem,
    order: usize,
    c_omega: f64,
) -> LeibnizResult<IntegrationResult> {
    validate_symplectic_inputs(y0, t_vals, order)?;

    let n_pts = t_vals.len();
    let dim = 2 * N_DOF;

    let mut times = Vec::with_capacity(n_pts);
    let mut states_flat = Vec::with_capacity(n_pts * dim);
    let mut derivatives_flat = Vec::with_capacity(n_pts * dim);

    times.push(t_vals[0]);
    states_flat.extend_from_slice(&y0[..dim]);

    let mut f_buf = [0.0_f64; N_VARS];
    eval_hamiltonian_derivative(&y0[..N_DOF], &y0[N_DOF..dim], sys, &mut f_buf);
    derivatives_flat.extend_from_slice(&f_buf);

    if n_pts <= 1 {
        return Ok(IntegrationResult {
            dim,
            internal_times: None,
            internal_states_flat: None,
            times,
            states_flat,
            derivatives_flat,
            accepted_steps: 0,
            rejected_steps: 0,
            event_hit: false,
            event_time: None,
            event_state: None,
            event_edge: None,
            event_value: None,
        });
    }

    let gamma_table = build_gamma_table(order);

    let mut q_ext = [0.0_f64; N_EXT];
    for i in 0..N_DOF {
        q_ext[Q_START + i] = y0[i];
        q_ext[P_START + i] = y0[N_DOF + i];
        q_ext[X_START + i] = y0[i];
        q_ext[Y_START + i] = y0[N_DOF + i];
    }

    let mut y_new = [0.0_f64; N_VARS];

    for k in 1..n_pts {
        let dt = t_vals[k] - t_vals[k - 1];

        if dt == 0.0 {
            times.push(t_vals[k]);
            let mut dup = [0.0_f64; N_VARS];
            let n = states_flat.len();
            dup.copy_from_slice(&states_flat[n - dim..n]);
            states_flat.extend_from_slice(&dup);
            let n = derivatives_flat.len();
            dup.copy_from_slice(&derivatives_flat[n - dim..n]);
            derivatives_flat.extend_from_slice(&dup);
            continue;
        }

        let omega = get_tao_omega(dt, order, c_omega);
        recursive_update(&mut q_ext, dt, order, omega, sys, &gamma_table);

        for i in 0..N_DOF {
            y_new[i] = q_ext[Q_START + i];
            y_new[N_DOF + i] = q_ext[P_START + i];
        }

        eval_hamiltonian_derivative(&y_new[..N_DOF], &y_new[N_DOF..], sys, &mut f_buf);

        times.push(t_vals[k]);
        states_flat.extend_from_slice(&y_new);
        derivatives_flat.extend_from_slice(&f_buf);
    }

    Ok(IntegrationResult {
        dim,
        internal_times: None,
        internal_states_flat: None,
        times,
        states_flat,
        derivatives_flat,
        accepted_steps: n_pts - 1,
        rejected_steps: 0,
        event_hit: false,
        event_time: None,
        event_state: None,
        event_edge: None,
        event_value: None,
    })
}

/// Integrate a polynomial Hamiltonian system with the symplectic integrator,
/// refining and (optionally) terminating on a scalar event crossing.
///
/// `y0` is the 6-element extended-phase-space state `[q0, q1, q2, p0, p1, p2]`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] if `order` is odd or less than 2, if
/// `y0.len()` is not exactly `N_VARS` (6), or if `t_vals` is empty. See
/// [`validate_symplectic_inputs`]. Event evaluation errors are propagated.
///
/// # Panics
///
/// Does not panic for valid inputs; the preconditions above are validated up front.
pub fn integrate_symplectic_until_event(
    y0: &[f64],
    t_vals: &[f64],
    sys: &PolynomialSystem,
    order: usize,
    c_omega: f64,
    event_fn: &mut EventFn<'_>,
    direction: i32,
    xtol: f64,
    gtol: f64,
    terminal: bool,
) -> LeibnizResult<IntegrationResult> {
    validate_symplectic_inputs(y0, t_vals, order)?;

    let n_pts = t_vals.len();
    let dim = 2 * N_DOF;

    let mut times = Vec::with_capacity(n_pts);
    let mut states_flat = Vec::with_capacity(n_pts * dim);
    let mut derivatives_flat = Vec::with_capacity(n_pts * dim);

    times.push(t_vals[0]);
    states_flat.extend_from_slice(&y0[..dim]);

    let mut f_old = [0.0_f64; N_VARS];
    eval_hamiltonian_derivative(&y0[..N_DOF], &y0[N_DOF..dim], sys, &mut f_old);
    derivatives_flat.extend_from_slice(&f_old);

    let mut y_old = [0.0_f64; N_VARS];
    y_old.copy_from_slice(&y0[..dim]);
    let mut g_old = event_fn.eval(t_vals[0], &y_old)?;

    let gamma_table = build_gamma_table(order);

    let mut q_ext = [0.0_f64; N_EXT];
    for i in 0..N_DOF {
        q_ext[Q_START + i] = y0[i];
        q_ext[P_START + i] = y0[N_DOF + i];
        q_ext[X_START + i] = y0[i];
        q_ext[Y_START + i] = y0[N_DOF + i];
    }

    let mut y_new = [0.0_f64; N_VARS];
    let mut f_new = [0.0_f64; N_VARS];
    let mut f_hit = [0.0_f64; N_VARS];

    for k in 1..n_pts {
        let dt = t_vals[k] - t_vals[k - 1];
        let t_new = t_vals[k];

        if dt == 0.0 {
            times.push(t_new);
            let mut dup = [0.0_f64; N_VARS];
            let n = states_flat.len();
            dup.copy_from_slice(&states_flat[n - dim..n]);
            states_flat.extend_from_slice(&dup);
            let n = derivatives_flat.len();
            dup.copy_from_slice(&derivatives_flat[n - dim..n]);
            derivatives_flat.extend_from_slice(&dup);
            continue;
        }

        let omega = get_tao_omega(dt, order, c_omega);
        recursive_update(&mut q_ext, dt, order, omega, sys, &gamma_table);

        for i in 0..N_DOF {
            y_new[i] = q_ext[Q_START + i];
            y_new[N_DOF + i] = q_ext[P_START + i];
        }

        eval_hamiltonian_derivative(&y_new[..N_DOF], &y_new[N_DOF..], sys, &mut f_new);
        let g_new = event_fn.eval(t_new, &y_new)?;

        let crossed = event_crossed(g_old, g_new, direction);

        if crossed {
            let mut y_hit = [0.0_f64; N_VARS];
            let t_hit = hermite_refine_in_step(
                event_fn,
                t_vals[k - 1],
                &y_old,
                &f_old,
                &y_new,
                &f_new,
                dt,
                direction,
                xtol,
                gtol,
                &mut y_hit,
            )?;

            if terminal {
                let g_hit = event_fn.eval(t_hit, &y_hit)?;
                let edge = if g_old < 0.0 {
                    crate::dynamics::events::EventEdge::Rising
                } else {
                    crate::dynamics::events::EventEdge::Falling
                };
                eval_hamiltonian_derivative(&y_hit[..N_DOF], &y_hit[N_DOF..], sys, &mut f_hit);
                times.push(t_hit);
                states_flat.extend_from_slice(&y_hit);
                derivatives_flat.extend_from_slice(&f_hit);

                return Ok(IntegrationResult {
                    dim,
                    internal_times: None,
                    internal_states_flat: None,
                    times,
                    states_flat,
                    derivatives_flat,
                    accepted_steps: k,
                    rejected_steps: 0,
                    event_hit: true,
                    event_time: Some(t_hit),
                    event_state: Some(y_hit.to_vec()),
                    event_edge: Some(edge),
                    event_value: Some(g_hit),
                });
            }
            eval_hamiltonian_derivative(&y_hit[..N_DOF], &y_hit[N_DOF..], sys, &mut f_hit);
            times.push(t_hit);
            states_flat.extend_from_slice(&y_hit);
            derivatives_flat.extend_from_slice(&f_hit);
        }

        times.push(t_new);
        states_flat.extend_from_slice(&y_new);
        derivatives_flat.extend_from_slice(&f_new);

        y_old.copy_from_slice(&y_new);
        f_old.copy_from_slice(&f_new);
        g_old = g_new;
    }

    Ok(IntegrationResult {
        dim,
        internal_times: None,
        internal_states_flat: None,
        times,
        states_flat,
        derivatives_flat,
        accepted_steps: n_pts - 1,
        rejected_steps: 0,
        event_hit: false,
        event_time: None,
        event_state: None,
        event_edge: None,
        event_value: None,
    })
}
