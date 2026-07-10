//! High-order explicit symplectic integrator for polynomial Hamiltonian systems.
//!
//! Direct port of hiten's `symplectic.py` -- Tao recursive operator-splitting
//! in the extended phase space [Q, P, X, Y] with 3 DOF (hardcoded).

use super::{EventFn, IntegrationResult, RefinedEventHit, budget::MAX_INTEGRATION_STAGES};
use crate::{
    dynamics::{events::event_crossed, propagation::events::validate_event_tolerances},
    math::polynomial::PolynomialSystem,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Fixed to 3 degrees of freedom (position + momentum in 3D).
/// Generalising to N-DOF would require const-generic refactoring of the
/// recursive Tao splitting and operator update functions.
const N_DOF: usize = 3;
const N_VARS: usize = 2 * N_DOF;
const N_EXT: usize = 4 * N_DOF;

/// Smallest supported Tao recursive-splitting order.
pub const MIN_SYMPLECTIC_ORDER: usize = 2;

/// Largest supported Tao recursive-splitting order.
pub const MAX_SYMPLECTIC_ORDER: usize = 12;

/// Largest accepted time grid for one symplectic integration.
pub const MAX_SYMPLECTIC_TIME_POINTS: usize = 250_000;

/// Largest recursive base-stage count accepted for one integration request.
pub const MAX_SYMPLECTIC_STAGE_WORK: usize = 10_000_000;

const Q_START: usize = 0;
const P_START: usize = N_DOF;
const X_START: usize = 2 * N_DOF;
const Y_START: usize = 3 * N_DOF;

/// Validated order for the Tao recursive symplectic splitting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SymplecticOrder {
    value: usize,
    stages_per_step: usize,
}

impl SymplecticOrder {
    /// Validate a requested even order and its recursive stage expansion.
    pub fn new(value: usize) -> LeibnizResult<Self> {
        if !(MIN_SYMPLECTIC_ORDER..=MAX_SYMPLECTIC_ORDER).contains(&value)
            || !value.is_multiple_of(2)
        {
            return Err(LeibnizError::ValueError(format!(
                "symplectic integrator order must be even and in {MIN_SYMPLECTIC_ORDER}..={MAX_SYMPLECTIC_ORDER} (got {value})"
            )));
        }
        let recursion_depth = (value - MIN_SYMPLECTIC_ORDER) / 2;
        let recursion_depth = u32::try_from(recursion_depth).map_err(|_| {
            LeibnizError::ValueError("symplectic recursion depth exceeds u32".into())
        })?;
        let stages_per_step = 3_usize.checked_pow(recursion_depth).ok_or_else(|| {
            LeibnizError::ValueError("symplectic recursive stage count overflow".into())
        })?;
        if stages_per_step > MAX_INTEGRATION_STAGES {
            return Err(LeibnizError::ValueError(format!(
                "symplectic order {value} requires {stages_per_step} recursive stages per step, exceeding the shared per-step limit of {MAX_INTEGRATION_STAGES}"
            )));
        }
        Ok(Self {
            value,
            stages_per_step,
        })
    }

    /// Return the validated even order.
    pub const fn value(self) -> usize {
        self.value
    }

    /// Return the number of recursively expanded order-two stages per step.
    pub const fn stages_per_step(self) -> usize {
        self.stages_per_step
    }

    /// Validate aggregate recursive stage work for `step_count` integration steps.
    pub fn checked_stage_work(self, step_count: usize) -> LeibnizResult<usize> {
        let stage_work = step_count
            .checked_mul(self.stages_per_step)
            .ok_or_else(|| {
                LeibnizError::ValueError("symplectic aggregate stage count overflow".into())
            })?;
        if stage_work > MAX_SYMPLECTIC_STAGE_WORK {
            return Err(LeibnizError::ValueError(format!(
                "symplectic integration requires {stage_work} recursive stages, exceeding the work limit of {MAX_SYMPLECTIC_STAGE_WORK}"
            )));
        }
        Ok(stage_work)
    }

    /// Validate the Tao binding frequency derived for one positive time step.
    pub fn validate_frequency(self, delta: f64, c_omega: f64) -> LeibnizResult<()> {
        if !c_omega.is_finite() || c_omega <= 0.0 {
            return Err(LeibnizError::ValueError(
                "symplectic c_omega must be finite and > 0".into(),
            ));
        }
        if !delta.is_finite() || delta <= 0.0 {
            return Err(LeibnizError::ValueError(
                "symplectic time intervals must be finite and > 0".into(),
            ));
        }
        let scaled_delta = c_omega * delta;
        if !scaled_delta.is_finite() || scaled_delta <= 0.0 {
            return Err(LeibnizError::ValueError(
                "symplectic c_omega * time interval must be finite and > 0".into(),
            ));
        }
        let omega = scaled_delta.powi(-(self.value as i32));
        if !omega.is_finite() || omega <= 0.0 {
            return Err(LeibnizError::ValueError(
                "symplectic Tao frequency must be finite and > 0".into(),
            ));
        }
        let rotation_angle = 2.0 * omega * delta;
        if !rotation_angle.is_finite() {
            return Err(LeibnizError::ValueError(
                "symplectic Tao rotation angle must be finite".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct SymplecticExecutionPlan {
    order: SymplecticOrder,
}

#[inline]
fn construct_eval_point(q: &[f64], p: &[f64]) -> [f64; N_VARS] {
    [q[0], q[1], q[2], p[0], p[1], p[2]]
}

#[inline]
fn eval_hamiltonian_derivative(
    q: &[f64],
    p: &[f64],
    sys: &PolynomialSystem,
    out: &mut [f64],
) -> LeibnizResult<()> {
    let pt = construct_eval_point(q, p);
    let (dh_dq, dh_dp) = sys.eval_gradient(&pt)?;
    out[0] = dh_dp[0];
    out[1] = dh_dp[1];
    out[2] = dh_dp[2];
    out[3] = -dh_dq[0];
    out[4] = -dh_dq[1];
    out[5] = -dh_dq[2];
    validate_finite_symplectic_values("Hamiltonian derivative", out)
}

fn validate_finite_symplectic_values(label: &str, values: &[f64]) -> LeibnizResult<()> {
    if values.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::integration(format!(
            "symplectic {label} produced a non-finite value"
        )));
    }
    Ok(())
}

#[inline]
fn get_tao_omega(delta: f64, order: SymplecticOrder, c: f64) -> f64 {
    (c * delta).powi(-(order.value() as i32))
}

fn build_gamma_table(max_order: SymplecticOrder) -> Vec<f64> {
    let mut table = vec![0.0_f64; max_order.value() + 1];
    let mut o = 4;
    while o <= max_order.value() {
        table[o] = 1.0 / (2.0 - 2.0_f64.powf(1.0 / (o as f64 + 1.0)));
        o += 2;
    }
    table
}

#[inline]
fn phi_h_a_update(
    q_ext: &mut [f64; N_EXT],
    delta: f64,
    sys: &PolynomialSystem,
) -> LeibnizResult<()> {
    let pt = [
        q_ext[Q_START],
        q_ext[Q_START + 1],
        q_ext[Q_START + 2],
        q_ext[Y_START],
        q_ext[Y_START + 1],
        q_ext[Y_START + 2],
    ];
    let (dh_dq, dh_dp) = sys.eval_gradient(&pt)?;
    for i in 0..N_DOF {
        q_ext[P_START + i] -= delta * dh_dq[i];
        q_ext[X_START + i] += delta * dh_dp[i];
    }
    validate_finite_symplectic_values("Hamiltonian A update", q_ext)
}

#[inline]
fn phi_h_b_update(
    q_ext: &mut [f64; N_EXT],
    delta: f64,
    sys: &PolynomialSystem,
) -> LeibnizResult<()> {
    let pt = [
        q_ext[X_START],
        q_ext[X_START + 1],
        q_ext[X_START + 2],
        q_ext[P_START],
        q_ext[P_START + 1],
        q_ext[P_START + 2],
    ];
    let (dh_dq, dh_dp) = sys.eval_gradient(&pt)?;
    for i in 0..N_DOF {
        q_ext[Q_START + i] += delta * dh_dp[i];
        q_ext[Y_START + i] -= delta * dh_dq[i];
    }
    validate_finite_symplectic_values("Hamiltonian B update", q_ext)
}

fn phi_omega_h_c_update(q_ext: &mut [f64; N_EXT], delta: f64, omega: f64) -> LeibnizResult<()> {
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
    validate_finite_symplectic_values("Tao rotation update", q_ext)
}

fn recursive_update(
    q_ext: &mut [f64; N_EXT],
    timestep: f64,
    order: usize,
    omega: f64,
    sys: &PolynomialSystem,
    gamma_table: &[f64],
) -> LeibnizResult<()> {
    if order == 2 {
        phi_h_a_update(q_ext, 0.5 * timestep, sys)?;
        phi_h_b_update(q_ext, 0.5 * timestep, sys)?;
        phi_omega_h_c_update(q_ext, timestep, omega)?;
        phi_h_b_update(q_ext, 0.5 * timestep, sys)?;
        phi_h_a_update(q_ext, 0.5 * timestep, sys)?;
    } else {
        let gamma = gamma_table[order];
        let lower = order - 2;
        recursive_update(q_ext, gamma * timestep, lower, omega, sys, gamma_table)?;
        recursive_update(
            q_ext,
            (1.0 - 2.0 * gamma) * timestep,
            lower,
            omega,
            sys,
            gamma_table,
        )?;
        recursive_update(q_ext, gamma * timestep, lower, omega, sys, gamma_table)?;
    }
    Ok(())
}

use super::utils::hermite_refine_in_step;

/// Validate the shared preconditions of the public symplectic integrators.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] when:
/// - `order` is outside the bounded even-order domain,
/// - the recursively expanded stage work exceeds its execution ceiling,
/// - `y0` is not exactly six finite values,
/// - `t_vals` is empty, non-finite, non-increasing, or too large, or
/// - the Tao frequency derived from `c_omega` and a time interval is invalid.
fn validate_symplectic_inputs(
    y0: &[f64],
    t_vals: &[f64],
    order: usize,
    c_omega: f64,
) -> LeibnizResult<SymplecticExecutionPlan> {
    let order = SymplecticOrder::new(order)?;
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
    if y0.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::ValueError(
            "symplectic integrator y0 must contain only finite values".into(),
        ));
    }
    if t_vals.len() > MAX_SYMPLECTIC_TIME_POINTS {
        return Err(LeibnizError::ValueError(format!(
            "symplectic time grid has {} points, exceeding the supported limit of {MAX_SYMPLECTIC_TIME_POINTS}",
            t_vals.len()
        )));
    }
    if t_vals.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::ValueError(
            "symplectic time grid must contain only finite values".into(),
        ));
    }
    order.checked_stage_work(t_vals.len() - 1)?;
    for interval in t_vals.windows(2) {
        if interval[1] <= interval[0] {
            return Err(LeibnizError::ValueError(
                "symplectic time grid must be strictly increasing".into(),
            ));
        }
        order.validate_frequency(interval[1] - interval[0], c_omega)?;
    }
    if t_vals.len() == 1 && (!c_omega.is_finite() || c_omega <= 0.0) {
        return Err(LeibnizError::ValueError(
            "symplectic c_omega must be finite and > 0".into(),
        ));
    }
    Ok(SymplecticExecutionPlan { order })
}

/// Integrate a polynomial Hamiltonian system with the high-order explicit
/// symplectic (Tao operator-splitting) integrator over the sample grid `t_vals`.
///
/// `y0` is the 6-element extended-phase-space state `[q0, q1, q2, p0, p1, p2]`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] for an unsupported order, excessive
/// recursive work, invalid state/time data, or an invalid Tao frequency. See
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
    let plan = validate_symplectic_inputs(y0, t_vals, order, c_omega)?;

    let n_pts = t_vals.len();
    let dim = 2 * N_DOF;

    let mut times = Vec::with_capacity(n_pts);
    let mut states_flat = Vec::with_capacity(n_pts * dim);
    let mut derivatives_flat = Vec::with_capacity(n_pts * dim);

    times.push(t_vals[0]);
    states_flat.extend_from_slice(&y0[..dim]);

    let mut f_buf = [0.0_f64; N_VARS];
    eval_hamiltonian_derivative(&y0[..N_DOF], &y0[N_DOF..dim], sys, &mut f_buf)?;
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
            event: None,
        });
    }

    let gamma_table = build_gamma_table(plan.order);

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

        let omega = get_tao_omega(dt, plan.order, c_omega);
        recursive_update(&mut q_ext, dt, plan.order.value(), omega, sys, &gamma_table)?;

        for i in 0..N_DOF {
            y_new[i] = q_ext[Q_START + i];
            y_new[N_DOF + i] = q_ext[P_START + i];
        }

        validate_finite_symplectic_values("state", &y_new)?;
        eval_hamiltonian_derivative(&y_new[..N_DOF], &y_new[N_DOF..], sys, &mut f_buf)?;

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
        event: None,
    })
}

/// Integrate a polynomial Hamiltonian system with the symplectic integrator,
/// refining and (optionally) terminating on a scalar event crossing.
///
/// `y0` is the 6-element extended-phase-space state `[q0, q1, q2, p0, p1, p2]`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] for an unsupported order, excessive
/// recursive work, invalid state/time data, or an invalid Tao frequency. See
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
    validate_event_tolerances(xtol, gtol)?;
    let plan = validate_symplectic_inputs(y0, t_vals, order, c_omega)?;
    let direction = crate::dynamics::events::CrossingDirection::try_from(direction)?;

    let n_pts = t_vals.len();
    let dim = 2 * N_DOF;

    let mut times = Vec::with_capacity(n_pts);
    let mut states_flat = Vec::with_capacity(n_pts * dim);
    let mut derivatives_flat = Vec::with_capacity(n_pts * dim);

    times.push(t_vals[0]);
    states_flat.extend_from_slice(&y0[..dim]);

    let mut f_old = [0.0_f64; N_VARS];
    eval_hamiltonian_derivative(&y0[..N_DOF], &y0[N_DOF..dim], sys, &mut f_old)?;
    derivatives_flat.extend_from_slice(&f_old);

    let mut y_old = [0.0_f64; N_VARS];
    y_old.copy_from_slice(&y0[..dim]);
    let mut g_old = event_fn.eval(t_vals[0], &y_old)?;

    let gamma_table = build_gamma_table(plan.order);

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
    let mut event = None;

    for k in 1..n_pts {
        let dt = t_vals[k] - t_vals[k - 1];
        let t_new = t_vals[k];

        let omega = get_tao_omega(dt, plan.order, c_omega);
        recursive_update(&mut q_ext, dt, plan.order.value(), omega, sys, &gamma_table)?;

        for i in 0..N_DOF {
            y_new[i] = q_ext[Q_START + i];
            y_new[N_DOF + i] = q_ext[P_START + i];
        }

        validate_finite_symplectic_values("state", &y_new)?;
        eval_hamiltonian_derivative(&y_new[..N_DOF], &y_new[N_DOF..], sys, &mut f_new)?;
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
                direction.as_i32(),
                xtol,
                gtol,
                &mut y_hit,
            )?;

            let g_hit = event_fn.eval(t_hit, &y_hit)?;
            let edge = if g_old < 0.0 {
                crate::dynamics::events::EventEdge::Rising
            } else {
                crate::dynamics::events::EventEdge::Falling
            };
            let refined = RefinedEventHit::new(dim, t_hit, y_hit.to_vec(), edge, g_hit)?;
            if event.is_none() {
                event = Some(refined);
            }

            if terminal {
                eval_hamiltonian_derivative(&y_hit[..N_DOF], &y_hit[N_DOF..], sys, &mut f_hit)?;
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
                    event,
                });
            }
            eval_hamiltonian_derivative(&y_hit[..N_DOF], &y_hit[N_DOF..], sys, &mut f_hit)?;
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
        event,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::polynomial::{IndexTables, ops};

    fn zero_polynomial_system() -> PolynomialSystem {
        PolynomialSystem::new(vec![vec![vec![0.0]]; N_VARS], vec![vec![0]])
            .expect("zero polynomial runtime should validate")
    }

    #[test]
    fn symplectic_order_and_stage_work_are_bounded_before_evaluation() {
        let system = zero_polynomial_system();
        let initial_state = [0.0; N_VARS];

        let order_error = integrate_symplectic(
            &initial_state,
            &[0.0, 1.0],
            &system,
            MAX_SYMPLECTIC_ORDER + 2,
            1.0,
        )
        .expect_err("unsupported recursive order must fail");

        let max_order = SymplecticOrder::new(MAX_SYMPLECTIC_ORDER)
            .expect("maximum supported order should validate");
        let excessive_steps = MAX_SYMPLECTIC_STAGE_WORK / max_order.stages_per_step() + 1;
        let excessive_grid = (0..=excessive_steps)
            .map(|index| index as f64)
            .collect::<Vec<_>>();
        let stage_error = integrate_symplectic(
            &initial_state,
            &excessive_grid,
            &system,
            max_order.value(),
            1.0,
        )
        .expect_err("aggregate recursive stage work must fail");

        let time_error = integrate_symplectic(
            &initial_state,
            &[0.0, f64::NAN],
            &system,
            MIN_SYMPLECTIC_ORDER,
            1.0,
        )
        .expect_err("non-finite time grids must fail");
        let frequency_error = integrate_symplectic(
            &initial_state,
            &[0.0, f64::MAX],
            &system,
            MIN_SYMPLECTIC_ORDER,
            2.0,
        )
        .expect_err("non-finite Tao frequencies must fail");

        assert!(order_error.to_string().contains("2..=12"));
        assert!(stage_error.to_string().contains("exceeding the work limit"));
        assert!(time_error.to_string().contains("only finite"));
        assert!(frequency_error.to_string().contains("must be finite"));
    }

    #[test]
    fn validated_symplectic_plan_executes_supported_order_without_substitution() {
        let system = zero_polynomial_system();
        let initial_state = [1.0, 2.0, 3.0, -1.0, -2.0, -3.0];

        let result = integrate_symplectic(
            &initial_state,
            &[0.0, 0.5],
            &system,
            MIN_SYMPLECTIC_ORDER,
            1.0,
        )
        .expect("bounded symplectic order should execute");

        assert_eq!(&result.states_flat[6..], &initial_state);
    }

    #[test]
    fn symplectic_rejects_nonfinite_polynomial_derivative_before_success() {
        let tables = IndexTables::new(3);
        let q0 = ops::poly_variable(0, 3, &tables);
        let cubic = ops::power(&q0, 3, 3, &tables);
        let system = PolynomialSystem::from_poly(&cubic, &tables, 1.0e-12)
            .expect("finite cubic polynomial should build");
        let initial_state = [f64::MAX, 0.0, 0.0, 0.0, 0.0, 0.0];

        let error =
            integrate_symplectic(&initial_state, &[0.0], &system, MIN_SYMPLECTIC_ORDER, 1.0)
                .expect_err("one-point integration must reject a non-finite derivative");

        assert!(error.to_string().contains("overflowed"));
    }
}
