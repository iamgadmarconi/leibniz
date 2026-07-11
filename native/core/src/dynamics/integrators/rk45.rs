//! Adaptive Runge-Kutta-Fehlberg 4(5) integrator with PI step control and
//! optional event detection.

use super::{
    EventFn, IntegrationResult, IntegratorDescriptor, IntegratorInput, IntegratorMethod,
    RhsCallback,
    adaptive::{AdaptiveKernel, AdaptiveOptions, StepSegment, integrate_adaptive},
    coefficients::rk45,
    common::{compute_stages_sparse, rk_error_norm},
    validate_steps, validate_tol,
};
use crate::{
    dynamics::propagation::events::validate_event_tolerances,
    runtime::errors::{LeibnizError, LeibnizResult},
};

const S: usize = 6;
const P_COLS: usize = 4;
static STAGE_ROW_TERMS: [&[(usize, f64)]; S] = [
    &[],
    &[(0, rk45::A[1][0])],
    &[(0, rk45::A[2][0]), (1, rk45::A[2][1])],
    &[(0, rk45::A[3][0]), (1, rk45::A[3][1]), (2, rk45::A[3][2])],
    &[
        (0, rk45::A[4][0]),
        (1, rk45::A[4][1]),
        (2, rk45::A[4][2]),
        (3, rk45::A[4][3]),
    ],
    &[
        (0, rk45::A[5][0]),
        (1, rk45::A[5][1]),
        (2, rk45::A[5][2]),
        (3, rk45::A[5][3]),
        (4, rk45::A[5][4]),
    ],
];
static OUTPUT_TERMS: &[(usize, f64, f64)] = &[
    (0, rk45::B_HIGH[0], rk45::E[0]),
    (2, rk45::B_HIGH[2], rk45::E[2]),
    (3, rk45::B_HIGH[3], rk45::E[3]),
    (4, rk45::B_HIGH[4], rk45::E[4]),
    (5, rk45::B_HIGH[5], rk45::E[5]),
];
static Q_TAIL_TERMS: &[(usize, f64, f64, f64)] = &[
    (2, rk45::P[2][1], rk45::P[2][2], rk45::P[2][3]),
    (3, rk45::P[3][1], rk45::P[3][2], rk45::P[3][3]),
    (4, rk45::P[4][1], rk45::P[4][2], rk45::P[4][3]),
    (5, rk45::P[5][1], rk45::P[5][2], rk45::P[5][3]),
    (6, rk45::P[6][1], rk45::P[6][2], rk45::P[6][3]),
];

pub(crate) const fn descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Rk45,
        id: "rk45",
        dispatch,
    }
}

fn dispatch(
    input: &IntegratorInput<'_>,
    rhs: &mut RhsCallback<'_>,
    event_fn: Option<&mut EventFn<'_>>,
) -> LeibnizResult<IntegrationResult> {
    let config = input.config;
    validate_tol(config.rtol, config.atol)?;
    validate_steps(config.max_step, config.min_step, config.max_steps)?;
    integrate_rk45(
        rhs,
        input.y0,
        input.t_eval,
        config.rtol,
        config.atol,
        config.max_step,
        config.min_step,
        config.max_steps,
        input.retain_internal_history,
        event_fn,
        input.event_options.direction,
        input.event_options.terminal,
        input.event_options.xtol,
        input.event_options.gtol,
    )
}

fn rk45_step(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    k_flat: &mut [f64],
    y_stage: &mut [f64],
    y_high: &mut [f64],
    err_vec: &mut [f64],
) -> LeibnizResult<()> {
    let dim = y.len();

    // Stages 1..S via shared sparse-accumulation helper.
    // STAGE_ROW_TERMS[0] is empty (stage 0 = initial eval), so we pass
    // &STAGE_ROW_TERMS[1..] which maps index 0 -> stage 1, etc.
    compute_stages_sparse(
        rhs,
        t,
        y,
        h,
        &rk45::C,
        &STAGE_ROW_TERMS[1..],
        k_flat,
        y_stage,
    )?;

    // Output accumulation: fused y_high + err_vec.  Kept inline because
    // it merges two accumulators per k-value — see common.rs header for rationale.
    y_high.copy_from_slice(y);
    err_vec.fill(0.0);
    for &(j, bj, ej) in OUTPUT_TERMS {
        let hb = h * bj;
        let he = h * ej;
        let k_off = j * dim;
        for d in 0..dim {
            let k_val = k_flat[k_off + d];
            y_high[d] += hb * k_val;
            err_vec[d] += he * k_val;
        }
    }

    rhs(t + h, y_high, &mut k_flat[S * dim..(S + 1) * dim])?;

    let last_coeff = h * rk45::E[S];
    let last_off = S * dim;
    for d in 0..dim {
        err_vec[d] += last_coeff * k_flat[last_off + d];
    }
    Ok(())
}

/// Build the dense-output Q coefficients into a flat buffer of size `dim * P_COLS`.
/// Layout: q_cache[d * P_COLS + c] for dimension d, column c.
fn rk45_build_q_cache_flat(k_segment: &[f64], dim: usize, q_cache: &mut [f64]) {
    for d in 0..dim {
        let k0 = k_segment[d];
        let q0 = k0;
        let mut q1 = rk45::P[0][1] * k0;
        let mut q2 = rk45::P[0][2] * k0;
        let mut q3 = rk45::P[0][3] * k0;
        for &(r, p1, p2, p3) in Q_TAIL_TERMS {
            let k_val = k_segment[r * dim + d];
            q1 += p1 * k_val;
            q2 += p2 * k_val;
            q3 += p3 * k_val;
        }
        let base = d * P_COLS;
        q_cache[base] = q0;
        q_cache[base + 1] = q1;
        q_cache[base + 2] = q2;
        q_cache[base + 3] = q3;
    }
}

fn rk45_eval_dense_flat(y_old: &[f64], q_cache: &[f64], x: f64, hseg: f64, out: &mut [f64]) {
    for d in 0..y_old.len() {
        let base = d * P_COLS;
        let acc = q_cache[base]
            + x * (q_cache[base + 1] + x * (q_cache[base + 2] + x * q_cache[base + 3]));
        out[d] = y_old[d] + hseg * x * acc;
    }
}

fn rk45_eval_dense_pair(
    y_old: &[f64],
    q_cache: &[f64],
    x: f64,
    hseg: f64,
    state_out: &mut [f64],
    deriv_out: &mut [f64],
) {
    for d in 0..y_old.len() {
        let base = d * P_COLS;
        let q0 = q_cache[base];
        let q1 = q_cache[base + 1];
        let q2 = q_cache[base + 2];
        let q3 = q_cache[base + 3];
        let state_acc = q0 + x * (q1 + x * (q2 + x * q3));
        state_out[d] = y_old[d] + hseg * x * state_acc;
        deriv_out[d] = q0 + x * (2.0 * q1 + x * (3.0 * q2 + x * 4.0 * q3));
    }
}

// Error norm: delegates to shared `rk_error_norm` in common.rs.
// DOP853 has a qualitatively different dual-norm and keeps its own implementation.

#[cfg(test)]
fn rk45_eval_dense_deriv_flat(q_cache: &[f64], x: f64, dim: usize, out: &mut [f64]) {
    for d in 0..dim {
        let base = d * P_COLS;
        out[d] = q_cache[base]
            + x * (2.0 * q_cache[base + 1]
                + x * (3.0 * q_cache[base + 2] + x * 4.0 * q_cache[base + 3]));
    }
}

fn rk45_refine_in_step(
    event_fn: &mut EventFn<'_>,
    t0: f64,
    y0: &[f64],
    h: f64,
    k_flat: &[f64],
    dim: usize,
    _direction: i32,
    xtol: f64,
    _gtol: f64,
    y_buf: &mut [f64],
    q_cache: &mut [f64],
) -> LeibnizResult<f64> {
    rk45_build_q_cache_flat(k_flat, dim, q_cache);

    let alpha_tol = xtol / h.abs().max(f64::EPSILON);
    let alpha = crate::math::numerics::rootfinding::brent_try(
        &mut |x| {
            rk45_eval_dense_flat(y0, q_cache, x, h, y_buf);
            event_fn.eval(t0 + x * h, y_buf)
        },
        0.0,
        1.0,
        alpha_tol,
        128,
    )?
    .ok_or_else(|| {
        LeibnizError::integration(format!(
            "RK45 event refinement failed to converge inside bracket [{t0}, {}]",
            t0 + h
        ))
    })?;

    rk45_eval_dense_flat(y0, q_cache, alpha, h, y_buf);
    Ok(t0 + alpha * h)
}

/// Scratch buffers and method-specific callbacks for the shared adaptive
/// driver ([`integrate_adaptive`]).
struct Rk45Kernel {
    dim: usize,
    k_flat: Vec<f64>,
    y_stage: Vec<f64>,
    y_high: Vec<f64>,
    err_vec: Vec<f64>,
    q_cache: Vec<f64>,
}

impl Rk45Kernel {
    fn new(dim: usize) -> Self {
        Self {
            dim,
            k_flat: vec![0.0; (S + 1) * dim],
            y_stage: vec![0.0; dim],
            y_high: vec![0.0; dim],
            err_vec: vec![0.0; dim],
            q_cache: vec![0.0; dim * P_COLS],
        }
    }
}

impl AdaptiveKernel for Rk45Kernel {
    const INITIAL_STEP_ORDER: u8 = 5;
    const PI_ORDER: f64 = 5.0;

    const MSG_NONFINITE_DERIV: &'static str = "RK45 produced a non-finite derivative";
    const MSG_MAX_STEPS: &'static str = "RK45 reached max_steps before endpoint";
    const MSG_NONPOSITIVE_STEP: &'static str = "RK45 produced a non-positive step size";
    const MSG_NONFINITE_NORM: &'static str = "RK45 produced a non-finite error norm";
    const MSG_NO_PROGRESS: &'static str =
        "RK45 step underflow: integrator made no forward progress";
    const MSG_STEP_UNDERFLOW: &'static str =
        "RK45 step underflow while trying to satisfy tolerances";
    const MSG_REFINE_STATE: &'static str = "RK45 event refinement produced a non-finite state";
    const MSG_REFINE_DERIV: &'static str = "RK45 event refinement produced a non-finite derivative";
    const MSG_DENSE_STATE: &'static str = "RK45 dense output produced a non-finite state";
    const MSG_DENSE_DERIV: &'static str = "RK45 dense output produced a non-finite derivative";

    fn eval_initial(&mut self, rhs: &mut RhsCallback<'_>, t: f64, y: &[f64]) -> LeibnizResult<()> {
        rhs(t, y, &mut self.k_flat[..self.dim])
    }

    fn f_curr(&self) -> &[f64] {
        &self.k_flat[..self.dim]
    }

    fn try_step(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        t: f64,
        y: &[f64],
        h: f64,
    ) -> LeibnizResult<()> {
        rk45_step(
            rhs,
            t,
            y,
            h,
            &mut self.k_flat,
            &mut self.y_stage,
            &mut self.y_high,
            &mut self.err_vec,
        )
    }

    fn validate_trial(&self) -> LeibnizResult<()> {
        super::utils::ensure_finite_vec(&self.y_high, "RK45 produced a non-finite trial state")?;
        super::utils::ensure_finite_vec(
            &self.err_vec,
            "RK45 produced a non-finite error estimate",
        )?;
        super::utils::ensure_finite_vec(
            &self.k_flat[S * self.dim..(S + 1) * self.dim],
            Self::MSG_NONFINITE_DERIV,
        )?;
        Ok(())
    }

    fn error_norm(&self, y: &[f64], _h: f64, rtol: f64, atol: f64) -> f64 {
        rk_error_norm(y, &self.y_high, &self.err_vec, rtol, atol)
    }

    fn y_trial(&self) -> &[f64] {
        &self.y_high
    }

    fn f_trial(&self) -> &[f64] {
        &self.k_flat[S * self.dim..(S + 1) * self.dim]
    }

    fn advance(&mut self, y: &mut [f64]) {
        y.copy_from_slice(&self.y_high);
        self.k_flat.copy_within(S * self.dim..(S + 1) * self.dim, 0);
    }

    fn build_dense_cache(
        &mut self,
        _rhs: &mut RhsCallback<'_>,
        _seg: &StepSegment<'_>,
    ) -> LeibnizResult<()> {
        rk45_build_q_cache_flat(
            &self.k_flat[..(S + 1) * self.dim],
            self.dim,
            &mut self.q_cache,
        );
        Ok(())
    }

    fn eval_dense_pair(
        &self,
        y_old: &[f64],
        x: f64,
        h: f64,
        state_out: &mut [f64],
        deriv_out: &mut [f64],
    ) {
        rk45_eval_dense_pair(y_old, &self.q_cache, x, h, state_out, deriv_out);
    }

    fn refine_event(
        &mut self,
        _rhs: &mut RhsCallback<'_>,
        event_fn: &mut EventFn<'_>,
        seg: &StepSegment<'_>,
        opts: &AdaptiveOptions,
        y_hit: &mut [f64],
    ) -> LeibnizResult<f64> {
        rk45_refine_in_step(
            event_fn,
            seg.t,
            seg.y,
            seg.h,
            &self.k_flat[..(S + 1) * self.dim],
            self.dim,
            opts.direction.as_i32(),
            opts.xtol,
            opts.gtol,
            y_hit,
            &mut self.q_cache,
        )
    }
}

/// Integrate an ODE system with the RKF4(5) adaptive integrator over the
/// requested sample grid `t_eval`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] if `t_eval` is empty. Tolerance/step
/// validation and RHS/event evaluation errors are propagated.
///
/// # Panics
///
/// Does not panic for valid inputs; the non-empty `t_eval` precondition is
/// validated up front (the integrator reads `t_eval[0]` and `t_eval[len - 1]`).
///
/// [`LeibnizError::ValueError`]: crate::runtime::errors::LeibnizError::ValueError
pub fn integrate_rk45(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_eval: &[f64],
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    retain_internal_history: bool,
    event_fn: Option<&mut EventFn<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> LeibnizResult<IntegrationResult> {
    validate_tol(rtol, atol)?;
    validate_steps(max_step, min_step, max_steps)?;
    validate_event_tolerances(xtol, gtol)?;
    super::budget::IntegrationWorkBudget.validate_request(
        y0,
        t_eval,
        max_steps,
        7,
        event_fn.is_some(),
        retain_internal_history,
    )?;
    let mut kernel = Rk45Kernel::new(y0.len());
    let opts = AdaptiveOptions {
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        retain_internal_history,
        direction: crate::dynamics::events::CrossingDirection::try_from(direction)?,
        terminal,
        xtol,
        gtol,
    };
    integrate_adaptive(&mut kernel, rhs, y0, t_eval, event_fn, &opts)
}

#[cfg(test)]
mod tests {
    use super::{P_COLS, rk45_eval_dense_deriv_flat, rk45_eval_dense_flat, rk45_eval_dense_pair};

    #[test]
    fn dense_pair_matches_separate_evaluators() {
        let y_old = [1.0, -0.5, 2.0];
        let mut q_cache = vec![0.0; y_old.len() * P_COLS];
        for i in 0..q_cache.len() {
            q_cache[i] = i as f64 * 0.125 - 0.75;
        }

        let mut state_only = vec![0.0; y_old.len()];
        let mut deriv_only = vec![0.0; y_old.len()];
        let mut state_pair = vec![0.0; y_old.len()];
        let mut deriv_pair = vec![0.0; y_old.len()];

        rk45_eval_dense_flat(&y_old, &q_cache, 0.37, 0.25, &mut state_only);
        rk45_eval_dense_deriv_flat(&q_cache, 0.37, y_old.len(), &mut deriv_only);
        rk45_eval_dense_pair(
            &y_old,
            &q_cache,
            0.37,
            0.25,
            &mut state_pair,
            &mut deriv_pair,
        );

        for i in 0..y_old.len() {
            assert!((state_only[i] - state_pair[i]).abs() < 1.0e-12);
            assert!((deriv_only[i] - deriv_pair[i]).abs() < 1.0e-12);
        }
    }
}
