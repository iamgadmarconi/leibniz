//! Shared adaptive-step-control utilities: step clamping/adjustment, initial-step
//! estimation, PI accept/reject factors, finiteness guards, and Hermite event
//! refinement used by the adaptive integrators.

use super::RhsCallback;
use crate::{
    math::numerics::interpolation::hermite_basis,
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub const SAFETY: f64 = 0.9;
pub const MIN_FACTOR: f64 = 0.2;
pub const MAX_FACTOR: f64 = 10.0;

pub fn has_non_finite(v: &[f64]) -> bool {
    v.iter().any(|x| !x.is_finite())
}

pub fn ensure_finite_vec(v: &[f64], message: &str) -> LeibnizResult<()> {
    if has_non_finite(v) {
        return Err(LeibnizError::Runtime(message.to_string()));
    }
    Ok(())
}

pub fn ensure_finite_scalar(value: f64, message: &str) -> LeibnizResult<()> {
    if !value.is_finite() {
        return Err(LeibnizError::Runtime(message.to_string()));
    }
    Ok(())
}

pub fn ensure_positive_finite_step(h: f64, message: &str) -> LeibnizResult<()> {
    if !h.is_finite() || h <= 0.0 {
        return Err(LeibnizError::Runtime(message.to_string()));
    }
    Ok(())
}

pub fn ensure_forward_progress(t: f64, t_new: f64, message: &str) -> LeibnizResult<()> {
    if !t_new.is_finite() || t_new <= t {
        return Err(LeibnizError::Runtime(message.to_string()));
    }
    Ok(())
}

/// Compute an initial step size using Hairer's two-phase heuristic.
///
/// Phase 1 estimates `h0 = 0.01 * ||y||/||dy||` (both RMS-scaled).
/// Phase 2 takes an explicit Euler step to estimate the second derivative,
/// then refines: `h1 = (0.01 / max(d1, d2))^(1/order)`.
///
/// The Euler probe is bounded by `t_bound`; it never evaluates the RHS beyond
/// the closed integration interval. Returns `min(100·h0, h1)` clamped to
/// `[min_step, max_step]`.
pub fn compute_initial_step(
    rhs: &mut RhsCallback<'_>,
    t0: f64,
    t_bound: f64,
    y: &[f64],
    dy: &[f64],
    order: u8,
    rtol: f64,
    atol: f64,
    min_step: f64,
    max_step: f64,
) -> LeibnizResult<f64> {
    let available_span = t_bound - t0;
    if available_span <= 0.0 {
        return Ok(min_step);
    }

    let dim = y.len();
    let n = dim as f64;

    // Phase 1: h0 = 0.01 * ||y||_s / ||dy||_s
    let mut d0_sq = 0.0;
    let mut d1_sq = 0.0;
    for i in 0..dim {
        let scale = atol + rtol * y[i].abs();
        let ys = y[i] / scale;
        let ds = dy[i] / scale;
        d0_sq += ys * ys;
        d1_sq += ds * ds;
    }
    let d0 = (d0_sq / n).sqrt();
    let d1 = (d1_sq / n).sqrt();

    let estimated_probe_step = if d0 < 1e-5 || d1 < 1e-5 {
        1e-6
    } else {
        0.01 * d0 / d1
    };
    let probe_step = estimated_probe_step.min(max_step).min(available_span);
    let probe_epoch = (t0 + probe_step).min(t_bound);
    let probe_step = probe_epoch - t0;
    ensure_positive_finite_step(
        probe_step,
        "adaptive initial-step probe made no forward progress",
    )?;

    // Phase 2: explicit Euler step to estimate second derivative
    let mut y1 = vec![0.0; dim];
    let mut f1 = vec![0.0; dim];
    for i in 0..dim {
        y1[i] = y[i] + probe_step * dy[i];
    }
    rhs(probe_epoch, &y1, &mut f1)?;

    let mut d2_sq = 0.0;
    for i in 0..dim {
        let scale = atol + rtol * y[i].abs();
        let diff = (f1[i] - dy[i]) / scale;
        d2_sq += diff * diff;
    }
    let d2 = (d2_sq / n).sqrt() / probe_step;

    let h1 = if d1 <= 1e-15 && d2 <= 1e-15 {
        (1e-6_f64).max(probe_step * 1e-3)
    } else {
        (0.01 / d1.max(d2)).powf(1.0 / f64::from(order))
    };

    Ok((100.0 * probe_step).min(h1).clamp(min_step, max_step))
}

pub fn clamp_step(mut h: f64, max_step: f64, min_step: f64) -> f64 {
    if h > max_step {
        h = max_step;
    }
    if h < min_step {
        h = min_step;
    }
    h
}

pub fn adjust_step_to_endpoint(t: f64, h: f64, t_end: f64) -> f64 {
    if t + h > t_end { (t_end - t).abs() } else { h }
}

pub fn pi_accept_factor(err_norm: f64, err_prev: f64, order: f64) -> f64 {
    let beta = 1.0 / (order + 1.0);
    let alpha = 0.4 * beta;
    let mut factor = if err_prev < 0.0 {
        if err_norm == 0.0 {
            MAX_FACTOR
        } else {
            SAFETY * err_norm.powf(-beta)
        }
    } else if err_norm == 0.0 {
        MAX_FACTOR
    } else {
        SAFETY * err_norm.powf(-beta) * err_prev.powf(alpha)
    };

    if !factor.is_finite() {
        factor = MAX_FACTOR;
    }
    factor.clamp(MIN_FACTOR, MAX_FACTOR)
}

pub fn pi_reject_factor(err_norm: f64, order: f64) -> f64 {
    let err_exp = 1.0 / order;
    let mut factor = if err_norm <= 0.0 {
        MIN_FACTOR
    } else {
        SAFETY * err_norm.powf(-err_exp)
    };
    if !factor.is_finite() {
        factor = MIN_FACTOR;
    }
    factor.clamp(MIN_FACTOR, MAX_FACTOR)
}

// ---------------------------------------------------------------------------
// Hermite cubic interpolation (shared by fixed-step and symplectic)
// ---------------------------------------------------------------------------

/// Evaluate a Hermite cubic interpolant at normalised parameter `x` in [0, 1].
///
/// Given endpoint values `y0`, `y1` and derivatives `f0`, `f1` with step
/// size `h`, fills `out` with the interpolated state.
pub fn hermite_eval_dense(
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    x: f64,
    h: f64,
    out: &mut [f64],
) {
    let (h00, h10, h01, h11) = hermite_basis(x);

    for d in 0..out.len() {
        out[d] = h00 * y0[d] + h10 * (h * f0[d]) + h01 * y1[d] + h11 * (h * f1[d]);
    }
}

/// Refine an event crossing within a Hermite-interpolated step using Brent's
/// method. Returns the event time and fills `y_buf` with the state at that time.
pub fn hermite_refine_in_step(
    event_fn: &mut super::EventFn<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    h: f64,
    _direction: i32,
    xtol: f64,
    _gtol: f64,
    y_buf: &mut [f64],
) -> LeibnizResult<f64> {
    let alpha_tol = xtol / h.abs().max(f64::EPSILON);
    let alpha = crate::math::numerics::rootfinding::brent_try(
        &mut |x| {
            hermite_eval_dense(y0, f0, y1, f1, x, h, y_buf);
            event_fn.eval(t0 + x * h, y_buf)
        },
        0.0,
        1.0,
        alpha_tol,
        128,
    )?
    .ok_or_else(|| {
        LeibnizError::integration(format!(
            "Hermite event refinement failed to converge inside bracket [{t0}, {}]",
            t0 + h
        ))
    })?;

    hermite_eval_dense(y0, f0, y1, f1, alpha, h, y_buf);
    Ok(t0 + alpha * h)
}
