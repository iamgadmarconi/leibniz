use crate::errors::{LeibnizError, LeibnizResult};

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

pub fn select_initial_step(d0: f64, d1: f64, min_step: f64, max_step: f64) -> f64 {
    let mut h = if d0 < 1.0e-5 || d1 < 1.0e-5 {
        1.0e-6
    } else {
        0.01 * d0 / d1
    };
    if h > max_step {
        h = max_step;
    }
    if h < min_step {
        h = min_step;
    }
    h
}

pub fn compute_initial_step(
    y: &[f64],
    dy: &[f64],
    rtol: f64,
    atol: f64,
    min_step: f64,
    max_step: f64,
) -> f64 {
    let mut y_scaled = vec![0.0; y.len()];
    let mut dy_scaled = vec![0.0; y.len()];
    for i in 0..y.len() {
        let scale = atol + rtol * y[i].abs();
        y_scaled[i] = y[i] / scale;
        dy_scaled[i] = dy[i] / scale;
    }
    let d0 = rms_norm(&y_scaled);
    let d1 = rms_norm(&dy_scaled);
    select_initial_step(d0, d1, min_step, max_step)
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

pub fn rms_norm(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let sum = v.iter().map(|x| x * x).sum::<f64>();
    (sum / v.len() as f64).sqrt()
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
    let x2 = x * x;
    let x3 = x2 * x;
    let h00 = 2.0 * x3 - 3.0 * x2 + 1.0;
    let h10 = x3 - 2.0 * x2 + x;
    let h01 = -2.0 * x3 + 3.0 * x2;
    let h11 = x3 - x2;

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
    let alpha = crate::rootfinding::brent_try(
        &mut |x| {
            hermite_eval_dense(y0, f0, y1, f1, x, h, y_buf);
            event_fn.eval(t0 + x * h, y_buf)
        },
        0.0,
        1.0,
        alpha_tol,
        128,
    )?
    .unwrap_or(1.0);

    hermite_eval_dense(y0, f0, y1, f1, alpha, h, y_buf);
    Ok(t0 + alpha * h)
}
