use pyo3::exceptions::PyRuntimeError;
use pyo3::PyResult;

pub const SAFETY: f64 = 0.9;
pub const MIN_FACTOR: f64 = 0.2;
pub const MAX_FACTOR: f64 = 10.0;

pub fn has_non_finite(v: &[f64]) -> bool {
    v.iter().any(|x| !x.is_finite())
}

pub fn ensure_finite_vec(v: &[f64], message: &str) -> PyResult<()> {
    if has_non_finite(v) {
        return Err(PyRuntimeError::new_err(message.to_string()));
    }
    Ok(())
}

pub fn ensure_finite_scalar(value: f64, message: &str) -> PyResult<()> {
    if !value.is_finite() {
        return Err(PyRuntimeError::new_err(message.to_string()));
    }
    Ok(())
}

pub fn ensure_positive_finite_step(h: f64, message: &str) -> PyResult<()> {
    if !h.is_finite() || h <= 0.0 {
        return Err(PyRuntimeError::new_err(message.to_string()));
    }
    Ok(())
}

pub fn ensure_forward_progress(t: f64, t_new: f64, message: &str) -> PyResult<()> {
    if !t_new.is_finite() || t_new <= t {
        return Err(PyRuntimeError::new_err(message.to_string()));
    }
    Ok(())
}

pub fn event_satisfied(g: f64, gtol: f64) -> bool {
    g.abs() <= gtol
}

pub fn event_crossed(g_prev: f64, g_new: f64, direction: i32) -> bool {
    if direction == 0 {
        (g_prev < 0.0 && g_new >= 0.0) || (g_prev > 0.0 && g_new <= 0.0)
    } else if direction > 0 {
        g_prev < 0.0 && g_new >= 0.0
    } else {
        g_prev > 0.0 && g_new <= 0.0
    }
}

pub fn crossed_direction(g_left: f64, g_mid: f64, direction: i32) -> bool {
    if direction == 0 {
        (g_left < 0.0 && g_mid > 0.0) || (g_left > 0.0 && g_mid < 0.0)
    } else if direction > 0 {
        g_left < 0.0 && g_mid > 0.0
    } else {
        g_left > 0.0 && g_mid < 0.0
    }
}

pub fn bisection_update(
    mut a: f64,
    mut b: f64,
    mut g_left: f64,
    mid: f64,
    g_mid: f64,
    crossed: bool,
) -> (f64, f64, f64) {
    if crossed {
        b = mid;
    } else {
        a = mid;
        g_left = g_mid;
    }
    (a, b, g_left)
}

pub fn bracket_converged(a: f64, b: f64, h: f64, xtol: f64) -> bool {
    (b - a) * h.abs() <= xtol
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
    if t + h > t_end {
        (t_end - t).abs()
    } else {
        h
    }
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

pub fn error_scale(y: &[f64], y_high: &[f64], rtol: f64, atol: f64) -> Vec<f64> {
    y.iter()
        .zip(y_high.iter())
        .map(|(ya, yb)| atol + rtol * ya.abs().max(yb.abs()))
        .collect()
}

pub fn rms_norm(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let sum = v.iter().map(|x| x * x).sum::<f64>();
    (sum / v.len() as f64).sqrt()
}
