use pyo3::PyResult;
use pyo3::exceptions::PyRuntimeError;

use crate::coefficients::rk45;
use crate::utils::{
    adjust_step_to_endpoint, bisection_update, bracket_converged, clamp_step, compute_initial_step,
    crossed_direction, ensure_finite_scalar, ensure_finite_vec, ensure_forward_progress,
    ensure_positive_finite_step, error_scale, event_crossed, event_satisfied, pi_accept_factor,
    pi_reject_factor, rms_norm,
};

use super::{EventCallback, IntegrationResult, RhsCallback};

fn rk45_step(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
) -> PyResult<(Vec<f64>, Vec<f64>, Vec<f64>, Vec<Vec<f64>>)> {
    let s = 6usize;
    let dim = y.len();
    let mut k = vec![vec![0.0; dim]; s + 1];
    k[0] = rhs(t, y)?;

    for i in 1..s {
        let mut y_stage = y.to_vec();
        for j in 0..i {
            let aij = rk45::A[i][j];
            if aij != 0.0 {
                for d in 0..dim {
                    y_stage[d] += h * aij * k[j][d];
                }
            }
        }
        k[i] = rhs(t + rk45::C[i] * h, &y_stage)?;
    }

    let mut y_high = y.to_vec();
    for (j, bj) in rk45::B_HIGH.iter().enumerate().take(s) {
        if *bj != 0.0 {
            for d in 0..dim {
                y_high[d] += h * *bj * k[j][d];
            }
        }
    }

    k[s] = rhs(t + h, &y_high)?;

    let mut err_vec = vec![0.0; dim];
    for (j, coeff) in rk45::E.iter().enumerate() {
        if *coeff != 0.0 {
            for (d, val) in err_vec.iter_mut().enumerate() {
                *val += h * *coeff * k[j][d];
            }
        }
    }

    let mut y_low = y_high.clone();
    for d in 0..dim {
        y_low[d] -= err_vec[d];
    }

    Ok((y_high, y_low, err_vec, k))
}

fn rk45_build_q_cache(kseg: &[Vec<f64>], dim: usize) -> Vec<Vec<f64>> {
    let p_cols = rk45::P[0].len();
    let mut q_cache = vec![vec![0.0; p_cols]; dim];

    for c in 0..p_cols {
        for (r, krow) in kseg.iter().enumerate() {
            let coeff = rk45::P[r][c];
            if coeff != 0.0 {
                for d in 0..dim {
                    q_cache[d][c] += coeff * krow[d];
                }
            }
        }
    }
    q_cache
}

fn rk45_eval_dense(y_old: &[f64], q_cache: &[Vec<f64>], x: f64, hseg: f64) -> Vec<f64> {
    let p_len = rk45::P[0].len();
    let mut p = vec![0.0; p_len];
    let mut val = x;
    for item in p.iter_mut().take(p_len) {
        *item = val;
        val *= x;
    }

    let mut y_val = vec![0.0; y_old.len()];
    for d in 0..y_old.len() {
        let mut acc = 0.0;
        for (c, pow) in p.iter().enumerate().take(p_len) {
            acc += q_cache[d][c] * *pow;
        }
        y_val[d] = y_old[d] + hseg * acc;
    }
    y_val
}

fn rk45_refine_in_step(
    event_fn: &mut EventCallback<'_>,
    t0: f64,
    y0: &[f64],
    h: f64,
    kseg: &[Vec<f64>],
    direction: i32,
    xtol: f64,
    gtol: f64,
) -> PyResult<(f64, Vec<f64>)> {
    let dim = y0.len();
    let q_cache = rk45_build_q_cache(kseg, dim);
    let mut a = 0.0;
    let mut b = 1.0;
    let mut g_left = event_fn(t0, y0)?;

    for _ in 0..128 {
        let mid = 0.5 * (a + b);
        let y_mid = rk45_eval_dense(y0, &q_cache, mid, h);
        let g_mid = event_fn(t0 + mid * h, &y_mid)?;
        if g_mid.abs() <= gtol {
            return Ok((t0 + mid * h, y_mid));
        }

        let crossed = crossed_direction(g_left, g_mid, direction);
        (a, b, g_left) = bisection_update(a, b, g_left, mid, g_mid, crossed);
        if bracket_converged(a, b, h, xtol) {
            break;
        }
    }

    let x_hit = b;
    let y_hit = rk45_eval_dense(y0, &q_cache, x_hit, h);
    Ok((t0 + x_hit * h, y_hit))
}

pub fn integrate_rk45(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_eval: &[f64],
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    mut event_fn: Option<&mut EventCallback<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<IntegrationResult> {
    let t0 = t_eval[0];
    let tf = t_eval[t_eval.len() - 1];
    let y0_vec = y0.to_vec();

    if let Some(event_cb) = event_fn.as_deref_mut() {
        let mut t = t0;
        let mut y = y0_vec.clone();
        let f_curr = rhs(t, &y)?;
        ensure_finite_vec(&f_curr, "RK45 produced a non-finite derivative")?;
        let mut ts = vec![t];
        let mut ys = vec![y.clone()];
        let mut dys = vec![f_curr.clone()];
        let mut g_prev = event_cb(t, &y)?;
        let mut h = compute_initial_step(&y, &f_curr, rtol, atol, min_step, max_step);
        let mut err_prev = -1.0;
        let mut accepted = 0usize;
        let mut rejected = 0usize;
        let mut event_hit = false;
        let mut event_time: Option<f64> = None;
        let mut event_state: Option<Vec<f64>> = None;

        // If the event is already satisfied at t0, honor it immediately.
        if event_satisfied(g_prev, gtol) {
            event_hit = true;
            event_time = Some(t);
            event_state = Some(y.clone());
            if terminal {
                return Ok(IntegrationResult {
                    times: ts,
                    states: ys,
                    derivatives: dys,
                    internal_times: vec![t],
                    internal_states: vec![y.clone()],
                    accepted_steps: accepted,
                    rejected_steps: rejected,
                    event_hit,
                    event_time,
                    event_state,
                });
            }
        }

        while t < tf {
            if accepted + rejected >= max_steps {
                return Err(PyRuntimeError::new_err(
                    "RK45 reached max_steps before endpoint",
                ));
            }

            h = clamp_step(h, max_step, min_step);
            h = adjust_step_to_endpoint(t, h, tf);
            ensure_positive_finite_step(h, "RK45 produced a non-positive step size")?;

            let (y_high, _y_low, err_vec, k) = rk45_step(rhs, t, &y, h)?;
            ensure_finite_vec(
                &y_high,
                "RK45 produced a non-finite trial state or error estimate",
            )?;
            ensure_finite_vec(
                &err_vec,
                "RK45 produced a non-finite trial state or error estimate",
            )?;
            let scale = error_scale(&y, &y_high, rtol, atol);
            let mut err_scaled = vec![0.0; y.len()];
            for i in 0..y.len() {
                err_scaled[i] = err_vec[i] / scale[i];
            }
            let err_norm = rms_norm(&err_scaled);
            ensure_finite_scalar(err_norm, "RK45 produced a non-finite error norm")?;

            if err_norm <= 1.0 {
                let t_new = t + h;
                ensure_forward_progress(
                    t,
                    t_new,
                    "RK45 step underflow: integrator made no forward progress",
                )?;
                let y_new = y_high;
                let f_new = rhs(t_new, &y_new)?;
                ensure_finite_vec(&f_new, "RK45 produced a non-finite derivative")?;
                let g_new = event_cb(t_new, &y_new)?;
                accepted += 1;

                if event_crossed(g_prev, g_new, direction) {
                    let (t_hit, y_hit) =
                        rk45_refine_in_step(event_cb, t, &y, h, &k, direction, xtol, gtol)?;
                    ensure_finite_vec(&y_hit, "RK45 event refinement produced a non-finite state")?;
                    let f_hit = rhs(t_hit, &y_hit)?;
                    ensure_finite_vec(
                        &f_hit,
                        "RK45 event refinement produced a non-finite derivative",
                    )?;
                    if !event_hit {
                        event_hit = true;
                        event_time = Some(t_hit);
                        event_state = Some(y_hit.clone());
                    }
                    if terminal {
                        ts.push(t_hit);
                        ys.push(y_hit);
                        dys.push(f_hit);
                        return Ok(IntegrationResult {
                            internal_times: ts.clone(),
                            internal_states: ys.clone(),
                            times: ts,
                            states: ys,
                            derivatives: dys,
                            accepted_steps: accepted,
                            rejected_steps: rejected,
                            event_hit,
                            event_time,
                            event_state,
                        });
                    }
                }

                ts.push(t_new);
                ys.push(y_new.clone());
                dys.push(f_new.clone());
                t = t_new;
                y = y_new;
                g_prev = g_new;
                h *= pi_accept_factor(err_norm, err_prev, 5.0);
                err_prev = err_norm;
            } else {
                rejected += 1;
                let h_new = clamp_step(h * pi_reject_factor(err_norm, 5.0), max_step, min_step);
                if h_new <= min_step && err_norm > 1.0 {
                    return Err(PyRuntimeError::new_err(
                        "RK45 step underflow while trying to satisfy tolerances",
                    ));
                }
                h = h_new;
            }
        }

        return Ok(IntegrationResult {
            internal_times: ts.clone(),
            internal_states: ys.clone(),
            times: ts,
            states: ys,
            derivatives: dys,
            accepted_steps: accepted,
            rejected_steps: rejected,
            event_hit,
            event_time,
            event_state,
        });
    }

    let mut t = t0;
    let mut y = y0_vec.clone();
    let mut ts = vec![t];
    let mut ys = vec![y.clone()];
    let mut dys = vec![rhs(t, &y)?];
    let mut ks: Vec<Vec<Vec<f64>>> = Vec::new();

    let mut h = compute_initial_step(&y, &dys[0], rtol, atol, min_step, max_step);
    let mut err_prev = -1.0;
    let mut accepted = 0usize;
    let mut rejected = 0usize;

    while t < tf {
        if accepted + rejected >= max_steps {
            return Err(PyRuntimeError::new_err(
                "RK45 reached max_steps before endpoint",
            ));
        }

        h = clamp_step(h, max_step, min_step);
        h = adjust_step_to_endpoint(t, h, tf);
        ensure_positive_finite_step(h, "RK45 produced a non-positive step size")?;

        let (y_high, _y_low, err_vec, k) = rk45_step(rhs, t, &y, h)?;
        ensure_finite_vec(
            &y_high,
            "RK45 produced a non-finite trial state or error estimate",
        )?;
        ensure_finite_vec(
            &err_vec,
            "RK45 produced a non-finite trial state or error estimate",
        )?;
        let scale = error_scale(&y, &y_high, rtol, atol);
        let mut err_scaled = vec![0.0; y.len()];
        for i in 0..y.len() {
            err_scaled[i] = err_vec[i] / scale[i];
        }
        let err_norm = rms_norm(&err_scaled);
        ensure_finite_scalar(err_norm, "RK45 produced a non-finite error norm")?;

        if err_norm <= 1.0 {
            let t_new = t + h;
            ensure_forward_progress(
                t,
                t_new,
                "RK45 step underflow: integrator made no forward progress",
            )?;
            let y_new = y_high;
            let f_new = rhs(t_new, &y_new)?;
            ensure_finite_vec(&f_new, "RK45 produced a non-finite derivative")?;

            ts.push(t_new);
            ys.push(y_new.clone());
            dys.push(f_new);
            ks.push(k);

            t = t_new;
            y = y_new;
            accepted += 1;
            h *= pi_accept_factor(err_norm, err_prev, 5.0);
            err_prev = err_norm;
        } else {
            rejected += 1;
            let h_new = clamp_step(h * pi_reject_factor(err_norm, 5.0), max_step, min_step);
            if h_new <= min_step && err_norm > 1.0 {
                return Err(PyRuntimeError::new_err(
                    "RK45 step underflow while trying to satisfy tolerances",
                ));
            }
            h = h_new;
        }
    }

    let n_nodes = ts.len();
    let dim = y.len();
    let mut y_out = vec![vec![0.0; dim]; t_eval.len()];
    let mut derivs_out = vec![vec![0.0; dim]; t_eval.len()];
    let mut seg_idx = 0usize;
    let mut last_j: Option<usize> = None;
    let mut q_cache = vec![vec![0.0; rk45::P[0].len()]; dim];

    for (idx, t_q) in t_eval.iter().copied().enumerate() {
        while seg_idx + 1 < n_nodes && ts[seg_idx + 1] <= t_q {
            seg_idx += 1;
        }
        let j = seg_idx.min(n_nodes.saturating_sub(2));
        let t_left = ts[j];
        let t_right = ts[j + 1];
        let hseg = t_right - t_left;
        let x = if hseg == 0.0 {
            0.0
        } else {
            (t_q - t_left) / hseg
        };

        if last_j != Some(j) {
            q_cache = rk45_build_q_cache(&ks[j], dim);
            last_j = Some(j);
        }
        y_out[idx] = rk45_eval_dense(&ys[j], &q_cache, x, hseg);
        ensure_finite_vec(&y_out[idx], "RK45 dense output produced a non-finite state")?;
        derivs_out[idx] = rhs(t_q, &y_out[idx])?;
        ensure_finite_vec(
            &derivs_out[idx],
            "RK45 dense output produced a non-finite derivative",
        )?;
    }

    Ok(IntegrationResult {
        times: t_eval.to_vec(),
        states: y_out,
        derivatives: derivs_out,
        internal_times: ts,
        internal_states: ys,
        accepted_steps: accepted,
        rejected_steps: rejected,
        event_hit: false,
        event_time: None,
        event_state: None,
    })
}
