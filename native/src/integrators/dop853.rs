use pyo3::PyResult;
use pyo3::exceptions::PyRuntimeError;

use crate::coefficients::dop853 as dop853_coeff;
use crate::utils::{
    adjust_step_to_endpoint, bisection_update, bracket_converged, clamp_step, compute_initial_step,
    crossed_direction, ensure_finite_scalar, ensure_finite_vec, ensure_forward_progress,
    ensure_positive_finite_step, error_scale, event_crossed, event_satisfied, pi_accept_factor,
    pi_reject_factor,
};

use super::{EventCallback, IntegrationResult, RhsCallback};

fn dop853_step(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    a: &[[f64; dop853_coeff::N_STAGES]; dop853_coeff::N_STAGES],
    b_high: &[f64; dop853_coeff::N_STAGES],
    c: &[f64; dop853_coeff::N_STAGES],
    e5: &[f64; dop853_coeff::N_STAGES + 1],
    e3: &[f64; dop853_coeff::N_STAGES + 1],
) -> PyResult<(
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<Vec<f64>>,
)> {
    let s = dop853_coeff::N_STAGES;
    let dim = y.len();
    let mut k = vec![vec![0.0; dim]; s + 1];
    k[0] = rhs(t, y)?;

    for i in 1..s {
        let mut y_stage = y.to_vec();
        for j in 0..i {
            let aij = a[i][j];
            if aij != 0.0 {
                for d in 0..dim {
                    y_stage[d] += h * aij * k[j][d];
                }
            }
        }
        k[i] = rhs(t + c[i] * h, &y_stage)?;
    }

    let mut y_high = y.to_vec();
    for j in 0..s {
        let bj = b_high[j];
        if bj != 0.0 {
            for d in 0..dim {
                y_high[d] += h * bj * k[j][d];
            }
        }
    }

    k[s] = rhs(t + h, &y_high)?;

    let mut err5 = vec![0.0; dim];
    let mut err3 = vec![0.0; dim];
    for j in 0..(s + 1) {
        let c5 = e5[j];
        let c3 = e3[j];
        if c5 != 0.0 {
            for d in 0..dim {
                err5[d] += c5 * k[j][d];
            }
        }
        if c3 != 0.0 {
            for d in 0..dim {
                err3[d] += c3 * k[j][d];
            }
        }
    }
    for d in 0..dim {
        err5[d] *= h;
        err3[d] *= h;
    }

    let mut err_vec = vec![0.0; dim];
    for d in 0..dim {
        let denom = err5[d].abs().hypot(0.1 * err3[d].abs());
        err_vec[d] = if denom > 0.0 {
            err5[d] * (err5[d].abs() / denom)
        } else {
            err5[d]
        };
    }

    let mut y_low = y_high.clone();
    for d in 0..dim {
        y_low[d] -= err_vec[d];
    }

    Ok((y_high, y_low, err_vec, err5, err3, k))
}

fn dop853_build_dense_cache(
    rhs: &mut RhsCallback<'_>,
    t_old: f64,
    y_old: &[f64],
    f_old: &[f64],
    y_new: &[f64],
    f_new: &[f64],
    hseg: f64,
    kseg: &[Vec<f64>],
    a_full: &[[f64; dop853_coeff::N_STAGES_EXTENDED]; dop853_coeff::N_STAGES_EXTENDED],
    c_full: &[f64; dop853_coeff::N_STAGES_EXTENDED],
    d_coeff: &[[f64; dop853_coeff::N_STAGES_EXTENDED]; dop853_coeff::INTERPOLATOR_POWER - 3],
) -> PyResult<Vec<Vec<f64>>> {
    let dim = y_old.len();
    let s_used = kseg.len();

    let mut kext = vec![vec![0.0; dim]; dop853_coeff::N_STAGES_EXTENDED];
    for r in 0..s_used {
        kext[r].copy_from_slice(&kseg[r]);
    }

    for srow in s_used..dop853_coeff::N_STAGES_EXTENDED {
        let mut y_stage = vec![0.0; dim];
        for d in 0..dim {
            let mut acc = 0.0;
            for (r, _) in kext.iter().enumerate().take(srow) {
                let a = a_full[srow][r];
                if a != 0.0 {
                    acc += a * kext[r][d];
                }
            }
            y_stage[d] = y_old[d] + hseg * acc;
        }
        let t_stage = t_old + c_full[srow] * hseg;
        kext[srow] = rhs(t_stage, &y_stage)?;
    }

    let mut f_cache = vec![vec![0.0; dim]; dop853_coeff::INTERPOLATOR_POWER];
    for d in 0..dim {
        let delta = y_new[d] - y_old[d];
        f_cache[0][d] = delta;
        f_cache[1][d] = hseg * f_old[d] - delta;
        f_cache[2][d] = 2.0 * delta - hseg * (f_new[d] + f_old[d]);
    }

    for irem in 0..(dop853_coeff::INTERPOLATOR_POWER - 3) {
        for d in 0..dim {
            let mut acc = 0.0;
            for (r, _) in kext
                .iter()
                .enumerate()
                .take(dop853_coeff::N_STAGES_EXTENDED)
            {
                let coeff = d_coeff[irem][r];
                if coeff != 0.0 {
                    acc += coeff * kext[r][d];
                }
            }
            f_cache[3 + irem][d] = hseg * acc;
        }
    }

    Ok(f_cache)
}

fn dop853_eval_dense(y_old: &[f64], f_cache: &[Vec<f64>], x: f64) -> Vec<f64> {
    let dim = y_old.len();
    let mut y_val = vec![0.0; dim];

    for i in (0..dop853_coeff::INTERPOLATOR_POWER).rev() {
        for d in 0..dim {
            y_val[d] += f_cache[i][d];
        }
        if (dop853_coeff::INTERPOLATOR_POWER - 1 - i) % 2 == 0 {
            for v in &mut y_val {
                *v *= x;
            }
        } else {
            let one_minus_x = 1.0 - x;
            for v in &mut y_val {
                *v *= one_minus_x;
            }
        }
    }

    for d in 0..dim {
        y_val[d] += y_old[d];
    }
    y_val
}

fn dop853_refine_in_step(
    rhs: &mut RhsCallback<'_>,
    event_fn: &mut EventCallback<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    h: f64,
    kseg: &[Vec<f64>],
    a_full: &[[f64; dop853_coeff::N_STAGES_EXTENDED]; dop853_coeff::N_STAGES_EXTENDED],
    c_full: &[f64; dop853_coeff::N_STAGES_EXTENDED],
    d_coeff: &[[f64; dop853_coeff::N_STAGES_EXTENDED]; dop853_coeff::INTERPOLATOR_POWER - 3],
    direction: i32,
    xtol: f64,
    gtol: f64,
) -> PyResult<(f64, Vec<f64>)> {
    let f_cache =
        dop853_build_dense_cache(rhs, t0, y0, f0, y1, f1, h, kseg, a_full, c_full, d_coeff)?;

    let mut a = 0.0;
    let mut b = 1.0;
    let mut g_left = event_fn(t0, y0)?;

    for _ in 0..128 {
        let mid = 0.5 * (a + b);
        let y_mid = dop853_eval_dense(y0, &f_cache, mid);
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
    let y_hit = dop853_eval_dense(y0, &f_cache, x_hit);
    Ok((t0 + x_hit * h, y_hit))
}

fn dop853_error_norm(h: f64, err5: &[f64], err3: &[f64], scale: &[f64]) -> f64 {
    let mut err5_norm_2 = 0.0;
    let mut err3_norm_2 = 0.0;
    for i in 0..err5.len() {
        let e5 = err5[i] / scale[i];
        let e3 = err3[i] / scale[i];
        err5_norm_2 += e5 * e5;
        err3_norm_2 += e3 * e3;
    }
    if err5_norm_2 == 0.0 && err3_norm_2 == 0.0 {
        0.0
    } else {
        let denom = err5_norm_2 + 0.01 * err3_norm_2;
        h.abs() * err5_norm_2 / (denom * scale.len() as f64).sqrt()
    }
}

pub fn integrate_dop853(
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
    let a_full = dop853_coeff::a_full();
    let a = dop853_coeff::a_main();
    let c_full = dop853_coeff::c_full();
    let c = dop853_coeff::c_main();
    let b_high = dop853_coeff::b_high();
    let e5 = dop853_coeff::e5();
    let e3 = dop853_coeff::e3();
    let d_coeff = dop853_coeff::d();

    let t0 = t_eval[0];
    let tf = t_eval[t_eval.len() - 1];
    let y0_vec = y0.to_vec();

    if let Some(event_cb) = event_fn.as_deref_mut() {
        let mut t = t0;
        let mut y = y0_vec.clone();
        let mut f_curr = rhs(t, &y)?;
        ensure_finite_vec(&f_curr, "DOP853 produced a non-finite derivative")?;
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
                    "DOP853 reached max_steps before endpoint",
                ));
            }

            h = clamp_step(h, max_step, min_step);
            h = adjust_step_to_endpoint(t, h, tf);
            ensure_positive_finite_step(h, "DOP853 produced a non-positive step size")?;

            let (y_high, _y_low, _err_vec, err5, err3, k) =
                dop853_step(rhs, t, &y, h, &a, &b_high, &c, &e5, &e3)?;
            ensure_finite_vec(
                &y_high,
                "DOP853 produced a non-finite trial state or error estimate",
            )?;
            ensure_finite_vec(
                &err5,
                "DOP853 produced a non-finite trial state or error estimate",
            )?;
            ensure_finite_vec(
                &err3,
                "DOP853 produced a non-finite trial state or error estimate",
            )?;
            let scale = error_scale(&y, &y_high, rtol, atol);
            let err_norm = dop853_error_norm(h, &err5, &err3, &scale);
            ensure_finite_scalar(err_norm, "DOP853 produced a non-finite error norm")?;

            if err_norm <= 1.0 {
                let t_new = t + h;
                ensure_forward_progress(
                    t,
                    t_new,
                    "DOP853 step underflow: integrator made no forward progress",
                )?;
                let y_new = y_high;
                let f_new = rhs(t_new, &y_new)?;
                ensure_finite_vec(&f_new, "DOP853 produced a non-finite derivative")?;
                let g_new = event_cb(t_new, &y_new)?;
                accepted += 1;

                if event_crossed(g_prev, g_new, direction) {
                    let (t_hit, y_hit) = dop853_refine_in_step(
                        rhs, event_cb, t, &y, &f_curr, &y_new, &f_new, h, &k, &a_full, &c_full,
                        &d_coeff, direction, xtol, gtol,
                    )?;
                    ensure_finite_vec(
                        &y_hit,
                        "DOP853 event refinement produced a non-finite state",
                    )?;
                    let f_hit = rhs(t_hit, &y_hit)?;
                    ensure_finite_vec(
                        &f_hit,
                        "DOP853 event refinement produced a non-finite derivative",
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
                f_curr = f_new;
                g_prev = g_new;
                h *= pi_accept_factor(err_norm, err_prev, 8.0);
                err_prev = err_norm;
            } else {
                rejected += 1;
                let h_new = clamp_step(h * pi_reject_factor(err_norm, 8.0), max_step, min_step);
                if h_new <= min_step && err_norm > 1.0 {
                    return Err(PyRuntimeError::new_err(
                        "DOP853 step underflow while trying to satisfy tolerances",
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
                "DOP853 reached max_steps before endpoint",
            ));
        }

        h = clamp_step(h, max_step, min_step);
        h = adjust_step_to_endpoint(t, h, tf);
        ensure_positive_finite_step(h, "DOP853 produced a non-positive step size")?;

        let (y_high, _y_low, _err_vec, err5, err3, k) =
            dop853_step(rhs, t, &y, h, &a, &b_high, &c, &e5, &e3)?;
        ensure_finite_vec(
            &y_high,
            "DOP853 produced a non-finite trial state or error estimate",
        )?;
        ensure_finite_vec(
            &err5,
            "DOP853 produced a non-finite trial state or error estimate",
        )?;
        ensure_finite_vec(
            &err3,
            "DOP853 produced a non-finite trial state or error estimate",
        )?;
        let scale = error_scale(&y, &y_high, rtol, atol);
        let err_norm = dop853_error_norm(h, &err5, &err3, &scale);
        ensure_finite_scalar(err_norm, "DOP853 produced a non-finite error norm")?;

        if err_norm <= 1.0 {
            let t_new = t + h;
            ensure_forward_progress(
                t,
                t_new,
                "DOP853 step underflow: integrator made no forward progress",
            )?;
            let y_new = y_high;
            let f_new = rhs(t_new, &y_new)?;
            ensure_finite_vec(&f_new, "DOP853 produced a non-finite derivative")?;

            ts.push(t_new);
            ys.push(y_new.clone());
            dys.push(f_new);
            ks.push(k);

            t = t_new;
            y = y_new;
            accepted += 1;
            h *= pi_accept_factor(err_norm, err_prev, 8.0);
            err_prev = err_norm;
        } else {
            rejected += 1;
            let h_new = clamp_step(h * pi_reject_factor(err_norm, 8.0), max_step, min_step);
            if h_new <= min_step && err_norm > 1.0 {
                return Err(PyRuntimeError::new_err(
                    "DOP853 step underflow while trying to satisfy tolerances",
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
    let mut f_cache = vec![vec![0.0; dim]; dop853_coeff::INTERPOLATOR_POWER];

    for (idx, t_q) in t_eval.iter().copied().enumerate() {
        while seg_idx + 1 < n_nodes && ts[seg_idx + 1] <= t_q {
            seg_idx += 1;
        }
        let j = seg_idx.min(n_nodes.saturating_sub(2));
        let t_left = ts[j];
        let t_right = ts[j + 1];
        let hseg = t_right - t_left;
        if hseg == 0.0 {
            y_out[idx] = ys[j].clone();
            derivs_out[idx] = rhs(t_q, &y_out[idx])?;
            continue;
        }
        let x = (t_q - t_left) / hseg;

        if last_j != Some(j) {
            f_cache = dop853_build_dense_cache(
                rhs,
                t_left,
                &ys[j],
                &dys[j],
                &ys[j + 1],
                &dys[j + 1],
                hseg,
                &ks[j],
                &a_full,
                &c_full,
                &d_coeff,
            )?;
            last_j = Some(j);
        }

        y_out[idx] = dop853_eval_dense(&ys[j], &f_cache, x);
        ensure_finite_vec(
            &y_out[idx],
            "DOP853 dense output produced a non-finite state",
        )?;
        derivs_out[idx] = rhs(t_q, &y_out[idx])?;
        ensure_finite_vec(
            &derivs_out[idx],
            "DOP853 dense output produced a non-finite derivative",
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
