use crate::errors::{LeibnizError, LeibnizResult};

use super::utils::{
    adjust_step_to_endpoint, clamp_step, compute_initial_step, ensure_finite_scalar,
    ensure_finite_vec, ensure_forward_progress, ensure_positive_finite_step, pi_accept_factor,
    pi_reject_factor, rms_norm,
};
use crate::events::{event_crossed, event_satisfied};

use super::coefficients::rk45;
use super::{
    EventFn, IntegrationResult, IntegratorConfig, IntegratorDescriptor, IntegratorMethod,
    RhsCallback, validate_steps, validate_tol,
};

const P_COLS: usize = 4;

pub(crate) const fn descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Rk45,
        id: "rk45",
        dispatch,
    }
}

fn dispatch(
    config: IntegratorConfig,
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_eval: &[f64],
    retain_internal_history: bool,
    event_fn: Option<&mut EventFn<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> LeibnizResult<IntegrationResult> {
    validate_tol(config.rtol, config.atol)?;
    validate_steps(config.max_step, config.min_step, config.max_steps)?;
    integrate_rk45(
        rhs,
        y0,
        t_eval,
        config.rtol,
        config.atol,
        config.max_step,
        config.min_step,
        config.max_steps,
        retain_internal_history,
        event_fn,
        direction,
        terminal,
        xtol,
        gtol,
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
    let s = 6usize;

    for i in 1..s {
        y_stage.copy_from_slice(y);
        for j in 0..i {
            let ha = h * rk45::A[i][j];
            let k_off = j * dim;
            for d in 0..dim {
                y_stage[d] += ha * k_flat[k_off + d];
            }
        }
        rhs(
            t + rk45::C[i] * h,
            y_stage,
            &mut k_flat[i * dim..(i + 1) * dim],
        )?;
    }

    y_high.copy_from_slice(y);
    for (j, &bj) in rk45::B_HIGH.iter().enumerate().take(s) {
        let hb = h * bj;
        let k_off = j * dim;
        for d in 0..dim {
            y_high[d] += hb * k_flat[k_off + d];
        }
    }

    rhs(t + h, y_high, &mut k_flat[s * dim..(s + 1) * dim])?;

    for d in 0..dim {
        err_vec[d] = 0.0;
    }
    for (j, &coeff) in rk45::E.iter().enumerate() {
        let hc = h * coeff;
        let k_off = j * dim;
        for d in 0..dim {
            err_vec[d] += hc * k_flat[k_off + d];
        }
    }
    Ok(())
}

/// Build the dense-output Q coefficients into a flat buffer of size `dim * P_COLS`.
/// Layout: q_cache[d * P_COLS + c] for dimension d, column c.
fn rk45_build_q_cache_flat(k_segment: &[f64], dim: usize, q_cache: &mut [f64]) {
    for v in q_cache.iter_mut() {
        *v = 0.0;
    }
    for c in 0..P_COLS {
        for (r, row) in rk45::P.iter().enumerate() {
            let coeff = row[c];
            if coeff != 0.0 {
                let k_off = r * dim;
                for d in 0..dim {
                    q_cache[d * P_COLS + c] += coeff * k_segment[k_off + d];
                }
            }
        }
    }
}

fn rk45_eval_dense_flat(y_old: &[f64], q_cache: &[f64], x: f64, hseg: f64, out: &mut [f64]) {
    let mut p = [0.0_f64; P_COLS];
    let mut val = x;
    for item in p.iter_mut() {
        *item = val;
        val *= x;
    }

    for d in 0..y_old.len() {
        let base = d * P_COLS;
        let mut acc = 0.0;
        for c in 0..P_COLS {
            acc += q_cache[base + c] * p[c];
        }
        out[d] = y_old[d] + hseg * acc;
    }
}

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
    let alpha = crate::rootfinding::brent_try(
        &mut |x| {
            rk45_eval_dense_flat(y0, q_cache, x, h, y_buf);
            event_fn.eval(t0 + x * h, y_buf)
        },
        0.0,
        1.0,
        alpha_tol,
        128,
    )?
    .unwrap_or(1.0);

    rk45_eval_dense_flat(y0, q_cache, alpha, h, y_buf);
    Ok(t0 + alpha * h)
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
    retain_internal_history: bool,
    mut event_fn: Option<&mut EventFn<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> LeibnizResult<IntegrationResult> {
    let dim = y0.len();
    let t0 = t_eval[0];
    let tf = t_eval[t_eval.len() - 1];

    let mut k_flat = vec![0.0; 7 * dim];
    let mut y_stage = vec![0.0; dim];
    let mut y_high_buf = vec![0.0; dim];
    let mut err_vec_buf = vec![0.0; dim];
    let mut err_scaled = vec![0.0; dim];

    if let Some(event_cb) = event_fn.as_deref_mut() {
        let mut t = t0;
        let mut y = y0.to_vec();

        rhs(t, &y, &mut k_flat[..dim])?;
        #[cfg(debug_assertions)]
        ensure_finite_vec(&k_flat[..dim], "RK45 produced a non-finite derivative")?;

        let mut ts = vec![t];
        let mut states_flat = Vec::with_capacity(dim * 64);
        let mut derivatives_flat = Vec::with_capacity(dim * 64);
        states_flat.extend_from_slice(&y);
        derivatives_flat.extend_from_slice(&k_flat[..dim]);

        let mut g_prev = event_cb.eval(t, &y)?;
        let mut h = compute_initial_step(&y, &k_flat[..dim], rtol, atol, min_step, max_step);
        let mut err_prev = -1.0;
        let mut accepted = 0usize;
        let mut rejected = 0usize;
        let mut event_hit = false;
        let mut event_time: Option<f64> = None;
        let mut event_state: Option<Vec<f64>> = None;

        if event_satisfied(g_prev, gtol) {
            event_hit = true;
            event_time = Some(t);
            event_state = Some(y.clone());
            if terminal {
                return Ok(IntegrationResult {
                    dim,
                    internal_times: None,
                    internal_states_flat: None,
                    times: ts,
                    states_flat,
                    derivatives_flat,
                    accepted_steps: accepted,
                    rejected_steps: rejected,
                    event_hit,
                    event_time,
                    event_state,
                });
            }
        }

        let mut y_hit_buf = vec![0.0; dim];
        let mut f_hit_buf = vec![0.0; dim];
        let mut q_cache = vec![0.0; dim * P_COLS];

        while t < tf {
            if accepted + rejected >= max_steps {
                return Err(LeibnizError::Runtime(
                    "RK45 reached max_steps before endpoint".into(),
                ));
            }

            h = clamp_step(h, max_step, min_step);
            h = adjust_step_to_endpoint(t, h, tf);
            ensure_positive_finite_step(h, "RK45 produced a non-positive step size")?;

            rk45_step(
                rhs,
                t,
                &y,
                h,
                &mut k_flat,
                &mut y_stage,
                &mut y_high_buf,
                &mut err_vec_buf,
            )?;
            #[cfg(debug_assertions)]
            {
                ensure_finite_vec(&y_high_buf, "RK45 produced a non-finite trial state")?;
                ensure_finite_vec(&err_vec_buf, "RK45 produced a non-finite error estimate")?;
            }

            for i in 0..dim {
                let sc = atol + rtol * y[i].abs().max(y_high_buf[i].abs());
                err_scaled[i] = err_vec_buf[i] / sc;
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

                let g_new = event_cb.eval(t_new, &y_high_buf)?;
                accepted += 1;

                if event_crossed(g_prev, g_new, direction) {
                    let t_hit = rk45_refine_in_step(
                        event_cb,
                        t,
                        &y,
                        h,
                        &k_flat[..7 * dim],
                        dim,
                        direction,
                        xtol,
                        gtol,
                        &mut y_hit_buf,
                        &mut q_cache,
                    )?;
                    #[cfg(debug_assertions)]
                    ensure_finite_vec(
                        &y_hit_buf,
                        "RK45 event refinement produced a non-finite state",
                    )?;

                    rhs(t_hit, &y_hit_buf, &mut f_hit_buf)?;
                    #[cfg(debug_assertions)]
                    ensure_finite_vec(
                        &f_hit_buf,
                        "RK45 event refinement produced a non-finite derivative",
                    )?;

                    if !event_hit {
                        event_hit = true;
                        event_time = Some(t_hit);
                        event_state = Some(y_hit_buf.clone());
                    }
                    if terminal {
                        ts.push(t_hit);
                        states_flat.extend_from_slice(&y_hit_buf);
                        derivatives_flat.extend_from_slice(&f_hit_buf);
                        return Ok(IntegrationResult {
                            dim,
                            internal_times: None,
                            internal_states_flat: None,
                            times: ts,
                            states_flat,
                            derivatives_flat,
                            accepted_steps: accepted,
                            rejected_steps: rejected,
                            event_hit,
                            event_time,
                            event_state,
                        });
                    }
                }

                ts.push(t_new);
                states_flat.extend_from_slice(&y_high_buf);
                derivatives_flat.extend_from_slice(&k_flat[6 * dim..7 * dim]);

                y.copy_from_slice(&y_high_buf);
                k_flat.copy_within(6 * dim..7 * dim, 0);
                t = t_new;
                g_prev = g_new;
                h *= pi_accept_factor(err_norm, err_prev, 5.0);
                err_prev = err_norm;
            } else {
                rejected += 1;
                let h_new = clamp_step(h * pi_reject_factor(err_norm, 5.0), max_step, min_step);
                if h_new <= min_step && err_norm > 1.0 {
                    return Err(LeibnizError::Runtime(
                        "RK45 step underflow while trying to satisfy tolerances".into(),
                    ));
                }
                h = h_new;
            }
        }

        return Ok(IntegrationResult {
            dim,
            internal_times: None,
            internal_states_flat: None,
            times: ts,
            states_flat,
            derivatives_flat,
            accepted_steps: accepted,
            rejected_steps: rejected,
            event_hit,
            event_time,
            event_state,
        });
    }

    // ---- non-event path (streaming dense output) ----
    let mut t = t0;
    let mut y = y0.to_vec();

    rhs(t, &y, &mut k_flat[..dim])?;

    let mut ts_internal = retain_internal_history.then(|| vec![t]);
    let mut ys_internal = retain_internal_history.then(|| {
        let mut ys = Vec::with_capacity(dim * 64);
        ys.extend_from_slice(&y);
        ys
    });

    let mut states_flat = vec![0.0; t_eval.len() * dim];
    let mut derivatives_flat = vec![0.0; t_eval.len() * dim];
    let mut q_cache = vec![0.0; dim * P_COLS];

    states_flat[..dim].copy_from_slice(&y);
    derivatives_flat[..dim].copy_from_slice(&k_flat[..dim]);
    let mut eval_idx = 1usize;

    let mut h = compute_initial_step(&y, &k_flat[..dim], rtol, atol, min_step, max_step);
    let mut err_prev = -1.0;
    let mut accepted = 0usize;
    let mut rejected = 0usize;

    while t < tf {
        if accepted + rejected >= max_steps {
            return Err(LeibnizError::Runtime(
                "RK45 reached max_steps before endpoint".into(),
            ));
        }

        h = clamp_step(h, max_step, min_step);
        h = adjust_step_to_endpoint(t, h, tf);
        ensure_positive_finite_step(h, "RK45 produced a non-positive step size")?;

        rk45_step(
            rhs,
            t,
            &y,
            h,
            &mut k_flat,
            &mut y_stage,
            &mut y_high_buf,
            &mut err_vec_buf,
        )?;
        #[cfg(debug_assertions)]
        {
            ensure_finite_vec(&y_high_buf, "RK45 produced a non-finite trial state")?;
            ensure_finite_vec(&err_vec_buf, "RK45 produced a non-finite error estimate")?;
        }

        for i in 0..dim {
            let sc = atol + rtol * y[i].abs().max(y_high_buf[i].abs());
            err_scaled[i] = err_vec_buf[i] / sc;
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

            if let Some(ts_internal) = ts_internal.as_mut() {
                ts_internal.push(t_new);
            }
            if let Some(ys_internal) = ys_internal.as_mut() {
                ys_internal.extend_from_slice(&y_high_buf);
            }

            if eval_idx < t_eval.len() && t_eval[eval_idx] <= t_new {
                rk45_build_q_cache_flat(&k_flat[..7 * dim], dim, &mut q_cache);
                while eval_idx < t_eval.len() && t_eval[eval_idx] <= t_new {
                    let t_q = t_eval[eval_idx];
                    let x = if h == 0.0 { 0.0 } else { (t_q - t) / h };
                    let out_off = eval_idx * dim;
                    rk45_eval_dense_flat(
                        &y,
                        &q_cache,
                        x,
                        h,
                        &mut states_flat[out_off..out_off + dim],
                    );
                    ensure_finite_vec(
                        &states_flat[out_off..out_off + dim],
                        "RK45 dense output produced a non-finite state",
                    )?;
                    rk45_eval_dense_deriv_flat(
                        &q_cache,
                        x,
                        dim,
                        &mut derivatives_flat[out_off..out_off + dim],
                    );
                    ensure_finite_vec(
                        &derivatives_flat[out_off..out_off + dim],
                        "RK45 dense output produced a non-finite derivative",
                    )?;
                    eval_idx += 1;
                }
            }

            y.copy_from_slice(&y_high_buf);
            k_flat.copy_within(6 * dim..7 * dim, 0);
            t = t_new;
            accepted += 1;
            h *= pi_accept_factor(err_norm, err_prev, 5.0);
            err_prev = err_norm;
        } else {
            rejected += 1;
            let h_new = clamp_step(h * pi_reject_factor(err_norm, 5.0), max_step, min_step);
            if h_new <= min_step && err_norm > 1.0 {
                return Err(LeibnizError::Runtime(
                    "RK45 step underflow while trying to satisfy tolerances".into(),
                ));
            }
            h = h_new;
        }
    }

    Ok(IntegrationResult {
        dim,
        times: t_eval.to_vec(),
        states_flat,
        derivatives_flat,
        internal_times: ts_internal,
        internal_states_flat: ys_internal,
        accepted_steps: accepted,
        rejected_steps: rejected,
        event_hit: false,
        event_time: None,
        event_state: None,
    })
}
