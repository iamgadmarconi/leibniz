use crate::errors::{LeibnizError, LeibnizResult};

use super::utils::{
    adjust_step_to_endpoint, clamp_step, compute_initial_step, ensure_finite_scalar,
    ensure_finite_vec, ensure_forward_progress, ensure_positive_finite_step, pi_accept_factor,
    pi_reject_factor,
};
use crate::events::{event_crossed, event_satisfied};

use super::coefficients::dop853 as dop853_coeff;
use super::{
    EventFn, IntegrationResult, IntegratorConfig, IntegratorDescriptor, IntegratorMethod,
    RhsCallback, validate_steps, validate_tol,
};

const S: usize = dop853_coeff::N_STAGES; // 12
const S1: usize = S + 1; // 13
const N_EXT: usize = dop853_coeff::N_STAGES_EXTENDED; // 16
const IP: usize = dop853_coeff::INTERPOLATOR_POWER; // 7

static A_FULL: [[f64; N_EXT]; N_EXT] = dop853_coeff::a_full();
static A_MAIN: [[f64; S]; S] = dop853_coeff::a_main();
static C_FULL: [f64; N_EXT] = dop853_coeff::c_full();

pub(crate) const fn descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Dop853,
        id: "dop853",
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
    integrate_dop853(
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
static C_MAIN: [f64; S] = dop853_coeff::c_main();
static B_HIGH: [f64; S] = dop853_coeff::b_high();
static E5: [f64; S1] = dop853_coeff::e5();
static E3: [f64; S1] = dop853_coeff::e3();
static D_COEFF: [[f64; N_EXT]; IP - 3] = dop853_coeff::d();

fn dop853_step(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    k_flat: &mut [f64],
    y_stage: &mut [f64],
    y_high: &mut [f64],
    err5: &mut [f64],
    err3: &mut [f64],
    err_vec: &mut [f64],
) -> LeibnizResult<()> {
    let dim = y.len();

    for i in 1..S {
        y_stage.copy_from_slice(y);
        for j in 0..i {
            let ha = h * A_MAIN[i][j];
            let k_off = j * dim;
            for d in 0..dim {
                y_stage[d] += ha * k_flat[k_off + d];
            }
        }
        rhs(
            t + C_MAIN[i] * h,
            y_stage,
            &mut k_flat[i * dim..(i + 1) * dim],
        )?;
    }

    y_high.copy_from_slice(y);
    for j in 0..S {
        let hb = h * B_HIGH[j];
        let k_off = j * dim;
        for d in 0..dim {
            y_high[d] += hb * k_flat[k_off + d];
        }
    }

    rhs(t + h, y_high, &mut k_flat[S * dim..S1 * dim])?;

    for d in 0..dim {
        err5[d] = 0.0;
        err3[d] = 0.0;
    }
    for j in 0..S1 {
        let c5 = E5[j];
        let c3 = E3[j];
        let k_off = j * dim;
        for d in 0..dim {
            err5[d] += c5 * k_flat[k_off + d];
            err3[d] += c3 * k_flat[k_off + d];
        }
    }
    for d in 0..dim {
        err5[d] *= h;
        err3[d] *= h;
    }

    for d in 0..dim {
        let denom = err5[d].abs().hypot(0.1 * err3[d].abs());
        err_vec[d] = if denom > 0.0 {
            err5[d] * (err5[d].abs() / denom)
        } else {
            err5[d]
        };
    }
    Ok(())
}

/// Build the DOP853 dense interpolation cache into a flat buffer of size `IP * dim`.
/// Layout: f_cache[i * dim + d] for polynomial index i, dimension d.
fn dop853_build_dense_cache(
    rhs: &mut RhsCallback<'_>,
    t_old: f64,
    y_old: &[f64],
    f_old: &[f64],
    y_new: &[f64],
    f_new: &[f64],
    hseg: f64,
    k_segment: &[f64],
    dim: usize,
    kext_flat: &mut [f64],
    y_stage: &mut [f64],
    f_cache: &mut [f64],
) -> LeibnizResult<()> {
    kext_flat[..S1 * dim].copy_from_slice(&k_segment[..S1 * dim]);

    for srow in S1..N_EXT {
        for d in 0..dim {
            let mut acc = 0.0;
            for r in 0..srow {
                acc += A_FULL[srow][r] * kext_flat[r * dim + d];
            }
            y_stage[d] = y_old[d] + hseg * acc;
        }
        let t_stage = t_old + C_FULL[srow] * hseg;
        rhs(
            t_stage,
            y_stage,
            &mut kext_flat[srow * dim..(srow + 1) * dim],
        )?;
    }

    for d in 0..dim {
        let delta = y_new[d] - y_old[d];
        f_cache[0 * dim + d] = delta;
        f_cache[1 * dim + d] = hseg * f_old[d] - delta;
        f_cache[2 * dim + d] = 2.0 * delta - hseg * (f_new[d] + f_old[d]);
    }

    for irem in 0..(IP - 3) {
        for d in 0..dim {
            let mut acc = 0.0;
            for r in 0..N_EXT {
                acc += D_COEFF[irem][r] * kext_flat[r * dim + d];
            }
            f_cache[(3 + irem) * dim + d] = hseg * acc;
        }
    }
    Ok(())
}

fn dop853_eval_dense(y_old: &[f64], f_cache: &[f64], dim: usize, x: f64, out: &mut [f64]) {
    for d in 0..dim {
        out[d] = 0.0;
    }

    for i in (0..IP).rev() {
        let base = i * dim;
        for d in 0..dim {
            out[d] += f_cache[base + d];
        }
        if (IP - 1 - i) % 2 == 0 {
            for v in out.iter_mut().take(dim) {
                *v *= x;
            }
        } else {
            let one_minus_x = 1.0 - x;
            for v in out.iter_mut().take(dim) {
                *v *= one_minus_x;
            }
        }
    }

    for d in 0..dim {
        out[d] += y_old[d];
    }
}

fn dop853_eval_dense_deriv(
    f_cache: &[f64],
    dim: usize,
    x: f64,
    hseg: f64,
    out: &mut [f64],
    val_buf: &mut [f64],
) {
    for d in 0..dim {
        out[d] = 0.0;
        val_buf[d] = 0.0;
    }

    for i in (0..IP).rev() {
        let base = i * dim;
        for d in 0..dim {
            val_buf[d] += f_cache[base + d];
        }
        if (IP - 1 - i) % 2 == 0 {
            for d in 0..dim {
                out[d] = val_buf[d] + x * out[d];
                val_buf[d] *= x;
            }
        } else {
            let one_minus_x = 1.0 - x;
            for d in 0..dim {
                out[d] = -val_buf[d] + one_minus_x * out[d];
                val_buf[d] *= one_minus_x;
            }
        }
    }

    for d in 0..dim {
        out[d] /= hseg;
    }
}

fn dop853_refine_in_step(
    rhs: &mut RhsCallback<'_>,
    event_fn: &mut EventFn<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    h: f64,
    k_segment: &[f64],
    dim: usize,
    _direction: i32,
    xtol: f64,
    _gtol: f64,
    kext_flat: &mut [f64],
    y_stage: &mut [f64],
    y_buf: &mut [f64],
    f_cache: &mut [f64],
) -> LeibnizResult<f64> {
    dop853_build_dense_cache(
        rhs, t0, y0, f0, y1, f1, h, k_segment, dim, kext_flat, y_stage, f_cache,
    )?;

    let alpha_tol = xtol / h.abs().max(f64::EPSILON);
    let alpha = crate::rootfinding::brent_try(
        &mut |x| {
            dop853_eval_dense(y0, f_cache, dim, x, y_buf);
            event_fn.eval(t0 + x * h, y_buf)
        },
        0.0,
        1.0,
        alpha_tol,
        128,
    )?
    .unwrap_or(1.0);

    dop853_eval_dense(y0, f_cache, dim, alpha, y_buf);
    Ok(t0 + alpha * h)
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

    let mut k_flat = vec![0.0; S1 * dim];
    let mut y_stage = vec![0.0; dim];
    let mut y_high_buf = vec![0.0; dim];
    let mut err5_buf = vec![0.0; dim];
    let mut err3_buf = vec![0.0; dim];
    let mut err_vec_buf = vec![0.0; dim];
    let mut scale_buf = vec![0.0; dim];

    if let Some(event_cb) = event_fn.as_deref_mut() {
        let mut t = t0;
        let mut y = y0.to_vec();

        rhs(t, &y, &mut k_flat[..dim])?;
        #[cfg(debug_assertions)]
        ensure_finite_vec(&k_flat[..dim], "DOP853 produced a non-finite derivative")?;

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

        let mut kext_flat = vec![0.0; N_EXT * dim];
        let mut y_hit_buf = vec![0.0; dim];
        let mut f_hit_buf = vec![0.0; dim];
        let mut f_cache = vec![0.0; IP * dim];

        while t < tf {
            if accepted + rejected >= max_steps {
                return Err(LeibnizError::Runtime(
                    "DOP853 reached max_steps before endpoint".into(),
                ));
            }

            h = clamp_step(h, max_step, min_step);
            h = adjust_step_to_endpoint(t, h, tf);
            ensure_positive_finite_step(h, "DOP853 produced a non-positive step size")?;

            dop853_step(
                rhs,
                t,
                &y,
                h,
                &mut k_flat,
                &mut y_stage,
                &mut y_high_buf,
                &mut err5_buf,
                &mut err3_buf,
                &mut err_vec_buf,
            )?;
            #[cfg(debug_assertions)]
            {
                ensure_finite_vec(&y_high_buf, "DOP853 produced a non-finite trial state")?;
                ensure_finite_vec(&err5_buf, "DOP853 produced a non-finite error estimate")?;
                ensure_finite_vec(&err3_buf, "DOP853 produced a non-finite error estimate")?;
            }

            for i in 0..dim {
                scale_buf[i] = atol + rtol * y[i].abs().max(y_high_buf[i].abs());
            }
            let err_norm = dop853_error_norm(h, &err5_buf, &err3_buf, &scale_buf);
            ensure_finite_scalar(err_norm, "DOP853 produced a non-finite error norm")?;

            if err_norm <= 1.0 {
                let t_new = t + h;
                ensure_forward_progress(
                    t,
                    t_new,
                    "DOP853 step underflow: integrator made no forward progress",
                )?;

                let g_new = event_cb.eval(t_new, &y_high_buf)?;
                accepted += 1;

                if event_crossed(g_prev, g_new, direction) {
                    let f_curr_slice =
                        &derivatives_flat[derivatives_flat.len() - dim..derivatives_flat.len()];
                    let t_hit = dop853_refine_in_step(
                        rhs,
                        event_cb,
                        t,
                        &y,
                        f_curr_slice,
                        &y_high_buf,
                        &k_flat[S * dim..S1 * dim],
                        h,
                        &k_flat[..S1 * dim],
                        dim,
                        direction,
                        xtol,
                        gtol,
                        &mut kext_flat,
                        &mut y_stage,
                        &mut y_hit_buf,
                        &mut f_cache,
                    )?;
                    #[cfg(debug_assertions)]
                    ensure_finite_vec(
                        &y_hit_buf,
                        "DOP853 event refinement produced a non-finite state",
                    )?;

                    rhs(t_hit, &y_hit_buf, &mut f_hit_buf)?;
                    #[cfg(debug_assertions)]
                    ensure_finite_vec(
                        &f_hit_buf,
                        "DOP853 event refinement produced a non-finite derivative",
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
                derivatives_flat.extend_from_slice(&k_flat[S * dim..S1 * dim]);

                y.copy_from_slice(&y_high_buf);
                k_flat.copy_within(S * dim..S1 * dim, 0);
                t = t_new;
                g_prev = g_new;
                h *= pi_accept_factor(err_norm, err_prev, 8.0);
                err_prev = err_norm;
            } else {
                rejected += 1;
                let h_new = clamp_step(h * pi_reject_factor(err_norm, 8.0), max_step, min_step);
                if h_new <= min_step && err_norm > 1.0 {
                    return Err(LeibnizError::Runtime(
                        "DOP853 step underflow while trying to satisfy tolerances".into(),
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
    let mut f_cache = vec![0.0; IP * dim];
    let mut kext_flat = vec![0.0; N_EXT * dim];
    let mut val_buf = vec![0.0; dim];

    states_flat[..dim].copy_from_slice(&y);
    rhs(t, &y, &mut derivatives_flat[..dim])?;
    let mut eval_idx = 1usize;

    let mut h = compute_initial_step(&y, &k_flat[..dim], rtol, atol, min_step, max_step);
    let mut err_prev = -1.0;
    let mut accepted = 0usize;
    let mut rejected = 0usize;

    while t < tf {
        if accepted + rejected >= max_steps {
            return Err(LeibnizError::Runtime(
                "DOP853 reached max_steps before endpoint".into(),
            ));
        }

        h = clamp_step(h, max_step, min_step);
        h = adjust_step_to_endpoint(t, h, tf);
        ensure_positive_finite_step(h, "DOP853 produced a non-positive step size")?;

        dop853_step(
            rhs,
            t,
            &y,
            h,
            &mut k_flat,
            &mut y_stage,
            &mut y_high_buf,
            &mut err5_buf,
            &mut err3_buf,
            &mut err_vec_buf,
        )?;
        #[cfg(debug_assertions)]
        {
            ensure_finite_vec(&y_high_buf, "DOP853 produced a non-finite trial state")?;
            ensure_finite_vec(&err5_buf, "DOP853 produced a non-finite error estimate")?;
            ensure_finite_vec(&err3_buf, "DOP853 produced a non-finite error estimate")?;
        }

        for i in 0..dim {
            scale_buf[i] = atol + rtol * y[i].abs().max(y_high_buf[i].abs());
        }
        let err_norm = dop853_error_norm(h, &err5_buf, &err3_buf, &scale_buf);
        ensure_finite_scalar(err_norm, "DOP853 produced a non-finite error norm")?;

        if err_norm <= 1.0 {
            let t_new = t + h;
            ensure_forward_progress(
                t,
                t_new,
                "DOP853 step underflow: integrator made no forward progress",
            )?;

            if let Some(ts_internal) = ts_internal.as_mut() {
                ts_internal.push(t_new);
            }
            if let Some(ys_internal) = ys_internal.as_mut() {
                ys_internal.extend_from_slice(&y_high_buf);
            }

            if eval_idx < t_eval.len() && t_eval[eval_idx] <= t_new {
                dop853_build_dense_cache(
                    rhs,
                    t,
                    &y,
                    &k_flat[..dim],
                    &y_high_buf,
                    &k_flat[S * dim..S1 * dim],
                    h,
                    &k_flat[..S1 * dim],
                    dim,
                    &mut kext_flat,
                    &mut y_stage,
                    &mut f_cache,
                )?;

                while eval_idx < t_eval.len() && t_eval[eval_idx] <= t_new {
                    let t_q = t_eval[eval_idx];
                    let x = if h == 0.0 { 0.0 } else { (t_q - t) / h };
                    let out_off = eval_idx * dim;
                    dop853_eval_dense(
                        &y,
                        &f_cache,
                        dim,
                        x,
                        &mut states_flat[out_off..out_off + dim],
                    );
                    ensure_finite_vec(
                        &states_flat[out_off..out_off + dim],
                        "DOP853 dense output produced a non-finite state",
                    )?;
                    dop853_eval_dense_deriv(
                        &f_cache,
                        dim,
                        x,
                        h,
                        &mut derivatives_flat[out_off..out_off + dim],
                        &mut val_buf,
                    );
                    ensure_finite_vec(
                        &derivatives_flat[out_off..out_off + dim],
                        "DOP853 dense output produced a non-finite derivative",
                    )?;
                    eval_idx += 1;
                }
            }

            y.copy_from_slice(&y_high_buf);
            k_flat.copy_within(S * dim..S1 * dim, 0);
            t = t_new;
            accepted += 1;
            h *= pi_accept_factor(err_norm, err_prev, 8.0);
            err_prev = err_norm;
        } else {
            rejected += 1;
            let h_new = clamp_step(h * pi_reject_factor(err_norm, 8.0), max_step, min_step);
            if h_new <= min_step && err_norm > 1.0 {
                return Err(LeibnizError::Runtime(
                    "DOP853 step underflow while trying to satisfy tolerances".into(),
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
