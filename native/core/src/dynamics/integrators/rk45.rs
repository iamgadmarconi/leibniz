use super::{
    EventFn, IntegrationResult, IntegratorDescriptor, IntegratorInput, IntegratorMethod,
    RhsCallback,
    coefficients::rk45,
    common::{compute_stages_sparse, rk_error_norm},
    utils::{
        adjust_step_to_endpoint, clamp_step, compute_initial_step, ensure_finite_scalar,
        ensure_finite_vec, ensure_forward_progress, ensure_positive_finite_step, pi_accept_factor,
        pi_reject_factor,
    },
    validate_steps, validate_tol,
};
use crate::{
    dynamics::events::{event_crossed, event_satisfied},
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
    event_fn: Option<&mut EventFn<'_>>,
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

    if let Some(event_cb) = event_fn {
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
        let mut h = compute_initial_step(
            rhs,
            t,
            &y,
            &k_flat[..dim],
            5,
            rtol,
            atol,
            min_step,
            max_step,
        )?;
        let mut err_prev = -1.0;
        let mut accepted = 0usize;
        let mut rejected = 0usize;
        let mut event_hit = false;
        let mut event_time: Option<f64> = None;
        let mut event_state: Option<Vec<f64>> = None;
        let mut event_edge: Option<crate::dynamics::events::EventEdge> = None;
        let mut event_value: Option<f64> = None;

        if event_satisfied(g_prev, gtol) {
            event_hit = true;
            event_time = Some(t);
            event_state = Some(y.clone());
            event_edge = Some(crate::dynamics::events::EventEdge::AtSurface);
            event_value = Some(g_prev);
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
                    event_edge,
                    event_value,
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

            let err_norm = rk_error_norm(&y, &y_high_buf, &err_vec_buf, rtol, atol);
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

                    let g_hit = event_cb.eval(t_hit, &y_hit_buf)?;
                    let edge = if g_prev < 0.0 {
                        crate::dynamics::events::EventEdge::Rising
                    } else {
                        crate::dynamics::events::EventEdge::Falling
                    };

                    if !event_hit {
                        event_hit = true;
                        event_time = Some(t_hit);
                        event_state = Some(y_hit_buf.clone());
                        event_edge = Some(edge);
                        event_value = Some(g_hit);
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
                            event_edge,
                            event_value,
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
            event_edge,
            event_value,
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

    let mut h = compute_initial_step(
        rhs,
        t,
        &y,
        &k_flat[..dim],
        5,
        rtol,
        atol,
        min_step,
        max_step,
    )?;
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

        let err_norm = rk_error_norm(&y, &y_high_buf, &err_vec_buf, rtol, atol);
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
                    rk45_eval_dense_pair(
                        &y,
                        &q_cache,
                        x,
                        h,
                        &mut states_flat[out_off..out_off + dim],
                        &mut derivatives_flat[out_off..out_off + dim],
                    );
                    ensure_finite_vec(
                        &states_flat[out_off..out_off + dim],
                        "RK45 dense output produced a non-finite state",
                    )?;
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
        event_edge: None,
        event_value: None,
    })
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
