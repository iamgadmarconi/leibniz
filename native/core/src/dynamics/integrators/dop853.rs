use super::{
    EventFn, IntegrationResult, IntegratorDescriptor, IntegratorInput, IntegratorMethod,
    RhsCallback,
    coefficients::dop853 as dop853_coeff,
    common::compute_stages_sparse,
    utils::{
        adjust_step_to_endpoint, clamp_step, compute_initial_step, ensure_finite_scalar,
        ensure_finite_vec, ensure_forward_progress, ensure_positive_finite_step, pi_accept_factor,
        pi_reject_factor,
    },
    validate_steps, validate_tol,
};
use crate::{
    runtime::errors::{LeibnizError, LeibnizResult},
    dynamics::events::{event_crossed, event_satisfied},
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
    input: &IntegratorInput<'_>,
    rhs: &mut RhsCallback<'_>,
    event_fn: Option<&mut EventFn<'_>>,
) -> LeibnizResult<IntegrationResult> {
    let config = input.config;
    validate_tol(config.rtol, config.atol)?;
    validate_steps(config.max_step, config.min_step, config.max_steps)?;
    integrate_dop853(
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
static C_MAIN: [f64; S] = dop853_coeff::c_main();
static B_HIGH: [f64; S] = dop853_coeff::b_high();
static E5: [f64; S1] = dop853_coeff::e5();
static E3: [f64; S1] = dop853_coeff::e3();
static D_COEFF: [[f64; N_EXT]; IP - 3] = dop853_coeff::d();
static MAIN_STAGE_ROW_TERMS: [&[(usize, f64)]; S] = [
    &[],
    &[(0, A_MAIN[1][0])],
    &[(0, A_MAIN[2][0]), (1, A_MAIN[2][1])],
    &[(0, A_MAIN[3][0]), (2, A_MAIN[3][2])],
    &[(0, A_MAIN[4][0]), (2, A_MAIN[4][2]), (3, A_MAIN[4][3])],
    &[(0, A_MAIN[5][0]), (3, A_MAIN[5][3]), (4, A_MAIN[5][4])],
    &[
        (0, A_MAIN[6][0]),
        (3, A_MAIN[6][3]),
        (4, A_MAIN[6][4]),
        (5, A_MAIN[6][5]),
    ],
    &[
        (0, A_MAIN[7][0]),
        (3, A_MAIN[7][3]),
        (4, A_MAIN[7][4]),
        (5, A_MAIN[7][5]),
        (6, A_MAIN[7][6]),
    ],
    &[
        (0, A_MAIN[8][0]),
        (3, A_MAIN[8][3]),
        (4, A_MAIN[8][4]),
        (5, A_MAIN[8][5]),
        (6, A_MAIN[8][6]),
        (7, A_MAIN[8][7]),
    ],
    &[
        (0, A_MAIN[9][0]),
        (3, A_MAIN[9][3]),
        (4, A_MAIN[9][4]),
        (5, A_MAIN[9][5]),
        (6, A_MAIN[9][6]),
        (7, A_MAIN[9][7]),
        (8, A_MAIN[9][8]),
    ],
    &[
        (0, A_MAIN[10][0]),
        (3, A_MAIN[10][3]),
        (4, A_MAIN[10][4]),
        (5, A_MAIN[10][5]),
        (6, A_MAIN[10][6]),
        (7, A_MAIN[10][7]),
        (8, A_MAIN[10][8]),
        (9, A_MAIN[10][9]),
    ],
    &[
        (0, A_MAIN[11][0]),
        (3, A_MAIN[11][3]),
        (4, A_MAIN[11][4]),
        (5, A_MAIN[11][5]),
        (6, A_MAIN[11][6]),
        (7, A_MAIN[11][7]),
        (8, A_MAIN[11][8]),
        (9, A_MAIN[11][9]),
        (10, A_MAIN[11][10]),
    ],
];
static OUTPUT_TERMS: &[(usize, f64, f64, f64)] = &[
    (0, B_HIGH[0], E5[0], E3[0]),
    (5, B_HIGH[5], E5[5], E3[5]),
    (6, B_HIGH[6], E5[6], E3[6]),
    (7, B_HIGH[7], E5[7], E3[7]),
    (8, B_HIGH[8], E5[8], E3[8]),
    (9, B_HIGH[9], E5[9], E3[9]),
    (10, B_HIGH[10], E5[10], E3[10]),
    (11, B_HIGH[11], E5[11], E3[11]),
];
static DENSE_STAGE_ROWS: [&[(usize, f64)]; N_EXT - S1] = [
    &[
        (0, A_FULL[13][0]),
        (6, A_FULL[13][6]),
        (7, A_FULL[13][7]),
        (8, A_FULL[13][8]),
        (9, A_FULL[13][9]),
        (10, A_FULL[13][10]),
        (11, A_FULL[13][11]),
        (12, A_FULL[13][12]),
    ],
    &[
        (0, A_FULL[14][0]),
        (5, A_FULL[14][5]),
        (6, A_FULL[14][6]),
        (7, A_FULL[14][7]),
        (10, A_FULL[14][10]),
        (11, A_FULL[14][11]),
        (12, A_FULL[14][12]),
        (13, A_FULL[14][13]),
    ],
    &[
        (0, A_FULL[15][0]),
        (5, A_FULL[15][5]),
        (6, A_FULL[15][6]),
        (7, A_FULL[15][7]),
        (8, A_FULL[15][8]),
        (12, A_FULL[15][12]),
        (13, A_FULL[15][13]),
        (14, A_FULL[15][14]),
    ],
];
static DENSE_CACHE_TERMS: &[(usize, f64, f64, f64, f64)] = &[
    (
        0,
        D_COEFF[0][0],
        D_COEFF[1][0],
        D_COEFF[2][0],
        D_COEFF[3][0],
    ),
    (
        5,
        D_COEFF[0][5],
        D_COEFF[1][5],
        D_COEFF[2][5],
        D_COEFF[3][5],
    ),
    (
        6,
        D_COEFF[0][6],
        D_COEFF[1][6],
        D_COEFF[2][6],
        D_COEFF[3][6],
    ),
    (
        7,
        D_COEFF[0][7],
        D_COEFF[1][7],
        D_COEFF[2][7],
        D_COEFF[3][7],
    ),
    (
        8,
        D_COEFF[0][8],
        D_COEFF[1][8],
        D_COEFF[2][8],
        D_COEFF[3][8],
    ),
    (
        9,
        D_COEFF[0][9],
        D_COEFF[1][9],
        D_COEFF[2][9],
        D_COEFF[3][9],
    ),
    (
        10,
        D_COEFF[0][10],
        D_COEFF[1][10],
        D_COEFF[2][10],
        D_COEFF[3][10],
    ),
    (
        11,
        D_COEFF[0][11],
        D_COEFF[1][11],
        D_COEFF[2][11],
        D_COEFF[3][11],
    ),
    (
        12,
        D_COEFF[0][12],
        D_COEFF[1][12],
        D_COEFF[2][12],
        D_COEFF[3][12],
    ),
    (
        13,
        D_COEFF[0][13],
        D_COEFF[1][13],
        D_COEFF[2][13],
        D_COEFF[3][13],
    ),
    (
        14,
        D_COEFF[0][14],
        D_COEFF[1][14],
        D_COEFF[2][14],
        D_COEFF[3][14],
    ),
    (
        15,
        D_COEFF[0][15],
        D_COEFF[1][15],
        D_COEFF[2][15],
        D_COEFF[3][15],
    ),
];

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
) -> LeibnizResult<()> {
    let dim = y.len();

    // Stages 1..S via shared sparse-accumulation helper.
    // MAIN_STAGE_ROW_TERMS[0] is empty (stage 0 = initial eval), so we pass
    // &MAIN_STAGE_ROW_TERMS[1..] which maps index 0 -> stage 1, etc.
    compute_stages_sparse(
        rhs,
        t,
        y,
        h,
        &C_MAIN,
        &MAIN_STAGE_ROW_TERMS[1..],
        k_flat,
        y_stage,
    )?;

    // Output accumulation: fused y_high + err5 + err3.  Kept inline because
    // it merges three accumulators per k-value — see common.rs header for rationale.
    y_high.copy_from_slice(y);
    err5.fill(0.0);
    err3.fill(0.0);
    for &(j, bj, e5j, e3j) in OUTPUT_TERMS {
        let hb = h * bj;
        let c5 = h * e5j;
        let c3 = h * e3j;
        let k_off = j * dim;
        for d in 0..dim {
            let k_val = k_flat[k_off + d];
            y_high[d] += hb * k_val;
            err5[d] += c5 * k_val;
            err3[d] += c3 * k_val;
        }
    }

    rhs(t + h, y_high, &mut k_flat[S * dim..S1 * dim])?;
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

    for (dense_row_idx, row_terms) in DENSE_STAGE_ROWS.iter().enumerate() {
        let srow = S1 + dense_row_idx;
        for d in 0..dim {
            let mut acc = 0.0;
            for &(r, coeff) in *row_terms {
                acc += coeff * kext_flat[r * dim + d];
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
        f_cache[d] = delta;
        f_cache[dim + d] = hseg * f_old[d] - delta;
        f_cache[2 * dim + d] = 2.0 * delta - hseg * (f_new[d] + f_old[d]);

        let mut rem0 = 0.0;
        let mut rem1 = 0.0;
        let mut rem2 = 0.0;
        let mut rem3 = 0.0;
        for &(r, d0, d1, d2, d3) in DENSE_CACHE_TERMS {
            let k_val = kext_flat[r * dim + d];
            rem0 += d0 * k_val;
            rem1 += d1 * k_val;
            rem2 += d2 * k_val;
            rem3 += d3 * k_val;
        }
        f_cache[3 * dim + d] = hseg * rem0;
        f_cache[4 * dim + d] = hseg * rem1;
        f_cache[5 * dim + d] = hseg * rem2;
        f_cache[6 * dim + d] = hseg * rem3;
    }
    Ok(())
}

fn dop853_eval_dense(y_old: &[f64], f_cache: &[f64], dim: usize, x: f64, out: &mut [f64]) {
    let one_minus_x = 1.0 - x;
    for d in 0..dim {
        out[d] = 0.0;
    }

    for i in (0..IP).rev() {
        let base = i * dim;
        if (IP - 1 - i).is_multiple_of(2) {
            for d in 0..dim {
                out[d] = (out[d] + f_cache[base + d]) * x;
            }
        } else {
            for d in 0..dim {
                out[d] = (out[d] + f_cache[base + d]) * one_minus_x;
            }
        }
    }

    for d in 0..dim {
        out[d] += y_old[d];
    }
}

fn dop853_eval_dense_pair(
    y_old: &[f64],
    f_cache: &[f64],
    dim: usize,
    x: f64,
    hseg: f64,
    state_out: &mut [f64],
    deriv_out: &mut [f64],
) {
    let one_minus_x = 1.0 - x;
    for d in 0..dim {
        state_out[d] = 0.0;
        deriv_out[d] = 0.0;
    }

    for i in (0..IP).rev() {
        let base = i * dim;
        if (IP - 1 - i).is_multiple_of(2) {
            for d in 0..dim {
                let value = state_out[d] + f_cache[base + d];
                deriv_out[d] = value + x * deriv_out[d];
                state_out[d] = x * value;
            }
        } else {
            for d in 0..dim {
                let value = state_out[d] + f_cache[base + d];
                deriv_out[d] = -value + one_minus_x * deriv_out[d];
                state_out[d] = one_minus_x * value;
            }
        }
    }

    for d in 0..dim {
        state_out[d] += y_old[d];
        deriv_out[d] /= hseg;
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
    let alpha = crate::math::numerics::rootfinding::brent_try(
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

fn dop853_error_norm(
    y: &[f64],
    y_trial: &[f64],
    h: f64,
    err5: &[f64],
    err3: &[f64],
    rtol: f64,
    atol: f64,
) -> f64 {
    let mut err5_norm_2 = 0.0;
    let mut err3_norm_2 = 0.0;
    for i in 0..err5.len() {
        let scale = atol + rtol * y[i].abs().max(y_trial[i].abs());
        let e5 = err5[i] / scale;
        let e3 = err3[i] / scale;
        err5_norm_2 += e5 * e5;
        err3_norm_2 += e3 * e3;
    }
    if err5_norm_2 == 0.0 && err3_norm_2 == 0.0 {
        0.0
    } else {
        let denom = err5_norm_2 + 0.01 * err3_norm_2;
        h.abs() * err5_norm_2 / (denom * err5.len() as f64).sqrt()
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
    event_fn: Option<&mut EventFn<'_>>,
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

    if let Some(event_cb) = event_fn {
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
        let mut h = compute_initial_step(
            rhs,
            t,
            &y,
            &k_flat[..dim],
            8,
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
            )?;
            #[cfg(debug_assertions)]
            {
                ensure_finite_vec(&y_high_buf, "DOP853 produced a non-finite trial state")?;
                ensure_finite_vec(&err5_buf, "DOP853 produced a non-finite error estimate")?;
                ensure_finite_vec(&err3_buf, "DOP853 produced a non-finite error estimate")?;
            }

            let err_norm = dop853_error_norm(&y, &y_high_buf, h, &err5_buf, &err3_buf, rtol, atol);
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
    let mut f_cache = vec![0.0; IP * dim];
    let mut kext_flat = vec![0.0; N_EXT * dim];

    states_flat[..dim].copy_from_slice(&y);
    derivatives_flat[..dim].copy_from_slice(&k_flat[..dim]);
    let mut eval_idx = 1usize;

    let mut h = compute_initial_step(
        rhs,
        t,
        &y,
        &k_flat[..dim],
        8,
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
        )?;
        #[cfg(debug_assertions)]
        {
            ensure_finite_vec(&y_high_buf, "DOP853 produced a non-finite trial state")?;
            ensure_finite_vec(&err5_buf, "DOP853 produced a non-finite error estimate")?;
            ensure_finite_vec(&err3_buf, "DOP853 produced a non-finite error estimate")?;
        }

        let err_norm = dop853_error_norm(&y, &y_high_buf, h, &err5_buf, &err3_buf, rtol, atol);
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
                    dop853_eval_dense_pair(
                        &y,
                        &f_cache,
                        dim,
                        x,
                        h,
                        &mut states_flat[out_off..out_off + dim],
                        &mut derivatives_flat[out_off..out_off + dim],
                    );
                    ensure_finite_vec(
                        &states_flat[out_off..out_off + dim],
                        "DOP853 dense output produced a non-finite state",
                    )?;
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
        event_edge: None,
        event_value: None,
    })
}

#[cfg(test)]
mod tests {
    use super::{IP, dop853_eval_dense, dop853_eval_dense_pair};

    #[test]
    fn dense_pair_matches_separate_state_evaluation() {
        let dim = 3usize;
        let y_old = [1.0, -2.0, 0.5];
        let mut f_cache = vec![0.0; IP * dim];
        for i in 0..IP {
            for d in 0..dim {
                f_cache[i * dim + d] = (i as f64 + 1.0) * (d as f64 + 0.25);
            }
        }

        let mut state_only = vec![0.0; dim];
        let mut state_pair = vec![0.0; dim];
        let mut deriv_pair = vec![0.0; dim];

        dop853_eval_dense(&y_old, &f_cache, dim, 0.37, &mut state_only);
        dop853_eval_dense_pair(
            &y_old,
            &f_cache,
            dim,
            0.37,
            0.25,
            &mut state_pair,
            &mut deriv_pair,
        );

        for i in 0..dim {
            assert!((state_only[i] - state_pair[i]).abs() < 1.0e-12);
            assert!(deriv_pair[i].is_finite());
        }
    }
}
