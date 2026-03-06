use std::sync::LazyLock;

use pyo3::PyResult;
use pyo3::exceptions::PyRuntimeError;

use crate::coefficients::dop853 as dop853_coeff;
use crate::utils::{
    adjust_step_to_endpoint, bisection_update, bracket_converged, clamp_step, compute_initial_step,
    crossed_direction, ensure_finite_scalar, ensure_finite_vec, ensure_forward_progress,
    ensure_positive_finite_step, event_crossed, event_satisfied, pi_accept_factor,
    pi_reject_factor,
};

use super::{EventCallback, IntegrationResult, RhsCallback};

const S: usize = dop853_coeff::N_STAGES; // 12
const S1: usize = S + 1; // 13
const N_EXT: usize = dop853_coeff::N_STAGES_EXTENDED; // 16
const IP: usize = dop853_coeff::INTERPOLATOR_POWER; // 7

static A_FULL: LazyLock<[[f64; N_EXT]; N_EXT]> = LazyLock::new(dop853_coeff::a_full);
static A_MAIN: LazyLock<[[f64; S]; S]> = LazyLock::new(dop853_coeff::a_main);
static C_FULL: LazyLock<[f64; N_EXT]> = LazyLock::new(dop853_coeff::c_full);
static C_MAIN: LazyLock<[f64; S]> = LazyLock::new(dop853_coeff::c_main);
static B_HIGH: LazyLock<[f64; S]> = LazyLock::new(dop853_coeff::b_high);
static E5: LazyLock<[f64; S1]> = LazyLock::new(dop853_coeff::e5);
static E3: LazyLock<[f64; S1]> = LazyLock::new(dop853_coeff::e3);
static D_COEFF: LazyLock<[[f64; N_EXT]; IP - 3]> = LazyLock::new(dop853_coeff::d);

/// One DOP853 trial step.  k_flat[0..dim] must already contain k[0].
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
) -> PyResult<()> {
    let dim = y.len();
    let a = &*A_MAIN;
    let c = &*C_MAIN;
    let b_high = &*B_HIGH;
    let e5 = &*E5;
    let e3 = &*E3;

    for i in 1..S {
        y_stage.copy_from_slice(y);
        for j in 0..i {
            let aij = a[i][j];
            if aij != 0.0 {
                let k_off = j * dim;
                for d in 0..dim {
                    y_stage[d] += h * aij * k_flat[k_off + d];
                }
            }
        }
        rhs(t + c[i] * h, y_stage, &mut k_flat[i * dim..(i + 1) * dim])?;
    }

    y_high.copy_from_slice(y);
    for j in 0..S {
        let bj = b_high[j];
        if bj != 0.0 {
            let k_off = j * dim;
            for d in 0..dim {
                y_high[d] += h * bj * k_flat[k_off + d];
            }
        }
    }

    rhs(t + h, y_high, &mut k_flat[S * dim..S1 * dim])?;

    for d in 0..dim {
        err5[d] = 0.0;
        err3[d] = 0.0;
    }
    for j in 0..S1 {
        let c5 = e5[j];
        let c3 = e3[j];
        let k_off = j * dim;
        if c5 != 0.0 {
            for d in 0..dim {
                err5[d] += c5 * k_flat[k_off + d];
            }
        }
        if c3 != 0.0 {
            for d in 0..dim {
                err3[d] += c3 * k_flat[k_off + d];
            }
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
) -> PyResult<Vec<Vec<f64>>> {
    let a_full = &*A_FULL;
    let c_full = &*C_FULL;
    let d_coeff = &*D_COEFF;

    kext_flat[..S1 * dim].copy_from_slice(&k_segment[..S1 * dim]);

    for srow in S1..N_EXT {
        for d in 0..dim {
            let mut acc = 0.0;
            for r in 0..srow {
                let a = a_full[srow][r];
                if a != 0.0 {
                    acc += a * kext_flat[r * dim + d];
                }
            }
            y_stage[d] = y_old[d] + hseg * acc;
        }
        let t_stage = t_old + c_full[srow] * hseg;
        rhs(t_stage, y_stage, &mut kext_flat[srow * dim..(srow + 1) * dim])?;
    }

    let mut f_cache = vec![vec![0.0; dim]; IP];
    for d in 0..dim {
        let delta = y_new[d] - y_old[d];
        f_cache[0][d] = delta;
        f_cache[1][d] = hseg * f_old[d] - delta;
        f_cache[2][d] = 2.0 * delta - hseg * (f_new[d] + f_old[d]);
    }

    for irem in 0..(IP - 3) {
        for d in 0..dim {
            let mut acc = 0.0;
            for r in 0..N_EXT {
                let coeff = d_coeff[irem][r];
                if coeff != 0.0 {
                    acc += coeff * kext_flat[r * dim + d];
                }
            }
            f_cache[3 + irem][d] = hseg * acc;
        }
    }
    Ok(f_cache)
}

fn dop853_eval_dense(y_old: &[f64], f_cache: &[Vec<f64>], x: f64, out: &mut [f64]) {
    let dim = y_old.len();
    for d in 0..dim {
        out[d] = 0.0;
    }

    for i in (0..IP).rev() {
        for d in 0..dim {
            out[d] += f_cache[i][d];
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

/// Analytic derivative of the DOP853 dense output polynomial w.r.t. time.
///
/// Uses forward-mode AD (dual numbers) through the same Horner scheme as
/// `dop853_eval_dense`, tracking both value and d(value)/dx via the
/// product rule at each multiplication.
fn dop853_eval_dense_deriv(
    f_cache: &[Vec<f64>],
    x: f64,
    hseg: f64,
    out: &mut [f64],
    val_buf: &mut [f64],
) {
    let dim = out.len();
    for d in 0..dim {
        out[d] = 0.0;
        val_buf[d] = 0.0;
    }

    for i in (0..IP).rev() {
        for d in 0..dim {
            val_buf[d] += f_cache[i][d];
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
    event_fn: &mut EventCallback<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    h: f64,
    k_segment: &[f64],
    dim: usize,
    direction: i32,
    xtol: f64,
    gtol: f64,
    kext_flat: &mut [f64],
    y_stage: &mut [f64],
    y_buf: &mut [f64],
) -> PyResult<f64> {
    let f_cache = dop853_build_dense_cache(
        rhs, t0, y0, f0, y1, f1, h, k_segment, dim, kext_flat, y_stage,
    )?;

    let mut a = 0.0;
    let mut b = 1.0;
    let mut g_left = event_fn(t0, y0)?;

    for _ in 0..128 {
        let mid = 0.5 * (a + b);
        dop853_eval_dense(y0, &f_cache, mid, y_buf);
        let g_mid = event_fn(t0 + mid * h, y_buf)?;
        if g_mid.abs() <= gtol {
            return Ok(t0 + mid * h);
        }

        let crossed = crossed_direction(g_left, g_mid, direction);
        (a, b, g_left) = bisection_update(a, b, g_left, mid, g_mid, crossed);
        if bracket_converged(a, b, h, xtol) {
            break;
        }
    }

    let x_hit = b;
    dop853_eval_dense(y0, &f_cache, x_hit, y_buf);
    Ok(t0 + x_hit * h)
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

        let mut g_prev = event_cb(t, &y)?;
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
                    internal_times: ts.clone(),
                    internal_states_flat: states_flat.clone(),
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

        while t < tf {
            if accepted + rejected >= max_steps {
                return Err(PyRuntimeError::new_err(
                    "DOP853 reached max_steps before endpoint",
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

                let g_new = event_cb(t_new, &y_high_buf)?;
                accepted += 1;

                if event_crossed(g_prev, g_new, direction) {
                    let f_curr_slice = &derivatives_flat
                        [derivatives_flat.len() - dim..derivatives_flat.len()];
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
                            internal_times: ts.clone(),
                            internal_states_flat: states_flat.clone(),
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
                let h_new =
                    clamp_step(h * pi_reject_factor(err_norm, 8.0), max_step, min_step);
                if h_new <= min_step && err_norm > 1.0 {
                    return Err(PyRuntimeError::new_err(
                        "DOP853 step underflow while trying to satisfy tolerances",
                    ));
                }
                h = h_new;
            }
        }

        return Ok(IntegrationResult {
            dim,
            internal_times: ts.clone(),
            internal_states_flat: states_flat.clone(),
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

    // ---- non-event path ----
    let mut t = t0;
    let mut y = y0.to_vec();

    rhs(t, &y, &mut k_flat[..dim])?;

    let mut ts_internal = vec![t];
    let mut ys_flat = Vec::with_capacity(dim * 64);
    let mut dys_flat = Vec::with_capacity(dim * 64);
    ys_flat.extend_from_slice(&y);
    dys_flat.extend_from_slice(&k_flat[..dim]);

    let mut k_store: Vec<f64> = Vec::with_capacity(S1 * dim * 64);

    let mut h = compute_initial_step(&y, &k_flat[..dim], rtol, atol, min_step, max_step);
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

            ts_internal.push(t_new);
            ys_flat.extend_from_slice(&y_high_buf);
            dys_flat.extend_from_slice(&k_flat[S * dim..S1 * dim]);
            k_store.extend_from_slice(&k_flat[..S1 * dim]);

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
                return Err(PyRuntimeError::new_err(
                    "DOP853 step underflow while trying to satisfy tolerances",
                ));
            }
            h = h_new;
        }
    }

    // Dense output
    let n_nodes = ts_internal.len();
    let mut states_flat = vec![0.0; t_eval.len() * dim];
    let mut derivatives_flat = vec![0.0; t_eval.len() * dim];
    let mut seg_idx = 0usize;
    let mut last_j: Option<usize> = None;
    let mut f_cache: Vec<Vec<f64>> = vec![vec![0.0; dim]; IP];
    let mut kext_flat = vec![0.0; N_EXT * dim];
    let mut val_buf = vec![0.0; dim];

    for (idx, &t_q) in t_eval.iter().enumerate() {
        while seg_idx + 1 < n_nodes && ts_internal[seg_idx + 1] <= t_q {
            seg_idx += 1;
        }
        let j = seg_idx.min(n_nodes.saturating_sub(2));
        let t_left = ts_internal[j];
        let t_right = ts_internal[j + 1];
        let hseg = t_right - t_left;
        if hseg == 0.0 {
            let y_old = &ys_flat[j * dim..(j + 1) * dim];
            let out_off = idx * dim;
            states_flat[out_off..out_off + dim].copy_from_slice(y_old);
            let dy_old = &dys_flat[j * dim..(j + 1) * dim];
            derivatives_flat[out_off..out_off + dim].copy_from_slice(dy_old);
            continue;
        }
        let x = (t_q - t_left) / hseg;

        if last_j != Some(j) {
            let k_seg = &k_store[j * S1 * dim..(j + 1) * S1 * dim];
            let y_old = &ys_flat[j * dim..(j + 1) * dim];
            let f_old = &dys_flat[j * dim..(j + 1) * dim];
            let y_new = &ys_flat[(j + 1) * dim..(j + 2) * dim];
            let f_new = &dys_flat[(j + 1) * dim..(j + 2) * dim];
            f_cache = dop853_build_dense_cache(
                rhs,
                t_left,
                y_old,
                f_old,
                y_new,
                f_new,
                hseg,
                k_seg,
                dim,
                &mut kext_flat,
                &mut y_stage,
            )?;
            last_j = Some(j);
        }

        let y_old = &ys_flat[j * dim..(j + 1) * dim];
        let out_off = idx * dim;
        dop853_eval_dense(y_old, &f_cache, x, &mut states_flat[out_off..out_off + dim]);
        ensure_finite_vec(
            &states_flat[out_off..out_off + dim],
            "DOP853 dense output produced a non-finite state",
        )?;

        dop853_eval_dense_deriv(
            &f_cache,
            x,
            hseg,
            &mut derivatives_flat[out_off..out_off + dim],
            &mut val_buf,
        );
        ensure_finite_vec(
            &derivatives_flat[out_off..out_off + dim],
            "DOP853 dense output produced a non-finite derivative",
        )?;
    }

    Ok(IntegrationResult {
        dim,
        times: t_eval.to_vec(),
        states_flat,
        derivatives_flat,
        internal_times: ts_internal,
        internal_states_flat: ys_flat,
        accepted_steps: accepted,
        rejected_steps: rejected,
        event_hit: false,
        event_time: None,
        event_state: None,
    })
}
