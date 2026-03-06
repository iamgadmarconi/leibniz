use crate::errors::{LeibnizError, LeibnizResult};

use crate::events::{
    bisection_update, bracket_converged, crossed_direction, event_crossed, event_satisfied,
};
use super::utils::{ensure_finite_vec, ensure_positive_finite_step};

use super::coefficients::{rk4, rk6, rk8};
use super::{EventFn, IntegrationResult, RhsCallback};

fn rk_step<const S: usize>(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    a: &[[f64; S]; S],
    b: &[f64; S],
    c: &[f64; S],
    k_flat: &mut [f64],
    y_stage: &mut [f64],
    y_out: &mut [f64],
) -> LeibnizResult<()> {
    let dim = y.len();
    rhs(t, y, &mut k_flat[..dim])?;

    for i in 1..S {
        y_stage.copy_from_slice(y);
        for j in 0..i {
            let ha = h * a[i][j];
            let k_off = j * dim;
            for d in 0..dim {
                y_stage[d] += ha * k_flat[k_off + d];
            }
        }
        rhs(t + c[i] * h, y_stage, &mut k_flat[i * dim..(i + 1) * dim])?;
    }

    y_out.copy_from_slice(y);
    for j in 0..S {
        let hb = h * b[j];
        let k_off = j * dim;
        for d in 0..dim {
            y_out[d] += hb * k_flat[k_off + d];
        }
    }
    Ok(())
}

fn advance_fixed_step(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    order: u8,
    k_flat: &mut [f64],
    y_stage: &mut [f64],
    y_out: &mut [f64],
) -> LeibnizResult<()> {
    match order {
        4 => rk_step::<4>(
            rhs,
            t,
            y,
            h,
            &rk4::A,
            &rk4::B,
            &rk4::C,
            k_flat,
            y_stage,
            y_out,
        ),
        6 => rk_step::<7>(
            rhs,
            t,
            y,
            h,
            &rk6::A,
            &rk6::B,
            &rk6::C,
            k_flat,
            y_stage,
            y_out,
        ),
        8 => rk_step::<13>(
            rhs,
            t,
            y,
            h,
            &rk8::A,
            &rk8::B,
            &rk8::C,
            k_flat,
            y_stage,
            y_out,
        ),
        _ => Err(LeibnizError::ValueError(
            "order must be 4, 6, or 8 for fixed RK".into(),
        )),
    }
}

fn hermite_eval_dense(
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

fn hermite_refine_in_step(
    event_fn: &mut EventFn<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    h: f64,
    direction: i32,
    xtol: f64,
    gtol: f64,
    y_buf: &mut [f64],
) -> LeibnizResult<f64> {
    let mut a = 0.0;
    let mut b = 1.0;
    let mut g_left = event_fn.eval(t0, y0)?;

    for _ in 0..128 {
        let mid = 0.5 * (a + b);
        hermite_eval_dense(y0, f0, y1, f1, mid, h, y_buf);
        let g_mid = event_fn.eval(t0 + mid * h, y_buf)?;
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
    hermite_eval_dense(y0, f0, y1, f1, x_hit, h, y_buf);
    Ok(t0 + x_hit * h)
}

pub fn integrate_fixed(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_vals: &[f64],
    order: u8,
    mut event_fn: Option<&mut EventFn<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> LeibnizResult<IntegrationResult> {
    let dim = y0.len();
    let n_pts = t_vals.len();
    let max_stages: usize = match order {
        4 => 4,
        6 => 7,
        8 => 13,
        _ => {
            return Err(LeibnizError::ValueError(
                "order must be 4, 6, or 8 for fixed RK".into(),
            ));
        }
    };

    let mut k_flat = vec![0.0; max_stages * dim];
    let mut y_stage = vec![0.0; dim];
    let mut y_out = vec![0.0; dim];
    let mut f_buf = vec![0.0; dim];

    let t0 = t_vals[0];
    rhs(t0, y0, &mut f_buf)?;

    if let Some(event_cb) = event_fn.as_deref_mut() {
        let mut times = Vec::with_capacity(n_pts);
        let mut states_flat = Vec::with_capacity(n_pts * dim);
        let mut derivatives_flat = Vec::with_capacity(n_pts * dim);

        times.push(t0);
        states_flat.extend_from_slice(y0);
        derivatives_flat.extend_from_slice(&f_buf);

        let mut y_curr = y0.to_vec();
        let mut f_prev = f_buf.clone();
        let mut g_prev = event_cb.eval(t0, &y_curr)?;

        let mut event_hit = false;
        let mut event_time: Option<f64> = None;
        let mut event_state: Option<Vec<f64>> = None;

        if event_satisfied(g_prev, gtol) {
            event_hit = true;
            event_time = Some(t0);
            event_state = Some(y_curr.clone());
            if terminal {
                return Ok(IntegrationResult {
                    dim,
                    internal_times: None,
                    internal_states_flat: None,
                    times,
                    states_flat,
                    derivatives_flat,
                    accepted_steps: 0,
                    rejected_steps: 0,
                    event_hit,
                    event_time,
                    event_state,
                });
            }
        }

        let mut y_hit_buf = vec![0.0; dim];
        let mut f_hit_buf = vec![0.0; dim];

        for idx in 0..(n_pts - 1) {
            let t_n = t_vals[idx];
            let h = t_vals[idx + 1] - t_n;
            ensure_positive_finite_step(
                h,
                "Fixed RK produced a non-positive step size from t_vals",
            )?;

            advance_fixed_step(
                rhs,
                t_n,
                &y_curr,
                h,
                order,
                &mut k_flat,
                &mut y_stage,
                &mut y_out,
            )?;
            #[cfg(debug_assertions)]
            ensure_finite_vec(&y_out, "Fixed RK produced a non-finite state")?;

            rhs(t_n + h, &y_out, &mut f_buf)?;
            #[cfg(debug_assertions)]
            ensure_finite_vec(&f_buf, "Fixed RK produced a non-finite derivative")?;

            let g_new = event_cb.eval(t_n + h, &y_out)?;

            if event_crossed(g_prev, g_new, direction) {
                let t_hit = hermite_refine_in_step(
                    event_cb,
                    t_n,
                    &y_curr,
                    &f_prev,
                    &y_out,
                    &f_buf,
                    h,
                    direction,
                    xtol,
                    gtol,
                    &mut y_hit_buf,
                )?;
                #[cfg(debug_assertions)]
                ensure_finite_vec(
                    &y_hit_buf,
                    "Fixed RK event refinement produced a non-finite state",
                )?;

                rhs(t_hit, &y_hit_buf, &mut f_hit_buf)?;
                #[cfg(debug_assertions)]
                ensure_finite_vec(
                    &f_hit_buf,
                    "Fixed RK event refinement produced a non-finite derivative",
                )?;

                if !event_hit {
                    event_hit = true;
                    event_time = Some(t_hit);
                    event_state = Some(y_hit_buf.clone());
                }

                if terminal {
                    times.push(t_hit);
                    states_flat.extend_from_slice(&y_hit_buf);
                    derivatives_flat.extend_from_slice(&f_hit_buf);
                    return Ok(IntegrationResult {
                        dim,
                        internal_times: None,
                        internal_states_flat: None,
                        times,
                        states_flat,
                        derivatives_flat,
                        accepted_steps: idx + 1,
                        rejected_steps: 0,
                        event_hit,
                        event_time,
                        event_state,
                    });
                }
            }

            times.push(t_n + h);
            states_flat.extend_from_slice(&y_out);
            derivatives_flat.extend_from_slice(&f_buf);
            y_curr.copy_from_slice(&y_out);
            f_prev.copy_from_slice(&f_buf);
            g_prev = g_new;
        }

        return Ok(IntegrationResult {
            dim,
            internal_times: None,
            internal_states_flat: None,
            times,
            states_flat,
            derivatives_flat,
            accepted_steps: n_pts - 1,
            rejected_steps: 0,
            event_hit,
            event_time,
            event_state,
        });
    }

    let mut states_flat = Vec::with_capacity(n_pts * dim);
    let mut derivatives_flat = Vec::with_capacity(n_pts * dim);
    states_flat.extend_from_slice(y0);
    derivatives_flat.extend_from_slice(&f_buf);

    let mut y_curr = y0.to_vec();

    for idx in 0..(n_pts - 1) {
        let t_n = t_vals[idx];
        let h = t_vals[idx + 1] - t_n;
        ensure_positive_finite_step(h, "Fixed RK produced a non-positive step size from t_vals")?;

        advance_fixed_step(
            rhs,
            t_n,
            &y_curr,
            h,
            order,
            &mut k_flat,
            &mut y_stage,
            &mut y_out,
        )?;
        ensure_finite_vec(&y_out, "Fixed RK produced a non-finite state")?;

        rhs(t_vals[idx + 1], &y_out, &mut f_buf)?;
        ensure_finite_vec(&f_buf, "Fixed RK produced a non-finite derivative")?;

        states_flat.extend_from_slice(&y_out);
        derivatives_flat.extend_from_slice(&f_buf);
        y_curr.copy_from_slice(&y_out);
    }

    Ok(IntegrationResult {
        dim,
        internal_times: None,
        internal_states_flat: None,
        times: t_vals.to_vec(),
        states_flat,
        derivatives_flat,
        accepted_steps: n_pts - 1,
        rejected_steps: 0,
        event_hit: false,
        event_time: None,
        event_state: None,
    })
}
