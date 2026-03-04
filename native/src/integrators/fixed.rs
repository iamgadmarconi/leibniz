use pyo3::PyResult;
use pyo3::exceptions::PyValueError;

use crate::coefficients::{rk4, rk6, rk8};
use crate::utils::{
    bisection_update, bracket_converged, crossed_direction, ensure_finite_vec,
    ensure_positive_finite_step, event_crossed, event_satisfied,
};

use super::{EventCallback, IntegrationResult, RhsCallback};

fn rk_step<const S: usize>(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    a: &[[f64; S]; S],
    b: &[f64; S],
    c: &[f64; S],
) -> PyResult<Vec<f64>> {
    let dim = y.len();
    let mut k = vec![vec![0.0; dim]; S];

    k[0] = rhs(t, y)?;
    for i in 1..S {
        let mut y_stage = y.to_vec();
        for j in 0..i {
            let a_ij = a[i][j];
            if a_ij != 0.0 {
                for d in 0..dim {
                    y_stage[d] += h * a_ij * k[j][d];
                }
            }
        }
        k[i] = rhs(t + c[i] * h, &y_stage)?;
    }

    let mut y_high = y.to_vec();
    for j in 0..S {
        let b_j = b[j];
        if b_j != 0.0 {
            for d in 0..dim {
                y_high[d] += h * b_j * k[j][d];
            }
        }
    }
    Ok(y_high)
}

fn advance_fixed_step(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    order: u8,
) -> PyResult<Vec<f64>> {
    match order {
        4 => rk_step::<4>(rhs, t, y, h, &rk4::A, &rk4::B, &rk4::C),
        6 => rk_step::<7>(rhs, t, y, h, &rk6::A, &rk6::B, &rk6::C),
        8 => rk_step::<13>(rhs, t, y, h, &rk8::A, &rk8::B, &rk8::C),
        _ => Err(PyValueError::new_err(
            "order must be 4, 6, or 8 for fixed RK",
        )),
    }
}

fn hermite_eval_dense(y0: &[f64], f0: &[f64], y1: &[f64], f1: &[f64], x: f64, h: f64) -> Vec<f64> {
    let x2 = x * x;
    let x3 = x2 * x;
    let h00 = 2.0 * x3 - 3.0 * x2 + 1.0;
    let h10 = x3 - 2.0 * x2 + x;
    let h01 = -2.0 * x3 + 3.0 * x2;
    let h11 = x3 - x2;

    let mut y = vec![0.0; y0.len()];
    for d in 0..y.len() {
        y[d] = h00 * y0[d] + h10 * (h * f0[d]) + h01 * y1[d] + h11 * (h * f1[d]);
    }
    y
}

fn hermite_refine_in_step(
    event_fn: &mut EventCallback<'_>,
    t0: f64,
    y0: &[f64],
    f0: &[f64],
    y1: &[f64],
    f1: &[f64],
    h: f64,
    direction: i32,
    xtol: f64,
    gtol: f64,
) -> PyResult<(f64, Vec<f64>)> {
    let mut a = 0.0;
    let mut b = 1.0;
    let mut g_left = event_fn(t0, y0)?;

    for _ in 0..128 {
        let mid = 0.5 * (a + b);
        let y_mid = hermite_eval_dense(y0, f0, y1, f1, mid, h);
        let g_mid = event_fn(t0 + mid * h, &y_mid)?;
        if g_mid.abs() <= gtol {
            let t_hit = t0 + mid * h;
            return Ok((t_hit, y_mid));
        }

        let crossed = crossed_direction(g_left, g_mid, direction);
        (a, b, g_left) = bisection_update(a, b, g_left, mid, g_mid, crossed);
        if bracket_converged(a, b, h, xtol) {
            break;
        }
    }

    let x_hit = b;
    let t_hit = t0 + x_hit * h;
    let y_hit = hermite_eval_dense(y0, f0, y1, f1, x_hit, h);
    Ok((t_hit, y_hit))
}

pub fn integrate_fixed(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_vals: &[f64],
    order: u8,
    mut event_fn: Option<&mut EventCallback<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<IntegrationResult> {
    let t0 = t_vals[0];
    let y0_vec = y0.to_vec();
    let f0 = rhs(t0, &y0_vec)?;

    if let Some(event_cb) = event_fn.as_deref_mut() {
        let mut times = vec![t0];
        let mut states = vec![y0_vec.clone()];
        let mut derivatives = vec![f0.clone()];

        let mut y_curr = y0_vec.clone();
        let mut f_prev = f0.clone();
        let mut g_prev = event_cb(t0, &y_curr)?;

        let mut event_hit = false;
        let mut event_time: Option<f64> = None;
        let mut event_state: Option<Vec<f64>> = None;

        // If the event is already satisfied at t0, honor it immediately.
        if event_satisfied(g_prev, gtol) {
            event_hit = true;
            event_time = Some(t0);
            event_state = Some(y_curr.clone());
            if terminal {
                return Ok(IntegrationResult {
                    internal_times: times.clone(),
                    internal_states: states.clone(),
                    times,
                    states,
                    derivatives,
                    accepted_steps: 0,
                    rejected_steps: 0,
                    event_hit,
                    event_time,
                    event_state,
                });
            }
        }

        for idx in 0..(t_vals.len() - 1) {
            let t_n = t_vals[idx];
            let h = t_vals[idx + 1] - t_n;
            ensure_positive_finite_step(
                h,
                "Fixed RK produced a non-positive step size from t_vals",
            )?;

            let y_next = advance_fixed_step(rhs, t_n, &y_curr, h, order)?;
            ensure_finite_vec(&y_next, "Fixed RK produced a non-finite state")?;
            let f_next = rhs(t_n + h, &y_next)?;
            ensure_finite_vec(&f_next, "Fixed RK produced a non-finite derivative")?;
            let g_new = event_cb(t_n + h, &y_next)?;

            if event_crossed(g_prev, g_new, direction) {
                let (t_hit, y_hit) = hermite_refine_in_step(
                    event_cb, t_n, &y_curr, &f_prev, &y_next, &f_next, h, direction, xtol, gtol,
                )?;
                ensure_finite_vec(
                    &y_hit,
                    "Fixed RK event refinement produced a non-finite state",
                )?;
                let f_hit = rhs(t_hit, &y_hit)?;
                ensure_finite_vec(
                    &f_hit,
                    "Fixed RK event refinement produced a non-finite derivative",
                )?;

                if !event_hit {
                    event_hit = true;
                    event_time = Some(t_hit);
                    event_state = Some(y_hit.clone());
                }

                if terminal {
                    times.push(t_hit);
                    states.push(y_hit);
                    derivatives.push(f_hit);
                    return Ok(IntegrationResult {
                        internal_times: times.clone(),
                        internal_states: states.clone(),
                        times,
                        states,
                        derivatives,
                        accepted_steps: idx + 1,
                        rejected_steps: 0,
                        event_hit,
                        event_time,
                        event_state,
                    });
                }
            }

            times.push(t_n + h);
            states.push(y_next.clone());
            derivatives.push(f_next.clone());
            y_curr = y_next;
            f_prev = f_next;
            g_prev = g_new;
        }

        return Ok(IntegrationResult {
            internal_times: times.clone(),
            internal_states: states.clone(),
            times,
            states,
            derivatives,
            accepted_steps: t_vals.len() - 1,
            rejected_steps: 0,
            event_hit,
            event_time,
            event_state,
        });
    }

    let mut states = Vec::with_capacity(t_vals.len());
    let mut derivatives = Vec::with_capacity(t_vals.len());
    states.push(y0_vec.clone());
    derivatives.push(f0);

    for idx in 0..(t_vals.len() - 1) {
        let t_n = t_vals[idx];
        let h = t_vals[idx + 1] - t_n;
        ensure_positive_finite_step(h, "Fixed RK produced a non-positive step size from t_vals")?;
        let y_next = advance_fixed_step(rhs, t_n, &states[idx], h, order)?;
        ensure_finite_vec(&y_next, "Fixed RK produced a non-finite state")?;
        let f_next = rhs(t_vals[idx + 1], &y_next)?;
        ensure_finite_vec(&f_next, "Fixed RK produced a non-finite derivative")?;
        states.push(y_next);
        derivatives.push(f_next);
    }

    Ok(IntegrationResult {
        internal_times: t_vals.to_vec(),
        internal_states: states.clone(),
        times: t_vals.to_vec(),
        states,
        derivatives,
        accepted_steps: t_vals.len() - 1,
        rejected_steps: 0,
        event_hit: false,
        event_time: None,
        event_state: None,
    })
}
