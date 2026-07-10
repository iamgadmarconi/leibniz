//! Fixed-step explicit Runge-Kutta integrators (forward Euler-style `Fixed`,
//! plus classical RK4/RK6/RK8) with optional event detection.

use super::{
    EventFn, IntegrationResult, IntegratorDescriptor, IntegratorInput, IntegratorMethod,
    RefinedEventHit, RhsCallback,
    coefficients::{rk4, rk6, rk8},
    utils::{ensure_finite_vec, ensure_positive_finite_step},
};
use crate::{
    dynamics::{
        events::{event_crossed, event_satisfied},
        propagation::events::validate_event_tolerances,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) const fn fixed_descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Fixed,
        id: "fixed",
        dispatch: dispatch_fixed,
    }
}

pub(crate) const fn rk4_descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Rk4,
        id: "rk4",
        dispatch: dispatch_rk4,
    }
}

pub(crate) const fn rk6_descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Rk6,
        id: "rk6",
        dispatch: dispatch_rk6,
    }
}

pub(crate) const fn rk8_descriptor() -> IntegratorDescriptor {
    IntegratorDescriptor {
        method: IntegratorMethod::Rk8,
        id: "rk8",
        dispatch: dispatch_rk8,
    }
}

fn dispatch_rk4(
    input: &IntegratorInput<'_>,
    rhs: &mut RhsCallback<'_>,
    event_fn: Option<&mut EventFn<'_>>,
) -> LeibnizResult<IntegrationResult> {
    let eo = input.event_options;
    integrate_fixed(
        rhs,
        input.y0,
        input.t_eval,
        4,
        event_fn,
        eo.direction,
        eo.terminal,
        eo.xtol,
        eo.gtol,
    )
}

fn dispatch_rk6(
    input: &IntegratorInput<'_>,
    rhs: &mut RhsCallback<'_>,
    event_fn: Option<&mut EventFn<'_>>,
) -> LeibnizResult<IntegrationResult> {
    let eo = input.event_options;
    integrate_fixed(
        rhs,
        input.y0,
        input.t_eval,
        6,
        event_fn,
        eo.direction,
        eo.terminal,
        eo.xtol,
        eo.gtol,
    )
}

fn dispatch_rk8(
    input: &IntegratorInput<'_>,
    rhs: &mut RhsCallback<'_>,
    event_fn: Option<&mut EventFn<'_>>,
) -> LeibnizResult<IntegrationResult> {
    let eo = input.event_options;
    integrate_fixed(
        rhs,
        input.y0,
        input.t_eval,
        8,
        event_fn,
        eo.direction,
        eo.terminal,
        eo.xtol,
        eo.gtol,
    )
}

fn dispatch_fixed(
    input: &IntegratorInput<'_>,
    rhs: &mut RhsCallback<'_>,
    event_fn: Option<&mut EventFn<'_>>,
) -> LeibnizResult<IntegrationResult> {
    if !matches!(input.config.order, 4 | 6 | 8) {
        return Err(LeibnizError::ValueError("order must be 4, 6, or 8".into()));
    }
    let eo = input.event_options;
    integrate_fixed(
        rhs,
        input.y0,
        input.t_eval,
        input.config.order,
        event_fn,
        eo.direction,
        eo.terminal,
        eo.xtol,
        eo.gtol,
    )
}

pub(crate) fn rk_step<const S: usize>(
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

pub(crate) fn advance_fixed_step(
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

use super::utils::hermite_refine_in_step;

/// Integrate an ODE system with a fixed-step Runge-Kutta method of the given
/// `order` (4, 6, or 8) over the sample grid `t_vals`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] if `order` is not 4, 6, or 8. RHS and
/// event evaluation errors are propagated.
pub fn integrate_fixed(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_vals: &[f64],
    order: u8,
    event_fn: Option<&mut EventFn<'_>>,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> LeibnizResult<IntegrationResult> {
    let direction = crate::dynamics::events::CrossingDirection::try_from(direction)?;
    validate_event_tolerances(xtol, gtol)?;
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
    super::budget::IntegrationWorkBudget.validate_request(
        y0,
        t_vals,
        n_pts.saturating_sub(1).max(1),
        max_stages,
        false,
        false,
    )?;

    let mut k_flat = vec![0.0; max_stages * dim];
    let mut y_stage = vec![0.0; dim];
    let mut y_out = vec![0.0; dim];
    let mut f_buf = vec![0.0; dim];

    let t0 = t_vals[0];
    rhs(t0, y0, &mut f_buf)?;
    ensure_finite_vec(&f_buf, "Fixed RK produced a non-finite derivative")?;

    if let Some(event_cb) = event_fn {
        let mut times = Vec::with_capacity(n_pts);
        let mut states_flat = Vec::with_capacity(n_pts * dim);
        let mut derivatives_flat = Vec::with_capacity(n_pts * dim);

        times.push(t0);
        states_flat.extend_from_slice(y0);
        derivatives_flat.extend_from_slice(&f_buf);

        let mut y_curr = y0.to_vec();
        let mut f_prev = f_buf.clone();
        let mut g_prev = event_cb.eval(t0, &y_curr)?;

        let mut event = None;

        if event_satisfied(g_prev, gtol) {
            event = Some(RefinedEventHit::new(
                dim,
                t0,
                y_curr.clone(),
                crate::dynamics::events::EventEdge::AtSurface,
                g_prev,
            )?);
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
                    event,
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
            ensure_finite_vec(&y_out, "Fixed RK produced a non-finite state")?;

            rhs(t_n + h, &y_out, &mut f_buf)?;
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
                    direction.as_i32(),
                    xtol,
                    gtol,
                    &mut y_hit_buf,
                )?;
                ensure_finite_vec(
                    &y_hit_buf,
                    "Fixed RK event refinement produced a non-finite state",
                )?;

                rhs(t_hit, &y_hit_buf, &mut f_hit_buf)?;
                ensure_finite_vec(
                    &f_hit_buf,
                    "Fixed RK event refinement produced a non-finite derivative",
                )?;

                let g_hit = event_cb.eval(t_hit, &y_hit_buf)?;
                let edge = if g_prev < 0.0 {
                    crate::dynamics::events::EventEdge::Rising
                } else {
                    crate::dynamics::events::EventEdge::Falling
                };

                let refined = RefinedEventHit::new(dim, t_hit, y_hit_buf.clone(), edge, g_hit)?;
                if event.is_none() {
                    event = Some(refined);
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
                        event,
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
            event,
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
        event: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::integrators::budget::{
        MAX_INTEGRATION_DIMENSION, MAX_INTEGRATION_OUTPUT_SCALARS,
    };

    #[test]
    fn direct_fixed_event_rejects_oversized_requested_output_before_rhs() {
        let dimension = MAX_INTEGRATION_DIMENSION;
        let point_count = MAX_INTEGRATION_OUTPUT_SCALARS / (2 * dimension) + 1;
        let initial_state = vec![0.0; dimension];
        let sample_times = (0..point_count)
            .map(|value| value as f64)
            .collect::<Vec<_>>();
        let mut rhs_calls = 0usize;
        let mut rhs = |_: f64, _: &[f64], _: &mut [f64]| {
            rhs_calls += 1;
            Ok(())
        };
        let event_surface = |_: f64, _: &[f64]| 1.0;
        let mut event = EventFn::Infallible(&event_surface);

        let error = integrate_fixed(
            &mut rhs,
            &initial_state,
            &sample_times,
            4,
            Some(&mut event),
            0,
            false,
            1.0e-12,
            1.0e-12,
        )
        .expect_err("fixed event output above the scalar ceiling must reject");

        assert!(error.to_string().contains("retained output"));
        assert_eq!(rhs_calls, 0, "preflight must reject before RHS work");
    }
}
