//! Shared Template-Method driver for the adaptive Runge-Kutta integrators.
//!
//! RK45 and DOP853 use the exact same accept/reject/clamp/PI-controller
//! step-size policy (including max-steps and underflow bookkeeping); they
//! differ only in the stage kernel, the error norm, the dense-output cache,
//! and the in-step event refinement. [`integrate_adaptive`] owns the shared
//! skeleton exactly once, and each integrator supplies its differing pieces
//! through an [`AdaptiveKernel`] implementation. Dispatch is static: the
//! driver is generic over the kernel, so there are no trait objects or heap
//! indirection on the hot path.
//!
//! Output collection differs between the event-detection path (per-step
//! history plus event bookkeeping) and the streaming path (dense output on
//! the `t_eval` grid), so those live in two private [`StepSink`]
//! implementations invoked from the single step-control loop in
//! [`drive_loop`].

use core::ops::ControlFlow;

use super::{
    EventFn, IntegrationResult, RefinedEventHit, RhsCallback,
    utils::{
        adjust_step_to_endpoint, clamp_step, compute_initial_step, ensure_finite_scalar,
        ensure_finite_vec, ensure_forward_progress, ensure_positive_finite_step, pi_accept_factor,
        pi_reject_factor,
    },
};
use crate::{
    dynamics::events::{CrossingDirection, EventEdge, event_crossed, event_satisfied},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Scalar knobs for one adaptive integration run: tolerances, step bounds,
/// step budget, history retention, and event-detection options.
#[derive(Clone, Copy)]
pub(crate) struct AdaptiveOptions {
    pub(crate) rtol: f64,
    pub(crate) atol: f64,
    pub(crate) max_step: f64,
    pub(crate) min_step: f64,
    pub(crate) max_steps: usize,
    pub(crate) retain_internal_history: bool,
    pub(crate) direction: CrossingDirection,
    pub(crate) terminal: bool,
    pub(crate) xtol: f64,
    pub(crate) gtol: f64,
}

/// The step segment `[t, t + h]` starting from state `y`, as seen by kernel
/// callbacks that operate on the step most recently produced by
/// [`AdaptiveKernel::try_step`] (dense-cache construction, event refinement).
pub(crate) struct StepSegment<'a> {
    pub(crate) t: f64,
    pub(crate) y: &'a [f64],
    pub(crate) h: f64,
}

/// Method-specific pieces of an adaptive embedded Runge-Kutta integrator.
///
/// A kernel owns all its scratch buffers (stage values, trial state, error
/// estimates, dense-output cache). The driver owns the loop state (current
/// time/state, step size, PI-controller memory, step counters) and calls the
/// kernel in a fixed order per attempted step: [`try_step`], then
/// [`error_norm`], then — on acceptance only — sink output collection and
/// [`advance`].
///
/// [`try_step`]: AdaptiveKernel::try_step
/// [`error_norm`]: AdaptiveKernel::error_norm
/// [`advance`]: AdaptiveKernel::advance
pub(crate) trait AdaptiveKernel {
    /// Method order fed to `compute_initial_step`.
    const INITIAL_STEP_ORDER: u8;
    /// Order used by the PI accept/reject step-size controller.
    const PI_ORDER: f64;

    const MSG_NONFINITE_DERIV: &'static str;
    const MSG_MAX_STEPS: &'static str;
    const MSG_NONPOSITIVE_STEP: &'static str;
    const MSG_NONFINITE_NORM: &'static str;
    const MSG_NO_PROGRESS: &'static str;
    const MSG_STEP_UNDERFLOW: &'static str;
    const MSG_REFINE_STATE: &'static str;
    const MSG_REFINE_DERIV: &'static str;
    const MSG_DENSE_STATE: &'static str;
    const MSG_DENSE_DERIV: &'static str;

    /// Evaluate `f(t, y)` into the stage-0 slot of the stage buffer.
    fn eval_initial(&mut self, rhs: &mut RhsCallback<'_>, t: f64, y: &[f64]) -> LeibnizResult<()>;

    /// Derivative at the current point, i.e. the stage-0 slot (`f(t, y)`).
    fn f_curr(&self) -> &[f64];

    /// Attempt one step of size `h` from `(t, y)`: fills the stage buffer,
    /// the trial state, and the embedded error estimate(s).
    fn try_step(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        t: f64,
        y: &[f64],
        h: f64,
    ) -> LeibnizResult<()>;

    /// Validate every trial value that may enter an accepted output row.
    fn validate_trial(&self) -> LeibnizResult<()>;

    /// Scaled error norm of the most recent trial step.
    fn error_norm(&self, y: &[f64], h: f64, rtol: f64, atol: f64) -> f64;

    /// Trial state `y(t + h)` from the most recent [`try_step`].
    ///
    /// [`try_step`]: AdaptiveKernel::try_step
    fn y_trial(&self) -> &[f64];

    /// Derivative `f(t + h, y_trial)` from the most recent [`try_step`].
    ///
    /// [`try_step`]: AdaptiveKernel::try_step
    fn f_trial(&self) -> &[f64];

    /// Promote the trial step: copy the trial state into `y` and move the
    /// last stage into the stage-0 slot (FSAL reuse).
    fn advance(&mut self, y: &mut [f64]);

    /// Build the dense-output cache for the accepted segment `seg`.
    fn build_dense_cache(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        seg: &StepSegment<'_>,
    ) -> LeibnizResult<()>;

    /// Evaluate the dense interpolant (state and derivative) at normalised
    /// position `x` in the segment cached by [`build_dense_cache`].
    ///
    /// [`build_dense_cache`]: AdaptiveKernel::build_dense_cache
    fn eval_dense_pair(
        &self,
        y_old: &[f64],
        x: f64,
        h: f64,
        state_out: &mut [f64],
        deriv_out: &mut [f64],
    );

    /// Refine an event crossing inside the accepted segment `seg`; returns
    /// the event time and fills `y_hit` with the state at that time.
    fn refine_event(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        event_fn: &mut EventFn<'_>,
        seg: &StepSegment<'_>,
        opts: &AdaptiveOptions,
        y_hit: &mut [f64],
    ) -> LeibnizResult<f64>;
}

/// Data describing a just-accepted step, handed to the [`StepSink`].
struct AcceptedStep<'a> {
    t: f64,
    t_new: f64,
    h: f64,
    y: &'a [f64],
    accepted: usize,
    rejected: usize,
}

/// Per-mode output collection invoked once per accepted step.
///
/// Returning `ControlFlow::Break` terminates the run early with the given
/// result (terminal event hit).
trait StepSink<K: AdaptiveKernel> {
    fn on_accepted(
        &mut self,
        kernel: &mut K,
        rhs: &mut RhsCallback<'_>,
        step: &AcceptedStep<'_>,
    ) -> LeibnizResult<ControlFlow<IntegrationResult>>;
}

/// Event-detection output path: records every accepted step and tracks the
/// first event crossing (optionally terminating the run).
struct EventSink<'cb, 'ev> {
    event_fn: &'cb mut EventFn<'ev>,
    opts: AdaptiveOptions,
    dim: usize,
    g_prev: f64,
    ts: Vec<f64>,
    states_flat: Vec<f64>,
    derivatives_flat: Vec<f64>,
    y_hit_buf: Vec<f64>,
    f_hit_buf: Vec<f64>,
    event: Option<RefinedEventHit>,
}

impl EventSink<'_, '_> {
    fn validate_next_row(&self) -> LeibnizResult<()> {
        let retained = self
            .states_flat
            .len()
            .checked_add(self.derivatives_flat.len())
            .ok_or_else(|| {
                LeibnizError::validation("integration event-history scalar count overflowed")
            })?;
        super::budget::IntegrationWorkBudget
            .validate_retained_scalar_growth(retained, self.dim * 2)
            .map(drop)
    }

    fn take_result(&mut self, accepted: usize, rejected: usize) -> IntegrationResult {
        IntegrationResult {
            dim: self.dim,
            internal_times: None,
            internal_states_flat: None,
            times: core::mem::take(&mut self.ts),
            states_flat: core::mem::take(&mut self.states_flat),
            derivatives_flat: core::mem::take(&mut self.derivatives_flat),
            accepted_steps: accepted,
            rejected_steps: rejected,
            event: self.event.take(),
        }
    }
}

impl<K: AdaptiveKernel> StepSink<K> for EventSink<'_, '_> {
    fn on_accepted(
        &mut self,
        kernel: &mut K,
        rhs: &mut RhsCallback<'_>,
        step: &AcceptedStep<'_>,
    ) -> LeibnizResult<ControlFlow<IntegrationResult>> {
        let g_new = self.event_fn.eval(step.t_new, kernel.y_trial())?;

        if event_crossed(self.g_prev, g_new, self.opts.direction) {
            let seg = StepSegment {
                t: step.t,
                y: step.y,
                h: step.h,
            };
            let t_hit =
                kernel.refine_event(rhs, self.event_fn, &seg, &self.opts, &mut self.y_hit_buf)?;
            ensure_finite_vec(&self.y_hit_buf, K::MSG_REFINE_STATE)?;

            rhs(t_hit, &self.y_hit_buf, &mut self.f_hit_buf)?;
            ensure_finite_vec(&self.f_hit_buf, K::MSG_REFINE_DERIV)?;

            let g_hit = self.event_fn.eval(t_hit, &self.y_hit_buf)?;
            let edge = if self.g_prev < 0.0 {
                EventEdge::Rising
            } else {
                EventEdge::Falling
            };

            let hit = RefinedEventHit::new(self.dim, t_hit, self.y_hit_buf.clone(), edge, g_hit)?;
            if self.event.is_none() {
                self.event = Some(hit);
            }
            if self.opts.terminal {
                self.validate_next_row()?;
                self.ts.push(t_hit);
                self.states_flat.extend_from_slice(&self.y_hit_buf);
                self.derivatives_flat.extend_from_slice(&self.f_hit_buf);
                return Ok(ControlFlow::Break(
                    self.take_result(step.accepted, step.rejected),
                ));
            }
        }

        self.validate_next_row()?;
        self.ts.push(step.t_new);
        self.states_flat.extend_from_slice(kernel.y_trial());
        self.derivatives_flat.extend_from_slice(kernel.f_trial());
        self.g_prev = g_new;
        Ok(ControlFlow::Continue(()))
    }
}

/// Streaming output path: dense output on the `t_eval` grid, plus optional
/// retained internal (per-step) history.
struct StreamSink<'a> {
    t_eval: &'a [f64],
    dim: usize,
    eval_idx: usize,
    ts_internal: Option<Vec<f64>>,
    ys_internal: Option<Vec<f64>>,
    states_flat: Vec<f64>,
    derivatives_flat: Vec<f64>,
}

impl<K: AdaptiveKernel> StepSink<K> for StreamSink<'_> {
    fn on_accepted(
        &mut self,
        kernel: &mut K,
        rhs: &mut RhsCallback<'_>,
        step: &AcceptedStep<'_>,
    ) -> LeibnizResult<ControlFlow<IntegrationResult>> {
        if let Some(ys_internal) = self.ys_internal.as_mut() {
            let retained = self
                .states_flat
                .len()
                .checked_add(self.derivatives_flat.len())
                .and_then(|value| value.checked_add(ys_internal.len()))
                .ok_or_else(|| {
                    LeibnizError::validation("integration internal-history scalar count overflowed")
                })?;
            super::budget::IntegrationWorkBudget
                .validate_retained_scalar_growth(retained, self.dim)?;
            ys_internal.extend_from_slice(kernel.y_trial());
        }
        if let Some(ts_internal) = self.ts_internal.as_mut() {
            ts_internal.push(step.t_new);
        }

        if self.eval_idx < self.t_eval.len() && self.t_eval[self.eval_idx] <= step.t_new {
            let seg = StepSegment {
                t: step.t,
                y: step.y,
                h: step.h,
            };
            kernel.build_dense_cache(rhs, &seg)?;
            while self.eval_idx < self.t_eval.len() && self.t_eval[self.eval_idx] <= step.t_new {
                let t_q = self.t_eval[self.eval_idx];
                let x = if step.h == 0.0 {
                    0.0
                } else {
                    (t_q - step.t) / step.h
                };
                let out_off = self.eval_idx * self.dim;
                kernel.eval_dense_pair(
                    step.y,
                    x,
                    step.h,
                    &mut self.states_flat[out_off..out_off + self.dim],
                    &mut self.derivatives_flat[out_off..out_off + self.dim],
                );
                ensure_finite_vec(
                    &self.states_flat[out_off..out_off + self.dim],
                    K::MSG_DENSE_STATE,
                )?;
                ensure_finite_vec(
                    &self.derivatives_flat[out_off..out_off + self.dim],
                    K::MSG_DENSE_DERIV,
                )?;
                self.eval_idx += 1;
            }
        }
        Ok(ControlFlow::Continue(()))
    }
}

/// Time span and initial step size for one [`drive_loop`] run.
struct Span {
    t0: f64,
    tf: f64,
    h0: f64,
}

/// The shared adaptive step-control loop (Template Method).
///
/// Owns the accept/reject decision, the PI-controller step-size updates, the
/// step clamps, and the max-steps / underflow diagnostics. On completion
/// returns `Continue((accepted, rejected))`; a terminal event propagates as
/// `Break(result)` from the sink.
fn drive_loop<K: AdaptiveKernel, S: StepSink<K>>(
    kernel: &mut K,
    rhs: &mut RhsCallback<'_>,
    sink: &mut S,
    y: &mut [f64],
    span: Span,
    opts: &AdaptiveOptions,
) -> LeibnizResult<ControlFlow<IntegrationResult, (usize, usize)>> {
    let Span { t0, tf, h0 } = span;
    let mut t = t0;
    let mut h = h0;
    let mut err_prev = -1.0;
    let mut accepted = 0usize;
    let mut rejected = 0usize;

    while t < tf {
        if accepted + rejected >= opts.max_steps {
            return Err(LeibnizError::Runtime(K::MSG_MAX_STEPS.into()));
        }

        h = clamp_step(h, opts.max_step, opts.min_step);
        h = adjust_step_to_endpoint(t, h, tf);
        ensure_positive_finite_step(h, K::MSG_NONPOSITIVE_STEP)?;

        kernel.try_step(rhs, t, y, h)?;
        kernel.validate_trial()?;

        let err_norm = kernel.error_norm(y, h, opts.rtol, opts.atol);
        ensure_finite_scalar(err_norm, K::MSG_NONFINITE_NORM)?;

        if err_norm <= 1.0 {
            let t_new = t + h;
            ensure_forward_progress(t, t_new, K::MSG_NO_PROGRESS)?;
            accepted += 1;

            let step = AcceptedStep {
                t,
                t_new,
                h,
                y,
                accepted,
                rejected,
            };
            if let ControlFlow::Break(result) = sink.on_accepted(kernel, rhs, &step)? {
                return Ok(ControlFlow::Break(result));
            }

            kernel.advance(y);
            t = t_new;
            h *= pi_accept_factor(err_norm, err_prev, K::PI_ORDER);
            err_prev = err_norm;
        } else {
            rejected += 1;
            let h_new = clamp_step(
                h * pi_reject_factor(err_norm, K::PI_ORDER),
                opts.max_step,
                opts.min_step,
            );
            if h_new <= opts.min_step && err_norm > 1.0 {
                return Err(LeibnizError::Runtime(K::MSG_STEP_UNDERFLOW.into()));
            }
            h = h_new;
        }
    }

    Ok(ControlFlow::Continue((accepted, rejected)))
}

/// Integrate an ODE system with an adaptive embedded Runge-Kutta kernel over
/// the requested sample grid `t_eval`.
///
/// This is the shared entry point behind `integrate_rk45` and
/// `integrate_dop853`: it validates the grid, seeds the initial derivative
/// and step size, then runs [`drive_loop`] with either the event-detection
/// sink or the streaming dense-output sink.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] if `t_eval` is empty. RHS/event
/// evaluation errors and step-control diagnostics are propagated.
pub(crate) fn integrate_adaptive<K: AdaptiveKernel>(
    kernel: &mut K,
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_eval: &[f64],
    event_fn: Option<&mut EventFn<'_>>,
    opts: &AdaptiveOptions,
) -> LeibnizResult<IntegrationResult> {
    let dim = y0.len();
    let (&t0, &tf) = match (t_eval.first(), t_eval.last()) {
        (Some(first), Some(last)) => (first, last),
        _ => {
            return Err(LeibnizError::ValueError("t_eval must be non-empty".into()));
        }
    };

    let mut y = y0.to_vec();
    kernel.eval_initial(rhs, t0, &y)?;
    ensure_finite_vec(kernel.f_curr(), K::MSG_NONFINITE_DERIV)?;

    if let Some(event_cb) = event_fn {
        let ts = vec![t0];
        let mut states_flat = Vec::with_capacity(dim * 64);
        let mut derivatives_flat = Vec::with_capacity(dim * 64);
        states_flat.extend_from_slice(&y);
        derivatives_flat.extend_from_slice(kernel.f_curr());

        let g_prev = event_cb.eval(t0, &y)?;
        let h0 = compute_initial_step(
            rhs,
            t0,
            tf,
            &y,
            kernel.f_curr(),
            K::INITIAL_STEP_ORDER,
            opts.rtol,
            opts.atol,
            opts.min_step,
            opts.max_step,
        )?;

        let mut sink = EventSink {
            event_fn: event_cb,
            opts: *opts,
            dim,
            g_prev,
            ts,
            states_flat,
            derivatives_flat,
            y_hit_buf: vec![0.0; dim],
            f_hit_buf: vec![0.0; dim],
            event: None,
        };

        if event_satisfied(sink.g_prev, opts.gtol) {
            sink.event = Some(RefinedEventHit::new(
                dim,
                t0,
                y.clone(),
                EventEdge::AtSurface,
                sink.g_prev,
            )?);
            if opts.terminal {
                return Ok(sink.take_result(0, 0));
            }
        }

        return match drive_loop(kernel, rhs, &mut sink, &mut y, Span { t0, tf, h0 }, opts)? {
            ControlFlow::Break(result) => Ok(result),
            ControlFlow::Continue((accepted, rejected)) => Ok(sink.take_result(accepted, rejected)),
        };
    }

    // ---- non-event path (streaming dense output) ----
    let ts_internal = opts.retain_internal_history.then(|| vec![t0]);
    let ys_internal = opts.retain_internal_history.then(|| {
        let mut ys = Vec::with_capacity(dim * 64);
        ys.extend_from_slice(&y);
        ys
    });

    let mut states_flat = vec![0.0; t_eval.len() * dim];
    let mut derivatives_flat = vec![0.0; t_eval.len() * dim];
    states_flat[..dim].copy_from_slice(&y);
    derivatives_flat[..dim].copy_from_slice(kernel.f_curr());

    let h0 = compute_initial_step(
        rhs,
        t0,
        tf,
        &y,
        kernel.f_curr(),
        K::INITIAL_STEP_ORDER,
        opts.rtol,
        opts.atol,
        opts.min_step,
        opts.max_step,
    )?;

    let mut sink = StreamSink {
        t_eval,
        dim,
        eval_idx: 1,
        ts_internal,
        ys_internal,
        states_flat,
        derivatives_flat,
    };

    match drive_loop(kernel, rhs, &mut sink, &mut y, Span { t0, tf, h0 }, opts)? {
        ControlFlow::Break(result) => Ok(result),
        ControlFlow::Continue((accepted, rejected)) => Ok(IntegrationResult {
            dim,
            times: t_eval.to_vec(),
            states_flat: sink.states_flat,
            derivatives_flat: sink.derivatives_flat,
            internal_times: sink.ts_internal,
            internal_states_flat: sink.ys_internal,
            accepted_steps: accepted,
            rejected_steps: rejected,
            event: None,
        }),
    }
}
