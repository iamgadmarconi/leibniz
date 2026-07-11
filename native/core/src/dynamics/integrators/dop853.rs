//! Adaptive Dormand-Prince 8(5,3) integrator with dense output, PI step control,
//! and optional event detection.

use super::{
    EventFn, IntegrationResult, IntegratorDescriptor, IntegratorInput, IntegratorMethod,
    RhsCallback,
    adaptive::{AdaptiveKernel, AdaptiveOptions, StepSegment, integrate_adaptive},
    coefficients::dop853 as dop853_coeff,
    common::compute_stages_sparse,
    validate_steps, validate_tol,
};
use crate::{
    dynamics::propagation::events::validate_event_tolerances,
    runtime::errors::{LeibnizError, LeibnizResult},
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
    .ok_or_else(|| {
        LeibnizError::integration(format!(
            "DOP853 event refinement failed to converge inside bracket [{t0}, {}]",
            t0 + h
        ))
    })?;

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

/// Scratch buffers and method-specific callbacks for the shared adaptive
/// driver ([`integrate_adaptive`]).
struct Dop853Kernel {
    dim: usize,
    k_flat: Vec<f64>,
    y_stage: Vec<f64>,
    y_high: Vec<f64>,
    err5: Vec<f64>,
    err3: Vec<f64>,
    kext_flat: Vec<f64>,
    f_cache: Vec<f64>,
}

impl Dop853Kernel {
    fn new(dim: usize) -> Self {
        Self {
            dim,
            k_flat: vec![0.0; S1 * dim],
            y_stage: vec![0.0; dim],
            y_high: vec![0.0; dim],
            err5: vec![0.0; dim],
            err3: vec![0.0; dim],
            kext_flat: vec![0.0; N_EXT * dim],
            f_cache: vec![0.0; IP * dim],
        }
    }
}

impl AdaptiveKernel for Dop853Kernel {
    const INITIAL_STEP_ORDER: u8 = 8;
    const PI_ORDER: f64 = 8.0;

    const MSG_NONFINITE_DERIV: &'static str = "DOP853 produced a non-finite derivative";
    const MSG_MAX_STEPS: &'static str = "DOP853 reached max_steps before endpoint";
    const MSG_NONPOSITIVE_STEP: &'static str = "DOP853 produced a non-positive step size";
    const MSG_NONFINITE_NORM: &'static str = "DOP853 produced a non-finite error norm";
    const MSG_NO_PROGRESS: &'static str =
        "DOP853 step underflow: integrator made no forward progress";
    const MSG_STEP_UNDERFLOW: &'static str =
        "DOP853 step underflow while trying to satisfy tolerances";
    const MSG_REFINE_STATE: &'static str = "DOP853 event refinement produced a non-finite state";
    const MSG_REFINE_DERIV: &'static str =
        "DOP853 event refinement produced a non-finite derivative";
    const MSG_DENSE_STATE: &'static str = "DOP853 dense output produced a non-finite state";
    const MSG_DENSE_DERIV: &'static str = "DOP853 dense output produced a non-finite derivative";

    fn eval_initial(&mut self, rhs: &mut RhsCallback<'_>, t: f64, y: &[f64]) -> LeibnizResult<()> {
        rhs(t, y, &mut self.k_flat[..self.dim])
    }

    fn f_curr(&self) -> &[f64] {
        &self.k_flat[..self.dim]
    }

    fn try_step(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        t: f64,
        y: &[f64],
        h: f64,
    ) -> LeibnizResult<()> {
        dop853_step(
            rhs,
            t,
            y,
            h,
            &mut self.k_flat,
            &mut self.y_stage,
            &mut self.y_high,
            &mut self.err5,
            &mut self.err3,
        )
    }

    fn validate_trial(&self) -> LeibnizResult<()> {
        super::utils::ensure_finite_vec(&self.y_high, "DOP853 produced a non-finite trial state")?;
        super::utils::ensure_finite_vec(&self.err5, "DOP853 produced a non-finite error estimate")?;
        super::utils::ensure_finite_vec(&self.err3, "DOP853 produced a non-finite error estimate")?;
        super::utils::ensure_finite_vec(
            &self.k_flat[S * self.dim..S1 * self.dim],
            Self::MSG_NONFINITE_DERIV,
        )?;
        Ok(())
    }

    fn error_norm(&self, y: &[f64], h: f64, rtol: f64, atol: f64) -> f64 {
        dop853_error_norm(y, &self.y_high, h, &self.err5, &self.err3, rtol, atol)
    }

    fn y_trial(&self) -> &[f64] {
        &self.y_high
    }

    fn f_trial(&self) -> &[f64] {
        &self.k_flat[S * self.dim..S1 * self.dim]
    }

    fn advance(&mut self, y: &mut [f64]) {
        y.copy_from_slice(&self.y_high);
        self.k_flat.copy_within(S * self.dim..S1 * self.dim, 0);
    }

    fn build_dense_cache(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        seg: &StepSegment<'_>,
    ) -> LeibnizResult<()> {
        dop853_build_dense_cache(
            rhs,
            seg.t,
            seg.y,
            &self.k_flat[..self.dim],
            &self.y_high,
            &self.k_flat[S * self.dim..S1 * self.dim],
            seg.h,
            &self.k_flat[..S1 * self.dim],
            self.dim,
            &mut self.kext_flat,
            &mut self.y_stage,
            &mut self.f_cache,
        )
    }

    fn eval_dense_pair(
        &self,
        y_old: &[f64],
        x: f64,
        h: f64,
        state_out: &mut [f64],
        deriv_out: &mut [f64],
    ) {
        dop853_eval_dense_pair(y_old, &self.f_cache, self.dim, x, h, state_out, deriv_out);
    }

    fn refine_event(
        &mut self,
        rhs: &mut RhsCallback<'_>,
        event_fn: &mut EventFn<'_>,
        seg: &StepSegment<'_>,
        opts: &AdaptiveOptions,
        y_hit: &mut [f64],
    ) -> LeibnizResult<f64> {
        // `k_flat[..dim]` holds `f(t, y)` for the current step start: it is
        // seeded by `eval_initial` and refreshed by the FSAL copy in
        // `advance`, so it is bitwise-identical to the derivative recorded
        // for the step-start point.
        dop853_refine_in_step(
            rhs,
            event_fn,
            seg.t,
            seg.y,
            &self.k_flat[..self.dim],
            &self.y_high,
            &self.k_flat[S * self.dim..S1 * self.dim],
            seg.h,
            &self.k_flat[..S1 * self.dim],
            self.dim,
            opts.direction.as_i32(),
            opts.xtol,
            opts.gtol,
            &mut self.kext_flat,
            &mut self.y_stage,
            y_hit,
            &mut self.f_cache,
        )
    }
}

/// Integrate an ODE system with the DOP853 adaptive Runge-Kutta integrator over
/// the requested sample grid `t_eval`.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] if `t_eval` is empty. Tolerance/step
/// validation and RHS/event evaluation errors are propagated.
///
/// # Panics
///
/// Does not panic for valid inputs; the non-empty `t_eval` precondition is
/// validated up front (the integrator reads `t_eval[0]` and `t_eval[len - 1]`).
///
/// [`LeibnizError::ValueError`]: crate::runtime::errors::LeibnizError::ValueError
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
    validate_tol(rtol, atol)?;
    validate_steps(max_step, min_step, max_steps)?;
    validate_event_tolerances(xtol, gtol)?;
    super::budget::IntegrationWorkBudget.validate_request(
        y0,
        t_eval,
        max_steps,
        N_EXT,
        event_fn.is_some(),
        retain_internal_history,
    )?;
    let mut kernel = Dop853Kernel::new(y0.len());
    let opts = AdaptiveOptions {
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        retain_internal_history,
        direction: crate::dynamics::events::CrossingDirection::try_from(direction)?,
        terminal,
        xtol,
        gtol,
    };
    integrate_adaptive(&mut kernel, rhs, y0, t_eval, event_fn, &opts)
}

#[cfg(test)]
mod tests {
    use super::{IP, dop853_eval_dense, dop853_eval_dense_pair, integrate_dop853};
    use crate::runtime::errors::LeibnizError;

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

    #[test]
    fn initial_step_probe_stays_inside_the_closed_integration_span() {
        const START: f64 = 590.0;
        const END: f64 = 600.0;
        let mut latest_query = START;
        let mut rhs = |epoch: f64, _state: &[f64], derivative: &mut [f64]| {
            if !(START..=END).contains(&epoch) {
                return Err(LeibnizError::runtime(format!(
                    "RHS query {epoch} is outside prepared coverage [{START}, {END}]"
                )));
            }
            latest_query = latest_query.max(epoch);
            derivative.fill(1.0);
            Ok(())
        };

        let result = integrate_dop853(
            &mut rhs,
            &[10_000.0],
            &[START, END],
            1.0e-10,
            1.0e-10,
            30.0,
            1.0e-12,
            100,
            false,
            None,
            0,
            false,
            1.0e-9,
            1.0e-12,
        )
        .expect("adaptive integration must not probe beyond its requested endpoint");

        assert_eq!(
            (result.times.as_slice(), latest_query),
            (&[START, END][..], END),
        );
    }
}
