//! Shared helpers for Runge-Kutta stage computation.
//!
//! These routines extract the patterns that are duplicated across `rk45.rs` and
//! `dop853.rs` without introducing trait objects, heap allocation, or extra
//! indirection on the hot path.
//!
//! ## What is NOT shared
//!
//! The **state-advance / output accumulation** loops are intentionally kept in
//! each integrator because they fuse different numbers of accumulators:
//!
//! - RK45 fuses `y_high` and `err_vec` (2 accumulators per k-value).
//! - DOP853 fuses `y_high`, `err5`, and `err3` (3 accumulators per k-value).
//!
//! Merging these into a single generic function would either require a closure
//! per-element (preventing vectorisation) or a const-generic accumulator count
//! that makes the call sites harder to read without measurable benefit.
//!
//! The **DOP853 error norm** is also fundamentally different from the RK45 norm
//! (dual err5/err3 with a blended denominator), so `dop853_error_norm` stays
//! local to `dop853.rs`.

use super::RhsCallback;
use crate::runtime::errors::LeibnizResult;

/// Compute Runge-Kutta stages 1..n_stages using **sparse** coefficient rows.
///
/// Each row in `stage_rows` is a slice of `(source_stage_index, coefficient)`
/// pairs, listing only the non-zero entries of the Butcher `a` matrix for that
/// stage. Stage 0 (`k_flat[..dim]`) must already contain `f(t, y)` on entry.
///
/// # Arguments
///
/// * `rhs`        - right-hand-side function `f(t, y, dy)`
/// * `t`          - current time
/// * `y`          - current state vector (length `dim`)
/// * `h`          - step size
/// * `c_nodes`    - RK node fractions; `c_nodes[i]` is used as `t + c[i]*h`
/// * `stage_rows` - sparse coefficient rows for stages `1..n_stages`
///                  (`stage_rows[0]` corresponds to stage 1, etc.)
/// * `k_flat`     - flat stage buffer, length >= `n_stages * dim`
/// * `y_stage`    - scratch buffer, length >= `dim`
///
/// On return, `k_flat[i*dim .. (i+1)*dim]` holds `f(t + c[i]*h, y_stage_i)`
/// for each stage `i` in `0..n_stages`.
#[inline]
pub(crate) fn compute_stages_sparse(
    rhs: &mut RhsCallback<'_>,
    t: f64,
    y: &[f64],
    h: f64,
    c_nodes: &[f64],
    stage_rows: &[&[(usize, f64)]],
    k_flat: &mut [f64],
    y_stage: &mut [f64],
) -> LeibnizResult<()> {
    let dim = y.len();
    // stage_rows[0] corresponds to stage index 1 (stage 0 is the initial eval).
    for (si, row_terms) in stage_rows.iter().enumerate() {
        let i = si + 1;
        y_stage.copy_from_slice(y);
        for &(j, a) in *row_terms {
            let ha = h * a;
            let k_off = j * dim;
            for d in 0..dim {
                y_stage[d] += ha * k_flat[k_off + d];
            }
        }
        rhs(
            t + c_nodes[i] * h,
            y_stage,
            &mut k_flat[i * dim..(i + 1) * dim],
        )?;
    }
    Ok(())
}

/// Compute a weighted-sum error norm (RMS of scaled error vector).
///
/// This is the standard adaptive-step error metric shared by RK45 and other
/// single-error-estimate embedded methods:
///
/// ```text
/// norm = sqrt( (1/dim) * sum_i ( err[i] / (atol + rtol * max(|y[i]|, |y_trial[i]|)) )^2 )
/// ```
///
/// DOP853 uses a qualitatively different dual-norm (err5 + 0.01*err3 blending),
/// so it keeps its own `dop853_error_norm`.
#[inline]
pub(crate) fn rk_error_norm(
    y: &[f64],
    y_trial: &[f64],
    err_vec: &[f64],
    rtol: f64,
    atol: f64,
) -> f64 {
    let mut sum = 0.0;
    for i in 0..y.len() {
        let scale = atol + rtol * y[i].abs().max(y_trial[i].abs());
        let s = err_vec[i] / scale;
        sum += s * s;
    }
    (sum / y.len() as f64).sqrt()
}
