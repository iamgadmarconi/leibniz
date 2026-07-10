//! Single grid-math home for the deterministic ZOH march semantics.
//!
//! Relocated VERBATIM from `comms/link/service.rs` in P5 so that
//! `power/loads` can reuse the frozen comms ZOH grid semantics without
//! importing `comms/` (frozen layering rule: `power/` never imports
//! `comms/`; `comms/` re-imports these items from here, exactly like
//! the P0 solar-constant relocation). Zero arithmetic change — the
//! comms bit-identity goldens (`comms_power_c7`,
//! `comms_network_power_n4`, `comms_golden_c10`) enforce this.

/// Relative tolerance for snapping the span/step ratio to an integer
/// count.
///
/// Span/step pairs that are exact multiples in decimal but not in binary
/// (e.g. `0.7 / 0.1 = 6.999999999999999`) must still include the
/// documented on-grid end sample; the at-most-one-ulp overshoot of the
/// last sample time past `end` is absorbed by the existing
/// `TRAJECTORY_CONTAINMENT_TOL_S` slack. The C6 simulation service
/// reuses this tolerance for its ZOH source-index snap (single home for
/// the grid-snap tolerance).
pub(crate) const SAMPLE_GRID_SNAP_REL_TOL: f64 = 1e-9;

/// Number of samples on the deterministic grid, computed in f64 so that
/// pathological span/step pairs cannot overflow `usize`.
///
/// `n = floor((end - start) / step) + 1`, with the ratio snapped to the
/// nearest integer when within [`SAMPLE_GRID_SNAP_REL_TOL`] (relative):
/// the end instant itself is included exactly when it lies on the grid.
/// `comms/contacts.rs` reuses this counter (single home for the
/// grid-snap logic).
pub(crate) fn sample_count(start: f64, end: f64, step: f64) -> f64 {
    let ratio = (end - start) / step;
    let nearest = ratio.round();
    let snapped = if (ratio - nearest).abs() <= SAMPLE_GRID_SNAP_REL_TOL * nearest.abs().max(1.0) {
        nearest
    } else {
        ratio.floor()
    };
    snapped + 1.0
}

/// ZOH source-series index for sim sample `i` on an explicit march grid:
/// `floor(i * dt / source_step_s)`, clamped to the series end.
///
/// The ratio is computed on the RELATIVE offset `i * dt` — NEVER on the
/// absolute grid time `t_i - start`: for realistic `et` epochs (ulp of
/// order 1e-7 s near 8e8 s) that subtraction rounds at the epoch's ulp
/// and can land just below a source-knot boundary, flooring to the
/// PREVIOUS source sample even when the sim timestamp is bit-identical
/// to the source sample's. A ratio within [`SAMPLE_GRID_SNAP_REL_TOL`]
/// (relative) of an integer snaps to it before flooring — the same
/// single-home snap rule as the grid-count formula — so grid-coincident
/// sim samples always map to the coincident source sample.
///
/// Single grid-math home (with [`sample_count`] and
/// [`SAMPLE_GRID_SNAP_REL_TOL`]): the C6 simulation service and the N1
/// network channel derivation both import it — never re-derive it.
pub(crate) fn zoh_source_index(i: usize, dt: f64, source_step_s: f64, series_len: usize) -> usize {
    let ratio = i as f64 * dt / source_step_s;
    let nearest = ratio.round();
    let snapped = if (ratio - nearest).abs() <= SAMPLE_GRID_SNAP_REL_TOL * nearest.max(1.0) {
        nearest
    } else {
        ratio.floor()
    };
    (snapped as usize).min(series_len - 1)
}
