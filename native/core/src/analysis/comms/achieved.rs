//! Achieved-vs-geometric contact report (C9): pair the attitude-driven
//! (achieved) contact windows against the ideal-pointing (geometric)
//! windows and quantify the pointing-induced loss. This is pure interval
//! algebra over [`AccessWindow`]s — analysis never imports from the comms
//! domain (layering: comms depends on analysis, never the reverse).
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000; achieved
//! totals count only the overlap CLIPPED into geometric windows (so
//! achieved time outside geometric — possible with side-lobed `Tabulated`
//! patterns — never inflates the efficiency), hence
//! `efficiency = achieved_total_s / geometric_total_s` lies in `[0, 1]`
//! for any non-degenerate input. FROZEN degenerate rule: when
//! `geometric_total_s` is exactly `0.0`, the efficiency is `1.0` if
//! `achieved_total_s` is also `0.0` (nothing geometric to lose) and
//! `f64::INFINITY` otherwise (defensive: the clipping makes a nonzero
//! achieved total over a zero geometric total unreachable through
//! [`achieved_vs_geometric`], but the rule is frozen for robustness).

use crate::analysis::access::AccessWindow;

/// Classification of one geometric contact window against its achieved
/// counterparts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PairStatus {
    /// The full geometric window is achieved (within the edge tolerance).
    Achieved,
    /// Part of the geometric window is achieved, part is lost.
    Degraded,
    /// No achieved window overlaps the geometric window.
    Lost,
}

/// One geometric contact window paired with the achieved windows that
/// overlap it.
#[derive(Debug, Clone, PartialEq)]
pub struct ContactWindowPair {
    /// The ideal-pointing (geometric) window.
    pub geometric: AccessWindow,
    /// Achieved windows overlapping the geometric window, in time order,
    /// CLIPPED to it. Clipped fragments keep the achieved parent's tca
    /// fields (the documented stale-tca precedent — not meaningful for
    /// the clipped interval) with `duration_s` recomputed and
    /// `max_elevation_rad` / `observer_id` / `target_id` cleared.
    pub achieved: Vec<AccessWindow>,
    /// Total achieved duration inside the geometric window, seconds.
    pub achieved_duration_s: f64,
    /// Geometric duration NOT covered by achieved windows, seconds.
    pub lost_duration_s: f64,
    /// Classification of this pair.
    pub status: PairStatus,
}

/// The achieved-vs-geometric contact report.
#[derive(Debug, Clone, PartialEq)]
pub struct AchievedContactReport {
    /// One entry per geometric window, in time order.
    pub pairs: Vec<ContactWindowPair>,
    /// Achieved windows overlapping no geometric window (in time order):
    /// achieved contact entirely outside the geometric envelope, possible
    /// with side-lobed `Tabulated` patterns whose off-axis lobes close a
    /// link the ideal-pointing search never opens.
    pub unmatched_achieved: Vec<AccessWindow>,
    /// Intervals `(start_et_s, end_et_s)` of geometric contact lost to
    /// pointing, in time order — the set difference geometric minus
    /// achieved, length strictly greater than the edge tolerance only
    /// (sub-tolerance fragments are Brent-refinement jitter and are
    /// excluded, keeping these rows consistent with the tolerance-aware
    /// pair statuses).
    pub lost_intervals: Vec<(f64, f64)>,
    /// Total geometric duration, seconds (over the coalesced list).
    pub geometric_total_s: f64,
    /// Total achieved duration inside geometric windows, seconds
    /// (CLIPPED overlap only).
    pub achieved_total_s: f64,
    /// `achieved_total_s / geometric_total_s`, in `[0, 1]`, with the
    /// FROZEN degenerate rule: when `geometric_total_s` is exactly `0.0`
    /// the efficiency is `1.0` if `achieved_total_s` is also `0.0` and
    /// `f64::INFINITY` otherwise (see the module doc).
    pub efficiency: f64,
}

/// Sort a window list by `start_epoch_et` via `f64::total_cmp`, then
/// coalesce OVERLAPPING windows within the one list into their union
/// (defensive: `ContactService` output is already sorted and disjoint,
/// but callers may hand-build lists — an input list represents the SET
/// of accessible instants, so an overlap within it must not be counted
/// twice). Touching endpoints stay separate. A coalesced window keeps
/// the FIRST (earliest-start) parent's tca fields (the documented
/// stale-tca precedent) with its `duration_s` recomputed; disjoint
/// inputs pass through bit-identically.
///
/// DELIBERATE DUPLICATION: this mirrors the semantics of the private
/// `sorted_disjoint_by_start` in `comms/intervals.rs` — re-implemented
/// here because the layering rule is binding (analysis never imports
/// from the comms domain; comms depends on analysis, never the reverse).
fn sorted_disjoint_by_start(windows: &[AccessWindow]) -> Vec<AccessWindow> {
    let mut sorted = windows.to_vec();
    sorted.sort_by(|x, y| x.start_epoch_et.total_cmp(&y.start_epoch_et));
    let mut out: Vec<AccessWindow> = Vec::with_capacity(sorted.len());
    for window in sorted {
        match out.last_mut() {
            // Strict overlap with the previous window: extend its end
            // (a contained window extends nothing) — union semantics.
            Some(last) if window.start_epoch_et < last.end_epoch_et => {
                if window.end_epoch_et > last.end_epoch_et {
                    last.end_epoch_et = window.end_epoch_et;
                    last.duration_s = last.end_epoch_et - last.start_epoch_et;
                }
            }
            _ => out.push(window),
        }
    }
    out
}

/// The FROZEN efficiency rule (see the module doc): the plain ratio, with
/// the degenerate `geometric_total_s == 0.0` branch giving `1.0` for
/// `achieved_total_s == 0.0` (nothing geometric to lose) and
/// `f64::INFINITY` otherwise (defensive — unreachable through the
/// clipping in [`achieved_vs_geometric`], frozen for robustness).
fn efficiency_of(geometric_total_s: f64, achieved_total_s: f64) -> f64 {
    if geometric_total_s == 0.0 {
        if achieved_total_s == 0.0 {
            1.0
        } else {
            f64::INFINITY
        }
    } else {
        achieved_total_s / geometric_total_s
    }
}

/// Pair achieved windows against geometric windows with an edge tolerance
/// (seconds) absorbing Brent-refinement jitter at window boundaries.
///
/// Pure function, never panics (fail-soft): both inputs are defensively
/// sorted and coalesced first; a non-finite or negative `edge_tol_s` is
/// clamped to `0.0`. Durations are exact interval arithmetic
/// (`end - start`) throughout, never trusting the input `duration_s`
/// fields. Per geometric window: the achieved overlaps are clipped to it
/// (strictly positive length only, a two-pointer sweep over the sorted
/// disjoint lists), `achieved_duration_s` sums the clipped lengths,
/// `lost_duration_s = max(0, geometric length - achieved_duration_s)`,
/// and the status is `Achieved` when `lost_duration_s <= edge_tol_s`,
/// `Lost` when `achieved_duration_s <= edge_tol_s`, `Degraded` otherwise.
/// `lost_intervals` collects the per-window subtraction fragments of
/// length strictly GREATER than `edge_tol_s`: fragments at or below the
/// tolerance are Brent-refinement jitter (two independently refined runs
/// leave sub-tolerance shoulder slivers on perfectly tracking passes) and
/// are excluded so the rows stay consistent with the tolerance-aware pair
/// statuses — a pair reported `Achieved` never emits sub-tolerance
/// `lost_intervals` rows. `lost_duration_s` stays the EXACT set-difference
/// sum (jitter included), so a window whose many sub-tolerance fragments
/// sum past the tolerance can be `Degraded` while listing only its
/// above-tolerance fragments. Time is TDB `et` seconds past J2000 (the
/// [`AccessWindow`] convention).
pub fn achieved_vs_geometric(
    geometric: &[AccessWindow],
    achieved: &[AccessWindow],
    edge_tol_s: f64,
) -> AchievedContactReport {
    // Fail-soft tolerance clamp: negative/non-finite means "exact".
    let edge_tol_s = if edge_tol_s.is_finite() && edge_tol_s >= 0.0 {
        edge_tol_s
    } else {
        0.0
    };
    let geometric = sorted_disjoint_by_start(geometric);
    let achieved = sorted_disjoint_by_start(achieved);

    let mut pairs = Vec::with_capacity(geometric.len());
    let mut lost_intervals: Vec<(f64, f64)> = Vec::new();
    let mut matched = vec![false; achieved.len()];
    let mut geometric_total_s = 0.0;
    let mut achieved_total_s = 0.0;

    // Two-pointer sweep: both lists are sorted and disjoint, so achieved
    // windows ending at or before this geometric window's start can never
    // overlap it or any later one.
    let mut first_candidate = 0usize;
    for g in &geometric {
        let g_len_s = g.end_epoch_et - g.start_epoch_et;
        geometric_total_s += g_len_s;

        while first_candidate < achieved.len()
            && achieved[first_candidate].end_epoch_et <= g.start_epoch_et
        {
            first_candidate += 1;
        }

        let mut fragments: Vec<AccessWindow> = Vec::new();
        let mut achieved_duration_s = 0.0;
        // Subtraction cursor for the lost fragments of this window.
        let mut cursor = g.start_epoch_et;
        let mut j = first_candidate;
        while j < achieved.len() && achieved[j].start_epoch_et < g.end_epoch_et {
            let a = &achieved[j];
            let start = a.start_epoch_et.max(g.start_epoch_et);
            let end = a.end_epoch_et.min(g.end_epoch_et);
            // Strictly positive clipped length only (touching endpoints
            // and zero-length geometric windows produce nothing).
            if end - start > 0.0 {
                matched[j] = true;
                achieved_duration_s += end - start;
                // Sub-tolerance fragments are refinement jitter, not
                // pointing loss (see the fn doc): emit only fragments
                // strictly longer than the edge tolerance.
                if start - cursor > edge_tol_s {
                    lost_intervals.push((cursor, start));
                }
                cursor = cursor.max(end);
                fragments.push(AccessWindow {
                    start_epoch_et: start,
                    end_epoch_et: end,
                    duration_s: end - start,
                    tca_epoch_et: a.tca_epoch_et,
                    tca_range_km: a.tca_range_km,
                    max_elevation_rad: None,
                    observer_id: None,
                    target_id: None,
                });
            }
            j += 1;
        }
        if g.end_epoch_et - cursor > edge_tol_s {
            lost_intervals.push((cursor, g.end_epoch_et));
        }

        achieved_total_s += achieved_duration_s;
        let lost_duration_s = (g_len_s - achieved_duration_s).max(0.0);
        let status = if lost_duration_s <= edge_tol_s {
            PairStatus::Achieved
        } else if achieved_duration_s <= edge_tol_s {
            PairStatus::Lost
        } else {
            PairStatus::Degraded
        };
        pairs.push(ContactWindowPair {
            geometric: g.clone(),
            achieved: fragments,
            achieved_duration_s,
            lost_duration_s,
            status,
        });
    }

    let unmatched_achieved: Vec<AccessWindow> = achieved
        .iter()
        .zip(&matched)
        .filter(|&(_, &was_matched)| !was_matched)
        .map(|(window, _)| window.clone())
        .collect();

    let efficiency = efficiency_of(geometric_total_s, achieved_total_s);
    AchievedContactReport {
        pairs,
        unmatched_achieved,
        lost_intervals,
        geometric_total_s,
        achieved_total_s,
        efficiency,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn window(start: f64, end: f64) -> AccessWindow {
        AccessWindow {
            start_epoch_et: start,
            end_epoch_et: end,
            duration_s: end - start,
            tca_epoch_et: 0.5 * (start + end),
            tca_range_km: 1000.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        }
    }

    fn edges(windows: &[AccessWindow]) -> Vec<(f64, f64)> {
        windows
            .iter()
            .map(|w| (w.start_epoch_et, w.end_epoch_et))
            .collect()
    }

    /// Hand oracle over the four canonical shapes: full match, partial
    /// overlap, missing (lost) window, and unmatched achieved — every
    /// pair field checked exactly.
    #[test]
    fn report_hand_oracle_pairs_and_statuses() {
        // geometric:  [0,100]   [200,300]      [400,500]
        // achieved:  [-10,100]  [210,250]                  [600,650]
        let geometric = vec![
            window(0.0, 100.0),
            window(200.0, 300.0),
            window(400.0, 500.0),
        ];
        let achieved = vec![
            window(-10.0, 100.0),
            window(210.0, 250.0),
            window(600.0, 650.0),
        ];
        let report = achieved_vs_geometric(&geometric, &achieved, 1e-9);

        assert_eq!(report.pairs.len(), 3);

        // Pair 0: full match — the achieved window straddles the leading
        // edge and is CLIPPED to [0, 100] (110 s of achieved input count
        // only 100 s).
        let p0 = &report.pairs[0];
        assert_eq!(
            (p0.geometric.start_epoch_et, p0.geometric.end_epoch_et),
            (0.0, 100.0)
        );
        assert_eq!(edges(&p0.achieved), vec![(0.0, 100.0)]);
        assert_eq!(p0.achieved[0].duration_s, 100.0);
        assert_eq!(p0.achieved_duration_s, 100.0);
        assert_eq!(p0.lost_duration_s, 0.0);
        assert_eq!(p0.status, PairStatus::Achieved);
        // Clipped fragments keep the achieved parent's tca fields (the
        // documented stale-tca precedent) and clear the labels.
        assert_eq!(p0.achieved[0].tca_epoch_et.to_bits(), 45.0_f64.to_bits());
        assert_eq!(p0.achieved[0].max_elevation_rad, None);
        assert_eq!(p0.achieved[0].observer_id, None);
        assert_eq!(p0.achieved[0].target_id, None);

        // Pair 1: partial overlap.
        let p1 = &report.pairs[1];
        assert_eq!(edges(&p1.achieved), vec![(210.0, 250.0)]);
        assert_eq!(p1.achieved_duration_s, 40.0);
        assert_eq!(p1.lost_duration_s, 60.0);
        assert_eq!(p1.status, PairStatus::Degraded);

        // Pair 2: missing.
        let p2 = &report.pairs[2];
        assert!(p2.achieved.is_empty());
        assert_eq!(p2.achieved_duration_s, 0.0);
        assert_eq!(p2.lost_duration_s, 100.0);
        assert_eq!(p2.status, PairStatus::Lost);

        // Unmatched achieved: entirely outside every geometric window.
        assert_eq!(edges(&report.unmatched_achieved), vec![(600.0, 650.0)]);

        // Totals: clipped overlap only (never the raw 110 s input).
        assert_eq!(report.geometric_total_s, 300.0);
        assert_eq!(report.achieved_total_s, 140.0);
        assert_eq!(report.efficiency.to_bits(), (140.0_f64 / 300.0).to_bits());

        // One achieved window spanning TWO geometric windows is matched
        // (clipped) into both pairs and never unmatched; a touching
        // (zero-length-overlap) achieved window IS unmatched.
        let geometric = vec![window(0.0, 10.0), window(20.0, 30.0)];
        let achieved = vec![window(5.0, 25.0), window(30.0, 40.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 1e-9);
        assert_eq!(edges(&report.pairs[0].achieved), vec![(5.0, 10.0)]);
        assert_eq!(edges(&report.pairs[1].achieved), vec![(20.0, 25.0)]);
        assert_eq!(report.pairs[0].status, PairStatus::Degraded);
        assert_eq!(report.pairs[1].status, PairStatus::Degraded);
        assert_eq!(edges(&report.unmatched_achieved), vec![(30.0, 40.0)]);
        assert_eq!(report.achieved_total_s, 10.0);

        // Edge tolerance semantics: a 0.5 ms shortfall on a 100 s window
        // is Achieved at 1e-3 s tolerance and Degraded at 1e-6 s; a
        // 0.5 ms sliver of achieved contact is Lost at 1e-3 s.
        let geometric = vec![window(0.0, 100.0)];
        let nearly_full = vec![window(0.0, 99.9995)];
        let report = achieved_vs_geometric(&geometric, &nearly_full, 1e-3);
        assert_eq!(report.pairs[0].status, PairStatus::Achieved);
        let report = achieved_vs_geometric(&geometric, &nearly_full, 1e-6);
        assert_eq!(report.pairs[0].status, PairStatus::Degraded);
        let sliver = vec![window(50.0, 50.0005)];
        let report = achieved_vs_geometric(&geometric, &sliver, 1e-3);
        assert_eq!(report.pairs[0].status, PairStatus::Lost);
    }

    /// Lost intervals are the exact per-window set difference, in time
    /// order, strictly positive length only (exact arithmetic on hand
    /// intervals; 1e-12 would already be loose — assert bit-exact).
    #[test]
    fn report_lost_intervals_exact() {
        // One geometric window with two interior achieved islands: three
        // lost fragments.
        let geometric = vec![window(0.0, 100.0)];
        let achieved = vec![window(10.0, 20.0), window(30.0, 40.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(
            report.lost_intervals,
            vec![(0.0, 10.0), (20.0, 30.0), (40.0, 100.0)]
        );
        assert_eq!(report.pairs[0].lost_duration_s, 80.0);

        // Achieved covering the leading edge exactly: no zero-length
        // leading fragment; a trailing achieved overhang past the window
        // end produces no fragment either.
        let achieved = vec![window(0.0, 60.0), window(90.0, 130.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(report.lost_intervals, vec![(60.0, 90.0)]);

        // Full coverage: no lost intervals at all.
        let achieved = vec![window(-5.0, 105.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert!(report.lost_intervals.is_empty());
        assert_eq!(report.pairs[0].status, PairStatus::Achieved);

        // Two geometric windows, one gap-straddling achieved window: the
        // fragments stay per-window and in time order (the inter-window
        // gap [10, 20] is NOT geometric contact and never appears).
        let geometric = vec![window(0.0, 10.0), window(20.0, 30.0)];
        let achieved = vec![window(5.0, 25.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(report.lost_intervals, vec![(0.0, 5.0), (25.0, 30.0)]);

        // Lost + unmatched coexist.
        let achieved = vec![window(40.0, 50.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(report.lost_intervals, vec![(0.0, 10.0), (20.0, 30.0)]);
        assert_eq!(edges(&report.unmatched_achieved), vec![(40.0, 50.0)]);
    }

    /// Sub-tolerance shoulder fragments — the Brent-refinement jitter of
    /// two independently refined runs on a perfectly tracking pass — must
    /// NOT surface as `lost_intervals` rows: a pair reported `Achieved`
    /// emits no lost rows at all, while fragments strictly longer than the
    /// tolerance are still reported. `lost_duration_s` keeps the exact
    /// set-difference sum either way.
    #[test]
    fn report_lost_intervals_respect_edge_tolerance() {
        let edge_tol_s = 1e-3;

        // Perfectly tracking pass with nanosecond shoulder jitter on both
        // edges: the pair is Achieved and lost_intervals must be EMPTY
        // (without the tolerance filter this emits two sliver rows —
        // an internally inconsistent report).
        let geometric = vec![window(0.0, 100.0)];
        let jittered = vec![window(1e-9, 100.0 - 1e-9)];
        let report = achieved_vs_geometric(&geometric, &jittered, edge_tol_s);
        assert_eq!(report.pairs[0].status, PairStatus::Achieved);
        assert!(
            report.lost_intervals.is_empty(),
            "sub-tolerance shoulder jitter must not emit lost_intervals rows, got {:?}",
            report.lost_intervals
        );
        // The exact set-difference sum is untouched by the row filter
        // (tolerance covers the f64 rounding of 100 - (100 - 2e-9)).
        assert!((report.pairs[0].lost_duration_s - 2e-9).abs() <= 1e-13);

        // A fragment exactly AT the tolerance is still jitter (excluded);
        // strictly above it is reported. Interior gap of exactly tol at
        // [10, 10 + tol], trailing gap of 2*tol at [100 - 2*tol, 100].
        let achieved = vec![
            window(0.0, 10.0),
            window(10.0 + edge_tol_s, 100.0 - 2.0 * edge_tol_s),
        ];
        let report = achieved_vs_geometric(&geometric, &achieved, edge_tol_s);
        assert_eq!(
            report.lost_intervals,
            vec![(100.0 - 2.0 * edge_tol_s, 100.0)],
            "only the fragment strictly longer than the tolerance is a lost row"
        );

        // Zero tolerance keeps the exact strictly-positive semantics: both
        // fragments reappear.
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(
            report.lost_intervals,
            vec![(10.0, 10.0 + edge_tol_s), (100.0 - 2.0 * edge_tol_s, 100.0)]
        );

        // A fully Lost window is unaffected by the filter (its one
        // fragment is the whole window).
        let report = achieved_vs_geometric(&geometric, &[], edge_tol_s);
        assert_eq!(report.pairs[0].status, PairStatus::Lost);
        assert_eq!(report.lost_intervals, vec![(0.0, 100.0)]);
    }

    /// Efficiency arithmetic: the plain ratio, plus the FROZEN degenerate
    /// rules — `0/0` gives exactly `1.0` and `x/0` gives `INFINITY` (the
    /// latter through the private frozen helper: the public clipping
    /// makes a nonzero achieved total over a zero geometric total
    /// unreachable, so the branch is exercised directly).
    #[test]
    fn report_efficiency_arithmetic() {
        // Plain ratio, exact f64 division.
        let geometric = vec![window(0.0, 80.0)];
        let achieved = vec![window(0.0, 60.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(report.efficiency.to_bits(), (60.0_f64 / 80.0).to_bits());

        // 0/0 through the public fn: no geometric windows at all.
        let report = achieved_vs_geometric(&[], &achieved, 0.0);
        assert_eq!(report.geometric_total_s, 0.0);
        assert_eq!(report.achieved_total_s, 0.0);
        assert_eq!(report.efficiency.to_bits(), 1.0_f64.to_bits());
        // The achieved windows overlap nothing: all unmatched.
        assert_eq!(edges(&report.unmatched_achieved), vec![(0.0, 60.0)]);

        // 0/0 with a zero-length geometric window (clipped overlaps are
        // strictly positive only, so nothing is achieved).
        let degenerate = vec![window(50.0, 50.0)];
        let report = achieved_vs_geometric(&degenerate, &achieved, 0.0);
        assert_eq!(report.geometric_total_s, 0.0);
        assert_eq!(report.achieved_total_s, 0.0);
        assert_eq!(report.efficiency.to_bits(), 1.0_f64.to_bits());
        assert_eq!(report.pairs[0].status, PairStatus::Achieved);
        assert!(report.lost_intervals.is_empty());

        // FROZEN x/0 rule on the frozen helper directly (see the doc).
        assert_eq!(efficiency_of(0.0, 3.5), f64::INFINITY);
        assert_eq!(efficiency_of(0.0, 0.0).to_bits(), 1.0_f64.to_bits());
        assert_eq!(efficiency_of(80.0, 60.0).to_bits(), 0.75_f64.to_bits());
    }

    /// Defensive coalescing and empty inputs: overlapping windows within
    /// one input list count once; empty lists produce an empty report
    /// with efficiency 1.0; a negative or non-finite edge tolerance
    /// clamps to 0.0 (never panics).
    #[test]
    fn report_defensive_coalescing_and_empty_inputs() {
        // Overlapping ACHIEVED inputs count once: [(0,30), (10,20)] over
        // geometric (0,30) is full coverage, not 40 s of 30.
        let geometric = vec![window(0.0, 30.0)];
        let achieved = vec![window(0.0, 30.0), window(10.0, 20.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(report.achieved_total_s, 30.0);
        assert_eq!(report.pairs[0].achieved_duration_s, 30.0);
        assert_eq!(report.pairs[0].status, PairStatus::Achieved);
        assert_eq!(report.efficiency.to_bits(), 1.0_f64.to_bits());

        // Overlapping GEOMETRIC inputs coalesce to one pair (given
        // deliberately unsorted).
        let geometric = vec![window(10.0, 20.0), window(0.0, 30.0)];
        let achieved = vec![window(0.0, 15.0)];
        let report = achieved_vs_geometric(&geometric, &achieved, 0.0);
        assert_eq!(report.pairs.len(), 1);
        assert_eq!(report.geometric_total_s, 30.0);
        assert_eq!(report.achieved_total_s, 15.0);
        assert_eq!(report.pairs[0].status, PairStatus::Degraded);
        assert_eq!(report.lost_intervals, vec![(15.0, 30.0)]);

        // Empty inputs: all-empty report, totals 0, efficiency 1.0.
        let report = achieved_vs_geometric(&[], &[], 1.0);
        assert!(report.pairs.is_empty());
        assert!(report.unmatched_achieved.is_empty());
        assert!(report.lost_intervals.is_empty());
        assert_eq!(report.geometric_total_s, 0.0);
        assert_eq!(report.achieved_total_s, 0.0);
        assert_eq!(report.efficiency.to_bits(), 1.0_f64.to_bits());

        // Empty achieved over real geometric windows: every pair Lost.
        let geometric = vec![window(0.0, 10.0)];
        let report = achieved_vs_geometric(&geometric, &[], 0.0);
        assert_eq!(report.pairs[0].status, PairStatus::Lost);
        assert_eq!(report.lost_intervals, vec![(0.0, 10.0)]);
        assert_eq!(report.efficiency.to_bits(), 0.0_f64.to_bits());

        // Negative / non-finite tolerances clamp to 0.0: an exact full
        // match stays Achieved (lost 0.0 <= 0.0), never panics.
        let achieved = vec![window(0.0, 10.0)];
        for bad_tol in [-1.0, f64::NEG_INFINITY, f64::INFINITY, f64::NAN] {
            let report = achieved_vs_geometric(&geometric, &achieved, bad_tol);
            assert_eq!(
                report.pairs[0].status,
                PairStatus::Achieved,
                "tolerance {bad_tol} must clamp to 0.0"
            );
        }
    }
}
