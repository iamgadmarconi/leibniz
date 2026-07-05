//! Access-window interval intersection (C5, plan DOMAIN layer): the
//! single home for AND-composing per-leg window lists (the relay
//! geometry-and-per-leg-closure envelope; `comms/relay.rs` further
//! gates it on the composed end-to-end margin per the FROZEN closure
//! convention).
//!
//! FROZEN conventions restated: time is TDB `et` seconds past J2000
//! (`AccessWindow.start_epoch_et` / `end_epoch_et`); windows come from
//! the access engine where the switching function `g =
//! closure_threshold_db - margin_db` marks access at `g < 0` (margin
//! sign `margin_db = achieved - required`). Fully deterministic (no
//! RNG): bit-identical replay is a test invariant. Imports the MODERN
//! `analysis::access` window type, never the legacy coverage one.

use crate::analysis::access::AccessWindow;

/// Sort a window list by `start_epoch_et` via `f64::total_cmp`, then
/// coalesce OVERLAPPING windows within the one list into their union
/// (defensive: `compute_access` output is already sorted and disjoint,
/// but callers may hand-build lists — an input list represents the SET
/// of accessible instants, so an overlap within it must not be
/// represented twice downstream). Touching endpoints stay separate
/// (they are already disjoint, and zero-length intersections are
/// dropped anyway). A coalesced window keeps the FIRST (earliest-start)
/// parent's tca fields (the documented stale-tca precedent) with its
/// `duration_s` recomputed; disjoint inputs pass through bit-identically.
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

/// Intersect two window lists: every interval where a window of `a`
/// overlaps a window of `b` (AND semantics — the single home for
/// composing per-leg relay windows). Inputs are defensively
/// clone-and-sorted by `start_epoch_et` via `f64::total_cmp` AND
/// coalesced so overlapping windows within one input list count once
/// (set-union semantics per list); the output is sorted and disjoint by
/// construction.
///
/// Each pairwise overlap `[max(starts), min(ends)]` with STRICTLY
/// POSITIVE duration becomes an output window; touching endpoints
/// produce zero-length overlaps and are DROPPED. Output fields:
/// `start_epoch_et`/`end_epoch_et` from the overlap, `duration_s`
/// recomputed as end minus start, `tca_epoch_et`/`tca_range_km`
/// inherited from the `a`-side parent window and NOT meaningful for the
/// intersected interval (mirrors the coverage `merge_windows` stale-tca
/// precedent), `max_elevation_rad` `None`, `observer_id`/`target_id`
/// `None`.
pub fn intersect_windows(a: &[AccessWindow], b: &[AccessWindow]) -> Vec<AccessWindow> {
    let a_sorted = sorted_disjoint_by_start(a);
    let b_sorted = sorted_disjoint_by_start(b);

    let mut out = Vec::new();
    let (mut i, mut j) = (0usize, 0usize);
    while i < a_sorted.len() && j < b_sorted.len() {
        let wa = &a_sorted[i];
        let wb = &b_sorted[j];
        let start = wa.start_epoch_et.max(wb.start_epoch_et);
        let end = wa.end_epoch_et.min(wb.end_epoch_et);
        if end - start > 0.0 {
            out.push(AccessWindow {
                start_epoch_et: start,
                end_epoch_et: end,
                duration_s: end - start,
                tca_epoch_et: wa.tca_epoch_et,
                tca_range_km: wa.tca_range_km,
                max_elevation_rad: None,
                observer_id: None,
                target_id: None,
            });
        }
        // Advance the pointer whose window ends first (ties: advance both).
        if wa.end_epoch_et < wb.end_epoch_et {
            i += 1;
        } else if wb.end_epoch_et < wa.end_epoch_et {
            j += 1;
        } else {
            i += 1;
            j += 1;
        }
    }
    out
}

/// Lift one absolute `(start, end)` interval into an [`AccessWindow`]
/// gate value — THE single lift shared by the C8 manual-schedule gates
/// of every sim service and the N4 txrx scheduled-contact gates: the
/// tca fields are placeholders (`tca_epoch_et = start`, range 0.0) —
/// [`intersect_windows`] inherits tca from its a-side (the REAL
/// windows), so these never surface.
pub(crate) fn interval_window(start_et: f64, end_et: f64) -> AccessWindow {
    AccessWindow {
        start_epoch_et: start_et,
        end_epoch_et: end_et,
        duration_s: end_et - start_et,
        tca_epoch_et: start_et,
        tca_range_km: 0.0,
        max_elevation_rad: None,
        observer_id: None,
        target_id: None,
    }
}

/// FROZEN C8 schedule gate windows (the C6 step 5-pre rule) — THE
/// single home every sim service (C8 `CommsSimulationService`, N1
/// `NetworkSimulationService`, N2 `IslSimulationService`, N3/N4
/// `CommsNetworkSimulationService`) delegates to, never re-inlines.
///
/// `None` schedule means the gate is the RAW response windows — the
/// schedule-free code path, bit-identical (callers keep using the raw
/// list directly). `Some` lifts the (validated, possibly
/// unsorted/overlapping) schedule intervals into [`AccessWindow`]
/// values via [`interval_window`] and intersects them with the RAW
/// response windows through [`intersect_windows`]: the response
/// windows are the a-side, so tca fields are inherited from the REAL
/// windows; zero-length (touching) overlaps are dropped there and
/// overlapping inputs are coalesced there. An empty schedule yields no
/// gate windows — the drain gate is never open. Report windows stay
/// RAW: the gate surfaces only through the `closed` channel.
pub(crate) fn schedule_gate_windows(
    raw_windows: &[AccessWindow],
    schedule: Option<&[(f64, f64)]>,
) -> Option<Vec<AccessWindow>> {
    schedule.map(|intervals| {
        let schedule_windows: Vec<AccessWindow> = intervals
            .iter()
            .map(|&(start_et, end_et)| interval_window(start_et, end_et))
            .collect();
        intersect_windows(raw_windows, &schedule_windows)
    })
}

/// Intersect every leg's window list (AND across all legs): the
/// geometry-and-per-leg-closure envelope of a multi-leg relay path,
/// computed as a left fold of [`intersect_windows`].
///
/// An empty outer slice returns an empty `Vec` (no legs, no path). A
/// single leg returns that leg's windows cloned, sorted by
/// `f64::total_cmp` on `start_epoch_et`, and coalesced (overlapping
/// windows within the one list count once).
pub fn intersect_all(legs: &[Vec<AccessWindow>]) -> Vec<AccessWindow> {
    let Some((first, rest)) = legs.split_first() else {
        return Vec::new();
    };
    let mut acc = sorted_disjoint_by_start(first);
    for leg in rest {
        acc = intersect_windows(&acc, leg);
    }
    acc
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::rng::SeededRng;

    fn window(start: f64, end: f64, tca: f64, range_km: f64) -> AccessWindow {
        AccessWindow {
            start_epoch_et: start,
            end_epoch_et: end,
            duration_s: end - start,
            tca_epoch_et: tca,
            tca_range_km: range_km,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        }
    }

    fn simple(start: f64, end: f64) -> AccessWindow {
        window(start, end, 0.5 * (start + end), 1000.0)
    }

    /// Generate a sorted, disjoint, finite window set by accumulating
    /// strictly positive gaps and durations from uniform draws.
    fn random_window_set(rng: &mut SeededRng, max_windows: usize, t0: f64) -> Vec<AccessWindow> {
        let count = (rng.uniform_range(0.0, (max_windows + 1) as f64)).floor() as usize;
        let count = count.min(max_windows);
        let mut t = t0;
        let mut windows = Vec::with_capacity(count);
        for _ in 0..count {
            let gap = rng.uniform_range(0.5, 40.0);
            let duration = rng.uniform_range(0.5, 60.0);
            let start = t + gap;
            let end = start + duration;
            let tca = start + duration * rng.uniform();
            let range_km = rng.uniform_range(100.0, 5000.0);
            windows.push(window(start, end, tca, range_km));
            t = end;
        }
        windows
    }

    fn total_duration(windows: &[AccessWindow]) -> f64 {
        windows.iter().map(|w| w.duration_s).sum()
    }

    /// Hand-built oracle: partial overlap, full containment, disjoint
    /// pairs, and multi-overlap (one window spanning two of the other
    /// side) with exact expected epochs.
    #[test]
    fn hand_oracle_intersection() {
        // b[0] = [5, 25] spans a[0] = [0, 10] and a[1] = [20, 30];
        // a[2] = [40, 60] spans b[1] = [45, 50] and b[2] = [52, 55];
        // a[3] = [100, 110] and b[3] = [70, 80] are disjoint from
        // everything.
        let a = vec![
            simple(0.0, 10.0),
            simple(20.0, 30.0),
            simple(40.0, 60.0),
            simple(100.0, 110.0),
        ];
        let b = vec![
            simple(5.0, 25.0),
            simple(45.0, 50.0),
            simple(52.0, 55.0),
            simple(70.0, 80.0),
        ];
        let out = intersect_windows(&a, &b);
        let expected: [(f64, f64); 4] = [(5.0, 10.0), (20.0, 25.0), (45.0, 50.0), (52.0, 55.0)];
        assert_eq!(out.len(), expected.len());
        for (w, (start, end)) in out.iter().zip(expected) {
            assert_eq!(w.start_epoch_et, start);
            assert_eq!(w.end_epoch_et, end);
            assert_eq!(w.duration_s, end - start);
        }
    }

    /// Touching endpoints produce a zero-length overlap and are DROPPED.
    #[test]
    fn touching_endpoints_produce_no_window() {
        let a = vec![simple(0.0, 10.0)];
        let b = vec![simple(10.0, 20.0)];
        assert!(intersect_windows(&a, &b).is_empty());
        assert!(intersect_windows(&b, &a).is_empty());
    }

    /// The output inherits tca fields from the a-side parent window
    /// (bit-exact, documented as NOT meaningful) and clears
    /// `max_elevation_rad`, `observer_id`, and `target_id`.
    #[test]
    fn output_inherits_a_side_tca_and_clears_labels() {
        let mut wa = window(0.0, 10.0, 3.5, 1234.5);
        wa.max_elevation_rad = Some(0.7);
        wa.observer_id = Some("obs".to_string());
        wa.target_id = Some("tgt".to_string());
        let wb = window(5.0, 20.0, 7.7, 999.9);

        let out = intersect_windows(&[wa], &[wb]);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].start_epoch_et, 5.0);
        assert_eq!(out[0].end_epoch_et, 10.0);
        assert_eq!(out[0].tca_epoch_et.to_bits(), 3.5_f64.to_bits());
        assert_eq!(out[0].tca_range_km.to_bits(), 1234.5_f64.to_bits());
        assert_eq!(out[0].max_elevation_rad, None);
        assert_eq!(out[0].observer_id, None);
        assert_eq!(out[0].target_id, None);
    }

    /// MILESTONE KEY TEST: property suite over 100 seeded deterministic
    /// cases (substream `comms.tests.intervals` of master seed 0xC5C5).
    ///
    /// Commutativity (p1) compares start/end/duration bit-exactly; tca
    /// provenance is deliberately excluded because the a-side inheritance
    /// is asymmetric by construction (documented above).
    #[test]
    fn seeded_property_suite() {
        let mut rng = SeededRng::substream(0xC5C5, "comms.tests.intervals");
        for case in 0..100 {
            let a = random_window_set(&mut rng, 8, 0.0);
            let b_t0 = rng.uniform_range(-20.0, 20.0);
            let b = random_window_set(&mut rng, 8, b_t0);
            let c_t0 = rng.uniform_range(-20.0, 20.0);
            let c = random_window_set(&mut rng, 8, c_t0);

            let ab = intersect_windows(&a, &b);

            // (p1) Commutativity: identical length and bit-equal
            // start/end/duration sequences.
            let ba = intersect_windows(&b, &a);
            assert_eq!(ab.len(), ba.len(), "case {case}: commutativity length");
            for (x, y) in ab.iter().zip(&ba) {
                assert_eq!(
                    x.start_epoch_et.to_bits(),
                    y.start_epoch_et.to_bits(),
                    "case {case}: commutativity start"
                );
                assert_eq!(
                    x.end_epoch_et.to_bits(),
                    y.end_epoch_et.to_bits(),
                    "case {case}: commutativity end"
                );
                assert_eq!(
                    x.duration_s.to_bits(),
                    y.duration_s.to_bits(),
                    "case {case}: commutativity duration"
                );
            }

            // (p2) Subset: every output window is contained (start at
            // least, end at most, 0 tolerance) within exactly one window
            // of a AND one of b.
            for w in &ab {
                let in_a = a
                    .iter()
                    .filter(|p| {
                        p.start_epoch_et <= w.start_epoch_et && w.end_epoch_et <= p.end_epoch_et
                    })
                    .count();
                let in_b = b
                    .iter()
                    .filter(|p| {
                        p.start_epoch_et <= w.start_epoch_et && w.end_epoch_et <= p.end_epoch_et
                    })
                    .count();
                assert_eq!(in_a, 1, "case {case}: subset-of-a containment count");
                assert_eq!(in_b, 1, "case {case}: subset-of-b containment count");
            }

            // (p3) Idempotence: intersect(a, a) reproduces a bit-exactly.
            let aa = intersect_windows(&a, &a);
            assert_eq!(aa.len(), a.len(), "case {case}: idempotence length");
            for (x, y) in aa.iter().zip(&a) {
                assert_eq!(
                    x.start_epoch_et.to_bits(),
                    y.start_epoch_et.to_bits(),
                    "case {case}: idempotence start"
                );
                assert_eq!(
                    x.end_epoch_et.to_bits(),
                    y.end_epoch_et.to_bits(),
                    "case {case}: idempotence end"
                );
            }

            // (p4) Empty absorbs.
            assert!(
                intersect_windows(&a, &[]).is_empty(),
                "case {case}: empty absorbs"
            );

            // (p5) Total output duration bounded by both inputs.
            let bound = total_duration(&a).min(total_duration(&b)) + 1e-9;
            assert!(total_duration(&ab) <= bound, "case {case}: duration bound");

            // (p6) Output strictly sorted and disjoint, all durations
            // strictly positive.
            for w in &ab {
                assert!(w.duration_s > 0.0, "case {case}: positive duration");
            }
            for pair in ab.windows(2) {
                assert!(
                    pair[0].start_epoch_et < pair[1].start_epoch_et,
                    "case {case}: strictly sorted"
                );
                assert!(
                    pair[0].end_epoch_et <= pair[1].start_epoch_et,
                    "case {case}: disjoint"
                );
            }

            // (p7) Associativity on epochs: intersect_all over [a, b, c]
            // equals intersect(intersect(a, b), c) start/end bit-exactly.
            let folded = intersect_all(&[a.clone(), b.clone(), c.clone()]);
            let nested = intersect_windows(&ab, &c);
            assert_eq!(
                folded.len(),
                nested.len(),
                "case {case}: associativity length"
            );
            for (x, y) in folded.iter().zip(&nested) {
                assert_eq!(
                    x.start_epoch_et.to_bits(),
                    y.start_epoch_et.to_bits(),
                    "case {case}: associativity start"
                );
                assert_eq!(
                    x.end_epoch_et.to_bits(),
                    y.end_epoch_et.to_bits(),
                    "case {case}: associativity end"
                );
            }
        }
    }

    /// Overlapping windows WITHIN one input list are coalesced into
    /// their union before the two-pointer merge, so the documented
    /// sorted-and-disjoint output guarantee holds for hand-built lists:
    /// `a = [(0, 30), (10, 20)]` against `b = [(15, 50)]` must produce
    /// exactly `[(15, 30)]` — never the unsorted, double-counting
    /// `[(15, 30), (15, 20)]`.
    #[test]
    fn overlapping_input_windows_are_coalesced() {
        let a = vec![simple(0.0, 30.0), simple(10.0, 20.0)];
        let b = vec![simple(15.0, 50.0)];
        for out in [intersect_windows(&a, &b), intersect_windows(&b, &a)] {
            assert_eq!(out.len(), 1, "got {out:?}");
            assert_eq!(out[0].start_epoch_et, 15.0);
            assert_eq!(out[0].end_epoch_et, 30.0);
            assert_eq!(out[0].duration_s, 15.0);
        }

        // Chained and contained overlaps collapse to one union window;
        // the total output duration counts each instant exactly once.
        let c = vec![simple(24.0, 40.0), simple(0.0, 10.0), simple(5.0, 25.0)];
        let out = intersect_windows(&c, &[simple(-100.0, 100.0)]);
        assert_eq!(out.len(), 1, "got {out:?}");
        assert_eq!(out[0].start_epoch_et, 0.0);
        assert_eq!(out[0].end_epoch_et, 40.0);
        assert_eq!(total_duration(&out), 40.0);

        // Output invariant holds: strictly sorted, disjoint, positive.
        let out = intersect_windows(&c, &[simple(2.0, 8.0), simple(30.0, 90.0)]);
        assert_eq!(out.len(), 2, "got {out:?}");
        assert_eq!(
            (out[0].start_epoch_et, out[0].end_epoch_et),
            (2.0, 8.0),
            "got {out:?}"
        );
        assert_eq!(
            (out[1].start_epoch_et, out[1].end_epoch_et),
            (30.0, 40.0),
            "got {out:?}"
        );

        // Touching endpoints within one list stay separate windows
        // (already disjoint; nothing to coalesce).
        let touching = vec![simple(0.0, 10.0), simple(10.0, 20.0)];
        let out = intersect_windows(&touching, &[simple(-100.0, 100.0)]);
        assert_eq!(out.len(), 2, "got {out:?}");
    }

    /// `intersect_all` edge cases: no legs means no path; a single leg
    /// returns that leg's windows cloned and sorted.
    #[test]
    fn intersect_all_edge_cases() {
        assert!(intersect_all(&[]).is_empty());

        // Single leg: cloned and sorted by start_epoch_et (input given
        // deliberately unsorted).
        let leg = vec![simple(40.0, 60.0), simple(0.0, 10.0), simple(20.0, 30.0)];
        let out = intersect_all(std::slice::from_ref(&leg));
        assert_eq!(out.len(), 3);
        assert_eq!(out[0], leg[1]);
        assert_eq!(out[1], leg[2]);
        assert_eq!(out[2], leg[0]);
    }
}
