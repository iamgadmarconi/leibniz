//! Access-pass interval composition for comms gates and relay paths.
//!
//! All set algebra delegates to the neutral `analysis::interval` module.
//! Algebra returns interval-only passes because clipping or coalescing
//! invalidates any TCA/range/elevation characterization from the inputs.

use crate::{
    analysis::{
        access::AccessPass,
        interval::{EphemerisInterval, intersect_all_interval_sets, intersect_interval_sets},
    },
    runtime::errors::LeibnizResult,
};

fn intervals(passes: &[AccessPass]) -> Vec<EphemerisInterval> {
    passes.iter().map(AccessPass::interval).collect()
}

fn interval_only_passes(intervals: Vec<EphemerisInterval>) -> Vec<AccessPass> {
    intervals
        .into_iter()
        .map(AccessPass::interval_only)
        .collect()
}

/// Intersect two access-pass sets with AND semantics.
///
/// Result characterization is intentionally empty; callers that expose TCA,
/// range, or elevation must recompute those facts for the resulting interval.
pub fn intersect_windows(left: &[AccessPass], right: &[AccessPass]) -> Vec<AccessPass> {
    interval_only_passes(intersect_interval_sets(&intervals(left), &intervals(right)))
}

/// Lift validated schedule intervals and intersect them with raw access.
///
/// `None` means no schedule gate. Invalid schedule bounds fail instead of
/// creating placeholder access characterization.
pub(crate) fn schedule_gate_windows(
    raw_windows: &[AccessPass],
    schedule: Option<&[(f64, f64)]>,
) -> LeibnizResult<Option<Vec<AccessPass>>> {
    schedule
        .map(|raw_intervals| {
            let intervals = raw_intervals
                .iter()
                .map(|&(start, end)| EphemerisInterval::new(start, end))
                .collect::<LeibnizResult<Vec<_>>>()?;
            let schedule_passes = interval_only_passes(intervals);
            Ok(intersect_windows(raw_windows, &schedule_passes))
        })
        .transpose()
}

/// Intersect every relay leg. An empty outer list has no path.
pub fn intersect_all(legs: &[Vec<AccessPass>]) -> Vec<AccessPass> {
    let interval_sets = legs.iter().map(|leg| intervals(leg)).collect::<Vec<_>>();
    interval_only_passes(intersect_all_interval_sets(&interval_sets))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::access::{AccessCharacterization, AccessPass},
        math::rng::SeededRng,
    };

    fn pass(start: f64, end: f64) -> AccessPass {
        let interval = EphemerisInterval::new(start, end).unwrap();
        let characterization =
            AccessCharacterization::new(0.5 * (start + end), 1000.0, Some(0.5)).unwrap();
        AccessPass::new(interval, Some(characterization)).unwrap()
    }

    fn edges(passes: &[AccessPass]) -> Vec<(f64, f64)> {
        passes
            .iter()
            .map(|pass| (pass.start_epoch_et(), pass.end_epoch_et()))
            .collect()
    }

    #[test]
    fn intersection_clears_stale_characterization() {
        let result = intersect_windows(&[pass(0.0, 10.0)], &[pass(5.0, 15.0)]);
        assert_eq!(edges(&result), vec![(5.0, 10.0)]);
        assert!(result[0].characterization().is_none());
        assert_eq!(result[0].duration_s(), 5.0);
    }

    #[test]
    fn schedule_lift_is_fallible() {
        assert!(schedule_gate_windows(&[pass(0.0, 10.0)], Some(&[(4.0, 4.0)])).is_err());
        assert_eq!(
            edges(
                &schedule_gate_windows(&[pass(0.0, 10.0)], Some(&[(2.0, 8.0)]))
                    .unwrap()
                    .unwrap()
            ),
            vec![(2.0, 8.0)]
        );
    }

    #[test]
    fn intersection_is_commutative_and_outputs_sorted_disjoint_intervals() {
        let mut rng = SeededRng::new(7);
        for _ in 0..128 {
            let mut left = Vec::new();
            let mut right = Vec::new();
            for collection in [&mut left, &mut right] {
                let mut cursor = 0.0;
                for _ in 0..8 {
                    cursor += rng.uniform_range(0.1, 3.0);
                    let end = cursor + rng.uniform_range(0.1, 5.0);
                    collection.push(pass(cursor, end));
                    cursor = end;
                }
            }
            let left_right = intersect_windows(&left, &right);
            let right_left = intersect_windows(&right, &left);
            assert_eq!(edges(&left_right), edges(&right_left));
            assert!(left_right.iter().all(|pass| pass.duration_s() > 0.0));
            assert!(
                left_right
                    .windows(2)
                    .all(|pair| { pair[0].end_epoch_et() <= pair[1].start_epoch_et() })
            );
        }
    }
}
