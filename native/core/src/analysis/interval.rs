//! Neutral interval value and set algebra shared by access and comms.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// A finite, strictly ordered interval on the ephemeris time axis.
///
/// Bounds are private so a reversed, empty, or non-finite interval cannot be
/// represented after construction. Access-specific characterization lives in
/// `analysis::access::AccessPass`, not in this neutral value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EphemerisInterval {
    start_epoch_et: f64,
    end_epoch_et: f64,
}

impl EphemerisInterval {
    /// Construct a finite interval with `start_epoch_et < end_epoch_et`.
    pub fn new(start_epoch_et: f64, end_epoch_et: f64) -> LeibnizResult<Self> {
        if !start_epoch_et.is_finite() || !end_epoch_et.is_finite() {
            return Err(LeibnizError::validation(
                "ephemeris interval bounds must be finite",
            ));
        }
        if start_epoch_et >= end_epoch_et {
            return Err(LeibnizError::validation(format!(
                "ephemeris interval requires start < end, got [{start_epoch_et}, {end_epoch_et}]"
            )));
        }
        Ok(Self {
            start_epoch_et,
            end_epoch_et,
        })
    }

    pub fn start_epoch_et(self) -> f64 {
        self.start_epoch_et
    }

    pub fn end_epoch_et(self) -> f64 {
        self.end_epoch_et
    }

    pub fn duration_s(self) -> f64 {
        self.end_epoch_et - self.start_epoch_et
    }

    pub fn contains(self, epoch_et: f64) -> bool {
        epoch_et.is_finite() && epoch_et >= self.start_epoch_et && epoch_et <= self.end_epoch_et
    }

    pub fn intersection(self, other: Self) -> Option<Self> {
        let start = self.start_epoch_et.max(other.start_epoch_et);
        let end = self.end_epoch_et.min(other.end_epoch_et);
        (start < end).then_some(Self {
            start_epoch_et: start,
            end_epoch_et: end,
        })
    }
}

/// Sort and coalesce strictly overlapping intervals.
///
/// Touching endpoints remain separate because their intersection has zero
/// duration and access windows use closed endpoints only for point sampling.
pub fn coalesce_intervals(intervals: &[EphemerisInterval]) -> Vec<EphemerisInterval> {
    coalesce(intervals, false)
}

/// Sort and coalesce intervals whose bounds overlap or touch exactly.
pub fn coalesce_connected_intervals(intervals: &[EphemerisInterval]) -> Vec<EphemerisInterval> {
    coalesce(intervals, true)
}

fn coalesce(intervals: &[EphemerisInterval], merge_touching: bool) -> Vec<EphemerisInterval> {
    let mut sorted = intervals.to_vec();
    sorted.sort_by(|left, right| {
        left.start_epoch_et
            .total_cmp(&right.start_epoch_et)
            .then_with(|| left.end_epoch_et.total_cmp(&right.end_epoch_et))
    });
    let mut result: Vec<EphemerisInterval> = Vec::with_capacity(sorted.len());
    for interval in sorted {
        match result.last_mut() {
            Some(last)
                if interval.start_epoch_et < last.end_epoch_et
                    || (merge_touching && interval.start_epoch_et == last.end_epoch_et) =>
            {
                last.end_epoch_et = last.end_epoch_et.max(interval.end_epoch_et);
            }
            _ => result.push(interval),
        }
    }
    result
}

/// Intersect two interval sets after coalescing each input.
pub fn intersect_interval_sets(
    left: &[EphemerisInterval],
    right: &[EphemerisInterval],
) -> Vec<EphemerisInterval> {
    let left = coalesce_intervals(left);
    let right = coalesce_intervals(right);
    let mut result = Vec::new();
    let (mut left_index, mut right_index) = (0, 0);
    while left_index < left.len() && right_index < right.len() {
        let left_interval = left[left_index];
        let right_interval = right[right_index];
        if let Some(intersection) = left_interval.intersection(right_interval) {
            result.push(intersection);
        }
        match left_interval
            .end_epoch_et
            .total_cmp(&right_interval.end_epoch_et)
        {
            std::cmp::Ordering::Less => left_index += 1,
            std::cmp::Ordering::Greater => right_index += 1,
            std::cmp::Ordering::Equal => {
                left_index += 1;
                right_index += 1;
            }
        }
    }
    result
}

/// Intersect every interval set. An empty outer list has no interval.
pub fn intersect_all_interval_sets(
    interval_sets: &[Vec<EphemerisInterval>],
) -> Vec<EphemerisInterval> {
    let Some((first, rest)) = interval_sets.split_first() else {
        return Vec::new();
    };
    let mut result = coalesce_intervals(first);
    for intervals in rest {
        result = intersect_interval_sets(&result, intervals);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    struct DeterministicGenerator(u64);

    impl DeterministicGenerator {
        fn next_u64(&mut self) -> u64 {
            let mut value = self.0;
            value ^= value << 13;
            value ^= value >> 7;
            value ^= value << 17;
            self.0 = value;
            value
        }

        fn interval_set(&mut self) -> Vec<EphemerisInterval> {
            let count = (self.next_u64() % 9) as usize;
            (0..count)
                .map(|_| {
                    let start = (self.next_u64() % 200) as f64;
                    let duration = (self.next_u64() % 40 + 1) as f64;
                    interval(start, start + duration)
                })
                .collect()
        }
    }

    fn interval(start: f64, end: f64) -> EphemerisInterval {
        EphemerisInterval::new(start, end).expect("test interval should be valid")
    }

    #[test]
    fn interval_rejects_invalid_bounds() {
        for (start, end) in [
            (0.0, 0.0),
            (1.0, 0.0),
            (f64::NAN, 1.0),
            (0.0, f64::INFINITY),
        ] {
            assert!(EphemerisInterval::new(start, end).is_err());
        }
    }

    #[test]
    fn algebra_is_sorted_disjoint_and_drops_touching_intersections() {
        let left = vec![interval(20.0, 30.0), interval(0.0, 10.0)];
        let right = vec![interval(5.0, 20.0), interval(22.0, 25.0)];
        assert_eq!(
            intersect_interval_sets(&left, &right),
            vec![interval(5.0, 10.0), interval(22.0, 25.0)]
        );
    }

    #[test]
    fn seeded_property_suite() {
        let mut generator = DeterministicGenerator(0x5eed_c0de_1a2b_3c4d);
        for case_index in 0..100 {
            let left = generator.interval_set();
            let right = generator.interval_set();
            let third = generator.interval_set();
            let left_normalized = coalesce_intervals(&left);
            let right_normalized = coalesce_intervals(&right);
            let intersection = intersect_interval_sets(&left, &right);

            assert_eq!(
                intersection,
                intersect_interval_sets(&right, &left),
                "case {case_index}: intersection must be commutative"
            );
            assert_eq!(
                intersect_interval_sets(&left, &left),
                left_normalized,
                "case {case_index}: intersection must be idempotent"
            );
            assert!(
                intersect_interval_sets(&left, &[]).is_empty()
                    && intersect_interval_sets(&[], &right).is_empty(),
                "case {case_index}: the empty set must absorb intersection"
            );
            assert!(
                intersection.iter().all(|candidate| {
                    left_normalized.iter().any(|source| {
                        source.start_epoch_et() <= candidate.start_epoch_et()
                            && source.end_epoch_et() >= candidate.end_epoch_et()
                    }) && right_normalized.iter().any(|source| {
                        source.start_epoch_et() <= candidate.start_epoch_et()
                            && source.end_epoch_et() >= candidate.end_epoch_et()
                    })
                }),
                "case {case_index}: every intersection must be a subset of both inputs"
            );

            let intersection_duration: f64 =
                intersection.iter().map(|item| item.duration_s()).sum();
            let left_duration: f64 = left_normalized.iter().map(|item| item.duration_s()).sum();
            let right_duration: f64 = right_normalized.iter().map(|item| item.duration_s()).sum();
            assert!(
                intersection_duration <= left_duration.min(right_duration),
                "case {case_index}: intersection duration exceeds an input"
            );
            assert!(
                intersection.iter().all(|item| item.duration_s() > 0.0)
                    && intersection.windows(2).all(|pair| {
                        pair[0].start_epoch_et() < pair[1].start_epoch_et()
                            && pair[0].end_epoch_et() <= pair[1].start_epoch_et()
                    }),
                "case {case_index}: output must be sorted, disjoint, and positive"
            );

            let left_associated = intersect_interval_sets(&intersection, &third);
            let right_associated =
                intersect_interval_sets(&left, &intersect_interval_sets(&right, &third));
            assert_eq!(
                left_associated, right_associated,
                "case {case_index}: pairwise intersection must be associative"
            );
            assert_eq!(
                intersect_all_interval_sets(&[left, right, third]),
                left_associated,
                "case {case_index}: intersect_all must match nested pairwise intersection"
            );
        }
    }
}
