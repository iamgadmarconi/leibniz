/// Automatic flyby sequence enumeration and pruning.
use crate::{dynamics::transfers::budget::TransferWorkBudget, runtime::errors::LeibnizResult};

/// Specification of a flyby sequence.
///
/// `body_indices` maps into the ephemeris table array: index 0 is the
/// departure body, index N+1 is the arrival body, and indices 1..N are
/// the flyby bodies.
#[derive(Debug, Clone)]
pub struct SequenceSpec {
    /// Indices into the ephemeris table array for each body in the sequence.
    /// Length = N_flybys + 2 (departure, flyby_1, ..., flyby_N, arrival).
    pub body_indices: Vec<usize>,
}

impl SequenceSpec {
    pub fn n_flybys(&self) -> usize {
        if self.body_indices.len() < 2 {
            0
        } else {
            self.body_indices.len() - 2
        }
    }

    pub fn n_legs(&self) -> usize {
        if self.body_indices.len() < 2 {
            0
        } else {
            self.body_indices.len() - 1
        }
    }
}

/// Configuration for sequence enumeration.
#[derive(Debug, Clone)]
pub struct EnumerationConfig {
    /// Index of the departure body in the ephemeris table.
    pub departure_idx: usize,
    /// Index of the arrival body in the ephemeris table.
    pub arrival_idx: usize,
    /// Indices of candidate flyby bodies in the ephemeris table.
    pub flyby_candidates: Vec<usize>,
    /// Maximum number of flybys.
    pub max_flybys: usize,
    /// Allow consecutive identical flybys (resonant orbits).
    pub allow_resonant: bool,
}

/// Enumerate all valid flyby sequences up to `max_flybys`.
///
/// Returns a list of `SequenceSpec` for each candidate sequence.
pub fn enumerate_sequences(config: &EnumerationConfig) -> LeibnizResult<Vec<SequenceSpec>> {
    let result_upper_bound = TransferWorkBudget::default().checked_sequence_result_upper_bound(
        &config.departure_idx,
        &config.arrival_idx,
        &config.flyby_candidates,
        config.max_flybys,
        config.allow_resonant,
    )?;
    let mut results = Vec::with_capacity(result_upper_bound);

    // Direct transfer (no flybys)
    results.push(SequenceSpec {
        body_indices: vec![config.departure_idx, config.arrival_idx],
    });

    // Arrival candidates are never legal flybys. Filter them once so an
    // accepted request with a large pruned tail cannot multiply raw-axis
    // scans at every recursive node.
    let recurrent_candidates = config
        .flyby_candidates
        .iter()
        .copied()
        .filter(|candidate| *candidate != config.arrival_idx)
        .collect::<Vec<_>>();

    // Enumerate sequences with 1..max_flybys flybys
    let mut current = Vec::new();
    enumerate_recursive(
        config,
        &recurrent_candidates,
        &mut current,
        config.max_flybys,
        &mut results,
    );

    Ok(results)
}

fn enumerate_recursive(
    config: &EnumerationConfig,
    candidates: &[usize],
    current: &mut Vec<usize>,
    remaining: usize,
    results: &mut Vec<SequenceSpec>,
) {
    if remaining == 0 {
        return;
    }

    for &candidate in candidates {
        // Skip consecutive identical flybys unless resonant is allowed
        if !config.allow_resonant {
            if let Some(&last) = current.last()
                && last == candidate
            {
                continue;
            }
            if current.is_empty() && candidate == config.departure_idx {
                continue;
            }
        }

        current.push(candidate);

        // Build the full sequence: departure -> current flybys -> arrival
        let mut body_indices = Vec::with_capacity(current.len() + 2);
        body_indices.push(config.departure_idx);
        body_indices.extend_from_slice(current);
        body_indices.push(config.arrival_idx);
        results.push(SequenceSpec { body_indices });

        // Recurse for more flybys
        if remaining > 1 {
            enumerate_recursive(config, candidates, current, remaining - 1, results);
        }

        current.pop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::transfers::MAX_TRANSFER_RECURSION_DEPTH;

    #[test]
    fn rejects_limit_plus_one_before_sequence_recursion() {
        let error = enumerate_sequences(&EnumerationConfig {
            departure_idx: 0,
            arrival_idx: 1,
            flyby_candidates: Vec::new(),
            max_flybys: MAX_TRANSFER_RECURSION_DEPTH + 1,
            allow_resonant: false,
        })
        .expect_err("unbounded sequence depth must fail before recursion");

        assert!(error.to_string().contains("supported limit"));
    }

    #[test]
    fn enumerates_direct_transfer() {
        let config = EnumerationConfig {
            departure_idx: 0,
            arrival_idx: 1,
            flyby_candidates: vec![],
            max_flybys: 3,
            allow_resonant: false,
        };
        let seqs = enumerate_sequences(&config).expect("bounded sequence search should succeed");
        assert_eq!(seqs.len(), 1); // just the direct transfer
        assert_eq!(seqs[0].body_indices, vec![0, 1]);
    }

    #[test]
    fn enumerates_single_flyby_sequences() {
        let config = EnumerationConfig {
            departure_idx: 0,             // Earth
            arrival_idx: 3,               // Jupiter
            flyby_candidates: vec![1, 2], // Venus, Mars
            max_flybys: 1,
            allow_resonant: false,
        };
        let seqs = enumerate_sequences(&config).expect("bounded sequence search should succeed");
        // Direct + E-V-J + E-M-J
        assert_eq!(seqs.len(), 3);
    }

    #[test]
    fn enumerates_two_flyby_sequences() {
        let config = EnumerationConfig {
            departure_idx: 0,
            arrival_idx: 3,
            flyby_candidates: vec![1, 2], // Venus, Mars
            max_flybys: 2,
            allow_resonant: false,
        };
        let seqs = enumerate_sequences(&config).expect("bounded sequence search should succeed");
        // Direct: 1
        // 1 flyby: E-V-J, E-M-J = 2
        // 2 flybys (no consecutive identical):
        //   E-V-M-J, E-M-V-J = 2
        assert_eq!(seqs.len(), 5);
    }

    #[test]
    fn allows_resonant_sequences() {
        let config = EnumerationConfig {
            departure_idx: 0,
            arrival_idx: 3,
            flyby_candidates: vec![1], // only Venus
            max_flybys: 2,
            allow_resonant: true,
        };
        let seqs = enumerate_sequences(&config).expect("bounded sequence search should succeed");
        // Direct: 1
        // 1 flyby: E-V-J = 1
        // 2 flybys: E-V-V-J = 1
        assert_eq!(seqs.len(), 3);
    }

    #[test]
    fn non_resonant_preflight_accounts_for_alternating_sequences() {
        let seqs = enumerate_sequences(&EnumerationConfig {
            departure_idx: 0,
            arrival_idx: 3,
            flyby_candidates: vec![1, 2],
            max_flybys: 16,
            allow_resonant: false,
        })
        .expect("two non-resonant candidates have only alternating sequences");

        assert_eq!(seqs.len(), 33);
    }

    #[test]
    fn preflight_accounts_for_departure_and_arrival_pruning() {
        let seqs = enumerate_sequences(&EnumerationConfig {
            departure_idx: 0,
            arrival_idx: 2,
            flyby_candidates: vec![0, 1, 2],
            max_flybys: 16,
            allow_resonant: false,
        })
        .expect("pruned candidates leave one alternating sequence per depth");

        assert_eq!(seqs.len(), 17);
    }

    #[test]
    fn multiplicity_aware_preflight_does_not_exponentiate_worst_case_fanout() {
        let mut candidates = vec![1];
        candidates.extend(std::iter::repeat_n(2, 100));
        let seqs = enumerate_sequences(&EnumerationConfig {
            departure_idx: 9,
            arrival_idx: 10,
            flyby_candidates: candidates,
            max_flybys: 3,
            allow_resonant: false,
        })
        .expect("frequency-aware dynamic programming should match retained duplicate sequences");

        assert_eq!(seqs.len(), 10_402);
    }
}
