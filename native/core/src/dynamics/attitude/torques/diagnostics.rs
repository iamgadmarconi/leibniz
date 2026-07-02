use std::collections::{HashMap, HashSet};

use crate::dynamics::dynamics::perturbations::diagnostics::decimated_indices;

/// Torque diagnostics mirror of `perturbations::diagnostics` (same
/// sample-major values_flat layout, same decimation policy).
#[derive(Debug, Clone)]
pub struct TorqueTermSample {
    pub term_id: String,
    pub torque_nm: [f64; 3],
}

impl TorqueTermSample {
    pub fn new(term_id: impl Into<String>, torque_nm: [f64; 3]) -> Self {
        Self {
            term_id: term_id.into(),
            torque_nm,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct TorqueDiagnostics {
    pub sample_times: Vec<f64>,
    pub term_ids: Vec<String>,
    pub values_flat: Vec<f64>,
}

pub(crate) trait TorqueDiagnosticsProvider {
    fn declare_torque_terms(&self, out: &mut Vec<String>);
    fn torque_terms(&self, t: f64, y: &[f64], out: &mut Vec<TorqueTermSample>);
}

/// Sample torque-term diagnostics from a provider along a trajectory.
///
/// Structural mirror of
/// [`crate::dynamics::dynamics::perturbations::diagnostics::collect_accel_diagnostics`]:
/// declared term ids are deduplicated preserving order, sample points are
/// decimated evenly (endpoints included), `values_flat` is sample-major with
/// per-term contiguous `[tau_x, tau_y, tau_z]` triplets, samples with unknown
/// term ids are dropped, and duplicate-id samples accumulate additively.
pub(crate) fn collect_torque_diagnostics(
    provider: &dyn TorqueDiagnosticsProvider,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> TorqueDiagnostics {
    let n = sample_times
        .len()
        .min(sample_states_flat.len() / dim.max(1));
    if n == 0 {
        return TorqueDiagnostics::default();
    }

    let mut declared = Vec::new();
    provider.declare_torque_terms(&mut declared);
    let mut term_ids = Vec::new();
    let mut seen = HashSet::new();
    for id in declared {
        if seen.insert(id.clone()) {
            term_ids.push(id);
        }
    }
    if term_ids.is_empty() {
        return TorqueDiagnostics::default();
    }
    let term_index: HashMap<&str, usize> = term_ids
        .iter()
        .enumerate()
        .map(|(i, s)| (s.as_str(), i))
        .collect();

    let indices = decimated_indices(n, max_points);
    let mut out_times = Vec::with_capacity(indices.len());
    let mut values_flat = Vec::with_capacity(indices.len() * term_ids.len() * 3);
    let mut terms = Vec::new();

    for &i in &indices {
        let t = sample_times[i];
        let y = &sample_states_flat[i * dim..(i + 1) * dim];
        out_times.push(t);

        let mut per_term = vec![[0.0_f64; 3]; term_ids.len()];
        terms.clear();
        provider.torque_terms(t, y, &mut terms);
        for term in &terms {
            if let Some(&j) = term_index.get(term.term_id.as_str()) {
                per_term[j][0] += term.torque_nm[0];
                per_term[j][1] += term.torque_nm[1];
                per_term[j][2] += term.torque_nm[2];
            }
        }

        for tau in &per_term {
            values_flat.push(tau[0]);
            values_flat.push(tau[1]);
            values_flat.push(tau[2]);
        }
    }

    TorqueDiagnostics {
        sample_times: out_times,
        term_ids,
        values_flat,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Declares the same id twice and emits two additive samples for it.
    struct DuplicateTermProvider;

    impl TorqueDiagnosticsProvider for DuplicateTermProvider {
        fn declare_torque_terms(&self, out: &mut Vec<String>) {
            out.push("torque.a.0".to_string());
            out.push("torque.a.0".to_string());
        }

        fn torque_terms(&self, _t: f64, _y: &[f64], out: &mut Vec<TorqueTermSample>) {
            out.push(TorqueTermSample::new("torque.a.0", [1.0, 0.0, 0.0]));
            out.push(TorqueTermSample::new("torque.a.0", [0.5, 0.0, 0.0]));
        }
    }

    /// Declares nothing at all.
    struct EmptyProvider;

    impl TorqueDiagnosticsProvider for EmptyProvider {
        fn declare_torque_terms(&self, _out: &mut Vec<String>) {}

        fn torque_terms(&self, _t: f64, _y: &[f64], out: &mut Vec<TorqueTermSample>) {
            out.push(TorqueTermSample::new("torque.ghost.0", [9.0, 9.0, 9.0]));
        }
    }

    /// Declares one id but emits samples only for an undeclared id.
    struct UnknownIdProvider;

    impl TorqueDiagnosticsProvider for UnknownIdProvider {
        fn declare_torque_terms(&self, out: &mut Vec<String>) {
            out.push("torque.known.0".to_string());
        }

        fn torque_terms(&self, _t: f64, _y: &[f64], out: &mut Vec<TorqueTermSample>) {
            out.push(TorqueTermSample::new("torque.unknown.0", [9.0, 9.0, 9.0]));
        }
    }

    const STATES_FLAT_4X6: [f64; 24] = [0.0; 24];

    #[test]
    fn torque_diagnostics_deduplicate_term_ids_and_keep_endpoints() {
        let diagnostics = collect_torque_diagnostics(
            &DuplicateTermProvider,
            &[0.0, 1.0, 2.0, 3.0],
            &STATES_FLAT_4X6,
            6,
            3,
        );
        assert_eq!(diagnostics.sample_times, vec![0.0, 1.0, 3.0]);
        assert_eq!(diagnostics.term_ids, vec!["torque.a.0".to_string()]);
        assert_eq!(
            diagnostics.values_flat.len(),
            diagnostics.sample_times.len() * 3
        );
        assert!((diagnostics.values_flat[0] - 1.5).abs() < 1e-12);
    }

    #[test]
    fn torque_diagnostics_handle_empty_declarations_and_unknown_ids() {
        // No declared terms -> Default result.
        let empty = collect_torque_diagnostics(
            &EmptyProvider,
            &[0.0, 1.0, 2.0, 3.0],
            &STATES_FLAT_4X6,
            6,
            3,
        );
        assert!(empty.sample_times.is_empty());
        assert!(empty.term_ids.is_empty());
        assert!(empty.values_flat.is_empty());

        // Samples for undeclared ids are dropped; declared terms report zeros.
        let unknown = collect_torque_diagnostics(
            &UnknownIdProvider,
            &[0.0, 1.0, 2.0, 3.0],
            &STATES_FLAT_4X6,
            6,
            3,
        );
        assert_eq!(unknown.sample_times, vec![0.0, 1.0, 3.0]);
        assert_eq!(unknown.term_ids, vec!["torque.known.0".to_string()]);
        assert_eq!(unknown.values_flat, vec![0.0; 9]);
    }
}
