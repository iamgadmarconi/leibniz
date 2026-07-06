use std::collections::{HashMap, HashSet};

use crate::dynamics::dynamics::AccelDiagnosticsProvider;

#[derive(Debug, Clone)]
pub struct AccelTermSample {
    pub term_id: String,
    pub accel: [f64; 3],
}

impl AccelTermSample {
    pub fn new(term_id: impl Into<String>, accel: [f64; 3]) -> Self {
        Self {
            term_id: term_id.into(),
            accel,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct AccelDiagnostics {
    pub sample_times: Vec<f64>,
    pub term_ids: Vec<String>,
    pub values_flat: Vec<f64>,
}

/// Select up to `max_points` evenly-spaced indices from `0..n`.
pub(crate) fn decimated_indices(n: usize, max_points: usize) -> Vec<usize> {
    if n == 0 {
        return Vec::new();
    }
    if max_points == 0 || n <= max_points {
        return (0..n).collect();
    }
    if max_points == 1 {
        return vec![0];
    }
    let mut out = Vec::with_capacity(max_points);
    let den = max_points - 1;
    for i in 0..max_points {
        let idx = i * (n - 1) / den;
        if out.last().copied() != Some(idx) {
            out.push(idx);
        }
    }
    out
}

/// Sample acceleration-term diagnostics from a dynamics model along a trajectory.
pub(crate) fn collect_accel_diagnostics(
    model: &dyn AccelDiagnosticsProvider,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> AccelDiagnostics {
    let n = sample_times
        .len()
        .min(sample_states_flat.len() / dim.max(1));
    if n == 0 {
        return AccelDiagnostics::default();
    }

    let mut declared = Vec::new();
    model.declare_accel_terms(&mut declared);
    let mut term_ids = Vec::new();
    let mut seen = HashSet::new();
    for id in declared {
        if seen.insert(id.clone()) {
            term_ids.push(id);
        }
    }
    if term_ids.is_empty() {
        return AccelDiagnostics::default();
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
        model.accel_terms(t, y, &mut terms);
        for term in &terms {
            if let Some(&j) = term_index.get(term.term_id.as_str()) {
                per_term[j][0] += term.accel[0];
                per_term[j][1] += term.accel[1];
                per_term[j][2] += term.accel[2];
            }
        }

        for a in &per_term {
            values_flat.push(a[0]);
            values_flat.push(a[1]);
            values_flat.push(a[2]);
        }
    }

    AccelDiagnostics {
        sample_times: out_times,
        term_ids,
        values_flat,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::dynamics::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel},
        runtime::errors::LeibnizResult,
    };

    struct DummyBase {
        context: DynamicsContext,
    }

    impl DynamicsModel for DummyBase {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }

        fn name(&self) -> &'static str {
            "dummy"
        }

        fn dim(&self) -> usize {
            6
        }

        fn context(&self) -> DynamicsContext {
            self.context
        }

        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = y[3];
            dy[1] = y[4];
            dy[2] = y[5];
            Ok(())
        }
    }

    impl AccelDiagnosticsProvider for DummyBase {
        fn declare_accel_terms(&self, out: &mut Vec<String>) {
            out.push("base.custom".to_string());
            out.push("base.custom".to_string());
        }

        fn accel_terms(&self, _t: f64, _y: &[f64], out: &mut Vec<AccelTermSample>) {
            out.push(AccelTermSample::new("base.custom", [1.0, 0.0, 0.0]));
            out.push(AccelTermSample::new("base.custom", [0.5, 0.0, 0.0]));
        }
    }

    #[test]
    fn diagnostics_deduplicate_term_ids_and_keep_endpoints() {
        let model = DummyBase {
            context: DynamicsContext::inertial_translational(),
        };
        let diagnostics = collect_accel_diagnostics(
            &model,
            &[0.0, 1.0, 2.0, 3.0],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            ],
            6,
            3,
        );
        assert_eq!(diagnostics.sample_times, vec![0.0, 1.0, 3.0]);
        assert_eq!(diagnostics.term_ids, vec!["base.custom".to_string()]);
        assert_eq!(
            diagnostics.values_flat.len(),
            diagnostics.sample_times.len() * 3
        );
        assert!((diagnostics.values_flat[0] - 1.5).abs() < 1e-12);
    }
}
