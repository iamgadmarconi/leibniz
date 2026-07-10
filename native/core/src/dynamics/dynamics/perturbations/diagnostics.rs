use std::collections::{HashMap, HashSet};

use crate::{
    dynamics::dynamics::AccelDiagnosticsProvider,
    environment::atmosphere::DensityProvenance,
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone)]
pub struct AccelTermSample {
    pub term_id: String,
    pub accel: [f64; 3],
    pub density_provenance: Option<DensityProvenance>,
}

impl AccelTermSample {
    pub fn new(term_id: impl Into<String>, accel: [f64; 3]) -> Self {
        Self {
            term_id: term_id.into(),
            accel,
            density_provenance: None,
        }
    }

    pub fn with_density_provenance(mut self, provenance: Option<DensityProvenance>) -> Self {
        self.density_provenance = provenance;
        self
    }
}

pub(crate) trait DiagnosticVectorSample {
    fn into_parts(self) -> (String, [f64; 3], Option<DensityProvenance>);
}

impl DiagnosticVectorSample for AccelTermSample {
    fn into_parts(self) -> (String, [f64; 3], Option<DensityProvenance>) {
        (self.term_id, self.accel, self.density_provenance)
    }
}

#[derive(Debug, Clone, Default)]
pub struct AccelDiagnostics {
    sample_times: Vec<f64>,
    term_ids: Vec<String>,
    values_flat: Vec<f64>,
    /// Sample-major, term-major provenance aligned with `values_flat` triplets.
    density_provenance: Vec<Option<DensityProvenance>>,
}

pub const MAX_VECTOR_DIAGNOSTIC_TERMS: usize = 1_000;
pub const MAX_VECTOR_DIAGNOSTIC_VECTORS: usize = 1_000_000;
/// Acceleration-channel name for the shared vector limit.
pub const MAX_ACCEL_DIAGNOSTIC_VECTORS: usize = MAX_VECTOR_DIAGNOSTIC_VECTORS;
pub const MAX_ACCEL_DIAGNOSTIC_BATCH_ENTRIES: usize = 1_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AccelDiagnosticsShape {
    vector_count: usize,
}

impl AccelDiagnosticsShape {
    pub fn new(
        sample_count: usize,
        term_count: usize,
        scalar_count: usize,
        provenance_count: usize,
    ) -> LeibnizResult<Self> {
        let vector_count = validate_diagnostic_shape(
            "acceleration",
            sample_count,
            term_count,
            scalar_count,
            provenance_count,
        )?;
        Ok(Self { vector_count })
    }

    pub const fn vector_count(self) -> usize {
        self.vector_count
    }
}

pub(crate) fn validate_diagnostic_shape(
    channel: &str,
    sample_count: usize,
    term_count: usize,
    scalar_count: usize,
    provenance_count: usize,
) -> LeibnizResult<usize> {
    if sample_count == 0 && term_count == 0 && scalar_count == 0 && provenance_count == 0 {
        return Ok(0);
    }
    if sample_count == 0 || term_count == 0 {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostics must be either wholly empty or contain samples and terms"
        )));
    }
    if sample_count > crate::dynamics::propagation::MAX_DIAGNOSTIC_POINTS {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic sample count {sample_count} exceeds ceiling {}",
            crate::dynamics::propagation::MAX_DIAGNOSTIC_POINTS
        )));
    }
    validate_diagnostic_term_count(channel, term_count)?;
    let vector_count = sample_count.checked_mul(term_count).ok_or_else(|| {
        LeibnizError::validation(format!("{channel} diagnostic vector-count overflow"))
    })?;
    if vector_count > MAX_VECTOR_DIAGNOSTIC_VECTORS {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic vector count {vector_count} exceeds ceiling {MAX_VECTOR_DIAGNOSTIC_VECTORS}"
        )));
    }
    let expected_scalars = vector_count.checked_mul(3).ok_or_else(|| {
        LeibnizError::validation(format!("{channel} diagnostic scalar-count overflow"))
    })?;
    if scalar_count != expected_scalars {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic values have {scalar_count} scalars, expected {expected_scalars}"
        )));
    }
    if provenance_count != 0 && provenance_count != vector_count {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic density provenance has {provenance_count} entries, expected {vector_count}"
        )));
    }
    Ok(vector_count)
}

fn validate_diagnostic_term_count(channel: &str, term_count: usize) -> LeibnizResult<()> {
    if term_count > MAX_VECTOR_DIAGNOSTIC_TERMS {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic term count {term_count} exceeds ceiling {MAX_VECTOR_DIAGNOSTIC_TERMS}"
        )));
    }
    Ok(())
}

impl AccelDiagnostics {
    pub fn try_new(
        sample_times: Vec<f64>,
        term_ids: Vec<String>,
        values_flat: Vec<f64>,
        density_provenance: Vec<Option<DensityProvenance>>,
    ) -> LeibnizResult<Self> {
        let diagnostics = Self {
            sample_times,
            term_ids,
            values_flat,
            density_provenance,
        };
        diagnostics.validate()?;
        Ok(diagnostics)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let shape = AccelDiagnosticsShape::new(
            self.sample_times.len(),
            self.term_ids.len(),
            self.values_flat.len(),
            self.density_provenance.len(),
        )?;
        if shape.vector_count() == 0 {
            return Ok(());
        }
        if self.sample_times.iter().any(|time| !time.is_finite())
            || self
                .sample_times
                .windows(2)
                .any(|window| window[1] <= window[0])
        {
            return Err(LeibnizError::validation(
                "acceleration diagnostic sample times must be finite and strictly increasing",
            ));
        }
        let mut unique_terms = HashSet::with_capacity(self.term_ids.len());
        if let Some(term_id) = self.term_ids.iter().find(|term_id| {
            term_id.is_empty()
                || term_id.trim() != term_id.as_str()
                || !unique_terms.insert(term_id.as_str())
        }) {
            return Err(LeibnizError::validation(format!(
                "acceleration diagnostic term ids must be non-empty, trimmed, and unique, got '{term_id}'"
            )));
        }
        if self.values_flat.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "acceleration diagnostic values must contain only finite scalars",
            ));
        }
        Ok(())
    }

    pub fn sample_times(&self) -> &[f64] {
        &self.sample_times
    }

    pub fn term_ids(&self) -> &[String] {
        &self.term_ids
    }

    pub fn values_flat(&self) -> &[f64] {
        &self.values_flat
    }

    pub fn density_provenance(&self) -> &[Option<DensityProvenance>] {
        &self.density_provenance
    }

    pub fn into_parts(
        self,
    ) -> (
        Vec<f64>,
        Vec<String>,
        Vec<f64>,
        Vec<Option<DensityProvenance>>,
    ) {
        (
            self.sample_times,
            self.term_ids,
            self.values_flat,
            self.density_provenance,
        )
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AccelDiagnosticsBatchBudget;

impl AccelDiagnosticsBatchBudget {
    pub fn validate_entry_count(self, entry_count: usize) -> LeibnizResult<()> {
        if entry_count > MAX_ACCEL_DIAGNOSTIC_BATCH_ENTRIES {
            return Err(LeibnizError::validation(format!(
                "acceleration diagnostic batch has {entry_count} entries, exceeding ceiling {MAX_ACCEL_DIAGNOSTIC_BATCH_ENTRIES}"
            )));
        }
        Ok(())
    }

    pub fn validate(self, diagnostics: &[Option<AccelDiagnostics>]) -> LeibnizResult<()> {
        self.validate_entry_count(diagnostics.len())?;
        for item in diagnostics.iter().flatten() {
            item.validate()?;
        }
        self.validate_vector_counts(diagnostics.iter().map(|item| {
            item.as_ref()
                .map_or(0, |item| item.sample_times.len() * item.term_ids.len())
        }))
        .map(drop)
    }

    pub fn validate_vector_counts<I>(self, vector_counts: I) -> LeibnizResult<usize>
    where
        I: IntoIterator<Item = usize>,
    {
        let mut entry_count = 0usize;
        let mut aggregate_vectors = 0usize;
        for vector_count in vector_counts {
            entry_count = entry_count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("acceleration diagnostic batch entry count overflow")
            })?;
            self.validate_entry_count(entry_count)?;
            if vector_count > MAX_ACCEL_DIAGNOSTIC_VECTORS {
                return Err(LeibnizError::validation(format!(
                    "acceleration diagnostic entry has {vector_count} vectors, exceeding ceiling {MAX_ACCEL_DIAGNOSTIC_VECTORS}"
                )));
            }
            aggregate_vectors = aggregate_vectors.checked_add(vector_count).ok_or_else(|| {
                LeibnizError::validation("acceleration diagnostic batch work overflow")
            })?;
        }
        if aggregate_vectors > MAX_ACCEL_DIAGNOSTIC_VECTORS {
            return Err(LeibnizError::validation(format!(
                "acceleration diagnostic batch has {aggregate_vectors} vectors, exceeding ceiling {MAX_ACCEL_DIAGNOSTIC_VECTORS}"
            )));
        }
        Ok(aggregate_vectors)
    }
}

pub(crate) struct CollectedVectorDiagnostics {
    pub sample_times: Vec<f64>,
    pub term_ids: Vec<String>,
    pub values_flat: Vec<f64>,
    pub density_provenance: Vec<Option<DensityProvenance>>,
}

pub(crate) fn validate_diagnostic_query(
    channel: &str,
    t: f64,
    state: &[f64],
    expected_dim: usize,
) -> LeibnizResult<()> {
    if !t.is_finite() {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic query time must be finite, got {t}"
        )));
    }
    if expected_dim == 0 {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic state dimension must be greater than zero"
        )));
    }
    if state.len() != expected_dim {
        return Err(LeibnizError::dimension_mismatch(
            format!("{channel} diagnostic state"),
            expected_dim,
            state.len(),
        ));
    }
    if let Some((component, value)) = state
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic state[{component}] is non-finite at time {t}: {value}"
        )));
    }
    Ok(())
}

pub(crate) fn validate_diagnostic_vector(
    channel: &str,
    term_id: &str,
    t: f64,
    value: [f64; 3],
) -> LeibnizResult<()> {
    if let Some((component, value)) = value
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::runtime(format!(
            "{channel} diagnostic term '{term_id}' component[{component}] is non-finite at time {t}: {value}"
        )));
    }
    Ok(())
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

pub(crate) fn collect_vector_diagnostics<S, F>(
    channel: &str,
    term_ids: Vec<String>,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
    mut evaluate: F,
) -> LeibnizResult<CollectedVectorDiagnostics>
where
    S: DiagnosticVectorSample,
    F: FnMut(f64, &[f64]) -> LeibnizResult<Vec<S>>,
{
    validate_diagnostic_term_count(channel, term_ids.len())?;
    if dim == 0 {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostics state dimension must be greater than zero"
        )));
    }
    if max_points == 0 {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostics max_points must be greater than zero"
        )));
    }
    let expected_state_values = sample_times.len().checked_mul(dim).ok_or_else(|| {
        LeibnizError::validation(format!(
            "{channel} diagnostics history dimensions overflow: {} rows * {dim} values",
            sample_times.len()
        ))
    })?;
    if sample_states_flat.len() != expected_state_values {
        return Err(LeibnizError::dimension_mismatch(
            format!("{channel} diagnostic state history"),
            expected_state_values,
            sample_states_flat.len(),
        ));
    }
    if let Some((sample_index, time)) = sample_times
        .iter()
        .copied()
        .enumerate()
        .find(|(_, time)| !time.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic sample time[{sample_index}] is non-finite: {time}"
        )));
    }
    if let Some((flat_index, value)) = sample_states_flat
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        let sample_index = flat_index / dim;
        let component = flat_index % dim;
        return Err(LeibnizError::validation(format!(
            "{channel} diagnostic state[{sample_index}][{component}] is non-finite at time {}: {value}",
            sample_times[sample_index]
        )));
    }

    let mut seen_terms = HashSet::with_capacity(term_ids.len());
    for (index, term_id) in term_ids.iter().enumerate() {
        if term_id.is_empty() || term_id.trim() != term_id {
            return Err(LeibnizError::validation(format!(
                "{channel} diagnostic declared term[{index}] must be non-empty and trimmed"
            )));
        }
        if !seen_terms.insert(term_id.as_str()) {
            return Err(LeibnizError::validation(format!(
                "{channel} diagnostics declared duplicate term '{term_id}' at index {index}"
            )));
        }
    }
    if term_ids.is_empty() {
        return Ok(CollectedVectorDiagnostics {
            sample_times: Vec::new(),
            term_ids,
            values_flat: Vec::new(),
            density_provenance: Vec::new(),
        });
    }
    let output_sample_count = sample_times.len().min(max_points);
    let vector_count = output_sample_count
        .checked_mul(term_ids.len())
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "{channel} diagnostic vector-count arithmetic overflow"
            ))
        })?;
    let value_capacity = vector_count.checked_mul(3).ok_or_else(|| {
        LeibnizError::validation(format!("{channel} diagnostics output dimensions overflow"))
    })?;
    validate_diagnostic_shape(
        channel,
        output_sample_count,
        term_ids.len(),
        value_capacity,
        vector_count,
    )?;

    let term_index: HashMap<&str, usize> = term_ids
        .iter()
        .enumerate()
        .map(|(index, term_id)| (term_id.as_str(), index))
        .collect();

    let indices = decimated_indices(sample_times.len(), max_points);
    let mut out_times = Vec::with_capacity(indices.len());
    let mut values_flat = Vec::with_capacity(value_capacity);
    let mut density_provenance = Vec::with_capacity(vector_count);

    for &sample_index in &indices {
        let t = sample_times[sample_index];
        let state = &sample_states_flat[sample_index * dim..(sample_index + 1) * dim];
        let terms = evaluate(t, state).map_err(|error| {
            LeibnizError::runtime(format!(
                "{channel} diagnostics provider failed at sample index {sample_index}, time {t}: {error}"
            ))
        })?;
        let mut row: Vec<Option<([f64; 3], Option<DensityProvenance>)>> =
            (0..term_ids.len()).map(|_| None).collect();

        for term in terms {
            let (term_id, value, provenance) = term.into_parts();
            let Some(&index) = term_index.get(term_id.as_str()) else {
                return Err(LeibnizError::runtime(format!(
                    "{channel} diagnostics emitted unknown term '{term_id}' at sample index {sample_index}, time {t}"
                )));
            };
            if row[index].is_some() {
                return Err(LeibnizError::runtime(format!(
                    "{channel} diagnostics emitted duplicate term '{term_id}' at sample index {sample_index}, time {t}"
                )));
            }
            validate_diagnostic_vector(channel, &term_id, t, value)?;
            row[index] = Some((value, provenance));
        }

        for (index, value) in row.into_iter().enumerate() {
            let Some((value, provenance)) = value else {
                return Err(LeibnizError::runtime(format!(
                    "{channel} diagnostics omitted declared term '{}' at sample index {sample_index}, time {t}",
                    term_ids[index]
                )));
            };
            values_flat.extend_from_slice(&value);
            density_provenance.push(provenance);
        }
        out_times.push(t);
    }

    Ok(CollectedVectorDiagnostics {
        sample_times: out_times,
        term_ids,
        values_flat,
        density_provenance,
    })
}

/// Sample acceleration-term diagnostics from a dynamics model along a trajectory.
pub(crate) fn collect_accel_diagnostics(
    model: &dyn AccelDiagnosticsProvider,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> LeibnizResult<AccelDiagnostics> {
    let collected = collect_vector_diagnostics(
        "acceleration",
        model.declared_accel_terms()?,
        sample_times,
        sample_states_flat,
        dim,
        max_points,
        |t, state| model.accel_terms(t, state),
    )?;
    AccelDiagnostics::try_new(
        collected.sample_times,
        collected.term_ids,
        collected.values_flat,
        collected.density_provenance,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::dynamics::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel},
        environment::atmosphere::{DensityProvenance, DensitySource},
        runtime::errors::LeibnizResult,
    };

    #[test]
    fn acceleration_diagnostics_constructor_owns_shape_numeric_and_batch_invariants() {
        let valid = AccelDiagnostics::try_new(
            vec![0.0, 1.0],
            vec!["gravity".to_owned()],
            vec![0.0; 6],
            vec![None; 2],
        )
        .expect("canonical diagnostic shape should validate");
        AccelDiagnosticsBatchBudget
            .validate(&[Some(valid)])
            .expect("bounded diagnostic batch should validate");

        assert!(
            AccelDiagnostics::try_new(
                vec![0.0, 1.0],
                vec!["gravity".to_owned()],
                vec![0.0; 5],
                Vec::new(),
            )
            .is_err()
        );
        assert!(
            AccelDiagnostics::try_new(
                vec![0.0, 0.0],
                vec!["gravity".to_owned()],
                vec![0.0; 6],
                Vec::new(),
            )
            .is_err()
        );
        assert!(
            AccelDiagnostics::try_new(
                vec![0.0],
                vec!["gravity".to_owned(), "gravity".to_owned()],
                vec![0.0; 6],
                Vec::new(),
            )
            .is_err()
        );
        assert!(
            AccelDiagnostics::try_new(
                vec![0.0],
                vec!["gravity".to_owned()],
                vec![f64::NAN, 0.0, 0.0],
                Vec::new(),
            )
            .is_err()
        );
        assert!(
            AccelDiagnosticsBatchBudget
                .validate_entry_count(MAX_ACCEL_DIAGNOSTIC_BATCH_ENTRIES + 1)
                .is_err()
        );
        assert!(
            AccelDiagnosticsBatchBudget
                .validate_vector_counts([MAX_ACCEL_DIAGNOSTIC_VECTORS, 1])
                .is_err(),
            "aggregate vector work must fail without materializing diagnostic buffers"
        );
    }

    #[derive(Clone, Copy)]
    enum Fault {
        None,
        DuplicateDeclaration,
        UnknownTerm,
        DuplicateTerm,
        MissingTerm,
        NonFiniteTerm,
    }

    struct DummyBase {
        context: DynamicsContext,
        fault: Fault,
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
        fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
            if matches!(self.fault, Fault::DuplicateDeclaration) {
                return Ok(vec!["base.custom".into(), "base.custom".into()]);
            }
            Ok(vec!["base.custom".into(), "base.secondary".into()])
        }

        fn accel_terms(&self, _t: f64, _y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
            let primary = AccelTermSample::new("base.custom", [1.0, 0.0, 0.0])
                .with_density_provenance(Some(DensityProvenance::Fallback {
                    requested: DensitySource::Nrlmsis21,
                    source: DensitySource::Exponential,
                    reason: "test fallback".to_string(),
                }));
            let terms = match self.fault {
                Fault::None | Fault::DuplicateDeclaration => vec![
                    primary,
                    AccelTermSample::new("base.secondary", [0.5, 0.0, 0.0]),
                ],
                Fault::UnknownTerm => vec![
                    primary,
                    AccelTermSample::new("base.unknown", [0.5, 0.0, 0.0]),
                ],
                Fault::DuplicateTerm => vec![
                    primary,
                    AccelTermSample::new("base.custom", [0.5, 0.0, 0.0]),
                ],
                Fault::MissingTerm => vec![primary],
                Fault::NonFiniteTerm => vec![
                    primary,
                    AccelTermSample::new("base.secondary", [f64::NAN, 0.0, 0.0]),
                ],
            };
            Ok(terms)
        }
    }

    fn provider(fault: Fault) -> DummyBase {
        DummyBase {
            context: DynamicsContext::inertial_translational(
                crate::environment::frames::InertialAxes::J2000,
            ),
            fault,
        }
    }

    #[test]
    fn diagnostics_preserve_unique_term_order_provenance_and_endpoints() {
        let diagnostics = collect_accel_diagnostics(
            &provider(Fault::None),
            &[0.0, 1.0, 2.0, 3.0],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            ],
            6,
            3,
        )
        .expect("valid diagnostics should collect");
        assert_eq!(diagnostics.sample_times, vec![0.0, 1.0, 3.0]);
        assert_eq!(
            diagnostics.term_ids,
            vec!["base.custom".to_string(), "base.secondary".to_string()]
        );
        assert_eq!(
            diagnostics.values_flat.len(),
            diagnostics.sample_times.len() * diagnostics.term_ids.len() * 3
        );
        assert_eq!(diagnostics.values_flat[0], 1.0);
        assert_eq!(diagnostics.values_flat[3], 0.5);
        assert_eq!(diagnostics.density_provenance.len(), 6);
        assert!(
            diagnostics
                .density_provenance
                .iter()
                .step_by(2)
                .all(|provenance| matches!(
                    provenance,
                    Some(DensityProvenance::Fallback {
                        requested: DensitySource::Nrlmsis21,
                        source: DensitySource::Exponential,
                        ..
                    })
                ))
        );
    }

    #[test]
    fn collect_accel_diagnostics_rejects_ragged_unknown_duplicate_missing_or_nonfinite_terms() {
        let ragged =
            collect_accel_diagnostics(&provider(Fault::None), &[0.0, 1.0], &[0.0; 11], 6, 2)
                .expect_err("ragged state rows must fail");
        assert!(ragged.to_string().contains("state history"));

        for (fault, expected) in [
            (Fault::DuplicateDeclaration, "declared duplicate term"),
            (Fault::UnknownTerm, "unknown term"),
            (Fault::DuplicateTerm, "emitted duplicate term"),
            (Fault::MissingTerm, "omitted declared term"),
            (Fault::NonFiniteTerm, "non-finite"),
        ] {
            let error = collect_accel_diagnostics(&provider(fault), &[42.0], &[0.0; 6], 6, 1)
                .expect_err("malformed diagnostic terms must fail");
            assert!(
                error.to_string().contains(expected),
                "expected '{expected}' in {error}"
            );
        }
    }

    #[test]
    fn collect_accel_diagnostics_rejects_nonfinite_time_or_state() {
        let nonfinite_time =
            collect_accel_diagnostics(&provider(Fault::None), &[f64::NAN], &[0.0; 6], 6, 1)
                .expect_err("non-finite time must fail");
        assert!(nonfinite_time.to_string().contains("sample time[0]"));

        let mut state = [0.0; 6];
        state[4] = f64::INFINITY;
        let nonfinite_state =
            collect_accel_diagnostics(&provider(Fault::None), &[7.0], &state, 6, 1)
                .expect_err("non-finite state must fail");
        assert!(nonfinite_state.to_string().contains("state[0][4]"));
    }
}
