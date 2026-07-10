use crate::{
    dynamics::dynamics::perturbations::diagnostics::{
        DiagnosticVectorSample, collect_vector_diagnostics, validate_diagnostic_shape,
    },
    environment::atmosphere::DensityProvenance,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Torque diagnostics mirror of `perturbations::diagnostics` (same
/// sample-major values_flat layout, same decimation policy).
#[derive(Debug, Clone)]
pub struct TorqueTermSample {
    pub term_id: String,
    pub torque_nm: [f64; 3],
    pub density_provenance: Option<DensityProvenance>,
}

impl TorqueTermSample {
    pub fn new(term_id: impl Into<String>, torque_nm: [f64; 3]) -> Self {
        Self {
            term_id: term_id.into(),
            torque_nm,
            density_provenance: None,
        }
    }

    pub fn with_density_provenance(mut self, provenance: Option<DensityProvenance>) -> Self {
        self.density_provenance = provenance;
        self
    }
}

impl DiagnosticVectorSample for TorqueTermSample {
    fn into_parts(self) -> (String, [f64; 3], Option<DensityProvenance>) {
        (self.term_id, self.torque_nm, self.density_provenance)
    }
}

#[derive(Debug, Clone, Default)]
pub struct TorqueDiagnostics {
    sample_times: Vec<f64>,
    term_ids: Vec<String>,
    values_flat: Vec<f64>,
    /// Sample-major, term-major provenance aligned with `values_flat` triplets.
    density_provenance: Vec<Option<DensityProvenance>>,
}

impl TorqueDiagnostics {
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
        let vector_count = validate_diagnostic_shape(
            "torque",
            self.sample_times.len(),
            self.term_ids.len(),
            self.values_flat.len(),
            self.density_provenance.len(),
        )?;
        if vector_count == 0 {
            return Ok(());
        }
        if self.sample_times.iter().any(|time| !time.is_finite())
            || self
                .sample_times
                .windows(2)
                .any(|window| window[1] <= window[0])
        {
            return Err(LeibnizError::validation(
                "torque diagnostic sample times must be finite and strictly increasing",
            ));
        }
        let mut unique_terms = std::collections::HashSet::with_capacity(self.term_ids.len());
        if let Some(term_id) = self.term_ids.iter().find(|term_id| {
            term_id.is_empty()
                || term_id.trim() != term_id.as_str()
                || !unique_terms.insert(term_id.as_str())
        }) {
            return Err(LeibnizError::validation(format!(
                "torque diagnostic term ids must be non-empty, trimmed, and unique, got '{term_id}'"
            )));
        }
        if self.values_flat.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "torque diagnostic values must contain only finite scalars",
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

pub(crate) trait TorqueDiagnosticsProvider {
    fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>>;
    fn torque_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>>;
}

/// Sample torque-term diagnostics from a provider along a trajectory.
///
/// Structural mirror of
/// [`crate::dynamics::dynamics::perturbations::diagnostics::collect_accel_diagnostics`]:
/// declared term ids and every emitted row must align exactly and uniquely.
/// Sample points are decimated evenly (endpoints included), and `values_flat`
/// is sample-major with per-term contiguous `[tau_x, tau_y, tau_z]` triplets.
/// Any provider, shape, identity, or finiteness failure aborts without output.
pub(crate) fn collect_torque_diagnostics(
    provider: &dyn TorqueDiagnosticsProvider,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> LeibnizResult<TorqueDiagnostics> {
    let collected = collect_vector_diagnostics(
        "torque",
        provider.declared_torque_terms()?,
        sample_times,
        sample_states_flat,
        dim,
        max_points,
        |t, state| provider.torque_terms(t, state),
    )?;
    TorqueDiagnostics::try_new(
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
        environment::atmosphere::{DensityProvenance, DensitySource},
        runtime::errors::{LeibnizError, LeibnizResult},
    };

    struct GoodProvider;

    impl TorqueDiagnosticsProvider for GoodProvider {
        fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok(vec!["torque.a.0".into(), "torque.b.1".into()])
        }

        fn torque_terms(&self, _t: f64, _y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>> {
            Ok(vec![
                TorqueTermSample::new("torque.a.0", [1.0, 0.0, 0.0]).with_density_provenance(Some(
                    DensityProvenance::Fallback {
                        requested: DensitySource::Nrlmsis21,
                        source: DensitySource::Exponential,
                        reason: "test fallback".to_string(),
                    },
                )),
                TorqueTermSample::new("torque.b.1", [0.5, 0.0, 0.0]),
            ])
        }
    }

    struct FailingProvider;

    impl TorqueDiagnosticsProvider for FailingProvider {
        fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok(vec!["torque.a.0".into(), "torque.b.1".into()])
        }

        fn torque_terms(&self, t: f64, _y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>> {
            if t >= 1.0 {
                return Err(LeibnizError::runtime(format!(
                    "torque diagnostic term 'torque.b.1' failed at time {t}: provider unavailable"
                )));
            }
            GoodProvider.torque_terms(t, _y)
        }
    }

    #[derive(Clone, Copy)]
    enum RowFault {
        Unknown,
        Duplicate,
        Missing,
        NonFinite,
    }

    struct MisalignedProvider(RowFault);

    impl TorqueDiagnosticsProvider for MisalignedProvider {
        fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok(vec!["torque.a.0".into(), "torque.b.1".into()])
        }

        fn torque_terms(&self, _t: f64, _y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>> {
            Ok(match self.0 {
                RowFault::Unknown => vec![
                    TorqueTermSample::new("torque.a.0", [1.0, 0.0, 0.0]),
                    TorqueTermSample::new("torque.unknown.1", [0.5, 0.0, 0.0]),
                ],
                RowFault::Duplicate => vec![
                    TorqueTermSample::new("torque.a.0", [1.0, 0.0, 0.0]),
                    TorqueTermSample::new("torque.a.0", [0.5, 0.0, 0.0]),
                ],
                RowFault::Missing => {
                    vec![TorqueTermSample::new("torque.a.0", [1.0, 0.0, 0.0])]
                }
                RowFault::NonFinite => vec![
                    TorqueTermSample::new("torque.a.0", [1.0, 0.0, 0.0]),
                    TorqueTermSample::new("torque.b.1", [0.5, f64::INFINITY, 0.0]),
                ],
            })
        }
    }

    struct ExcessiveDeclarationProvider;

    impl TorqueDiagnosticsProvider for ExcessiveDeclarationProvider {
        fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok((0..=crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_TERMS)
                .map(|index| format!("torque.{index}"))
                .collect())
        }

        fn torque_terms(&self, _t: f64, _y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>> {
            panic!("term evaluation must not run after declaration budget failure")
        }
    }

    struct EmptyProvider;

    impl TorqueDiagnosticsProvider for EmptyProvider {
        fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok(Vec::new())
        }

        fn torque_terms(&self, _t: f64, _y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>> {
            panic!("an empty declaration must not trigger provider evaluation")
        }
    }

    const STATES_FLAT_4X6: [f64; 24] = [0.0; 24];

    #[test]
    fn torque_diagnostics_preserve_unique_term_order_provenance_and_endpoints() {
        let diagnostics = collect_torque_diagnostics(
            &GoodProvider,
            &[0.0, 1.0, 2.0, 3.0],
            &STATES_FLAT_4X6,
            6,
            3,
        )
        .expect("valid torque diagnostics should collect");
        assert_eq!(diagnostics.sample_times, vec![0.0, 1.0, 3.0]);
        assert_eq!(
            diagnostics.term_ids,
            vec!["torque.a.0".to_string(), "torque.b.1".to_string()]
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
    fn requested_torque_diagnostics_failure_aborts_without_partial_zero_terms() {
        let error =
            collect_torque_diagnostics(&FailingProvider, &[0.0, 1.0, 2.0], &[0.0; 18], 6, 3)
                .expect_err("a component failure must abort the complete request");
        let message = error.to_string();
        assert!(message.contains("sample index 1"), "{message}");
        assert!(message.contains("time 1"), "{message}");
        assert!(message.contains("torque.b.1"), "{message}");
    }

    #[test]
    fn torque_diagnostics_reject_misaligned_or_nonfinite_rows() {
        for (fault, expected) in [
            (RowFault::Unknown, "unknown term"),
            (RowFault::Duplicate, "duplicate term"),
            (RowFault::Missing, "omitted declared term"),
            (RowFault::NonFinite, "non-finite"),
        ] {
            let error =
                collect_torque_diagnostics(&MisalignedProvider(fault), &[9.0], &[0.0; 6], 6, 1)
                    .expect_err("misaligned torque diagnostics must fail");
            assert!(
                error.to_string().contains(expected),
                "expected '{expected}' in {error}"
            );
        }
    }

    #[test]
    fn torque_diagnostics_constructor_owns_shape_numeric_and_identity_invariants() {
        TorqueDiagnostics::try_new(
            vec![0.0, 1.0],
            vec!["gravity-gradient".to_owned()],
            vec![0.0; 6],
            vec![None; 2],
        )
        .expect("canonical torque diagnostics should validate");

        for invalid in [
            TorqueDiagnostics::try_new(
                vec![0.0],
                vec!["gravity-gradient".to_owned()],
                vec![0.0; 2],
                vec![None],
            ),
            TorqueDiagnostics::try_new(
                vec![0.0],
                vec![" gravity-gradient".to_owned()],
                vec![0.0; 3],
                vec![None],
            ),
            TorqueDiagnostics::try_new(
                vec![0.0],
                vec!["gravity-gradient".to_owned(), "gravity-gradient".to_owned()],
                vec![0.0; 6],
                vec![None; 2],
            ),
            TorqueDiagnostics::try_new(
                vec![0.0],
                vec!["gravity-gradient".to_owned()],
                vec![f64::NAN, 0.0, 0.0],
                vec![None],
            ),
        ] {
            assert!(invalid.is_err());
        }
    }

    #[test]
    fn torque_diagnostic_shape_budget_fails_before_sampling_or_output_allocation() {
        let error = collect_torque_diagnostics(
            &ExcessiveDeclarationProvider,
            &[f64::NAN],
            &[f64::NAN; 6],
            6,
            1,
        )
        .expect_err("oversized declarations must fail before provider evaluation");
        assert!(error.to_string().contains("term count"), "{error}");
    }

    #[test]
    fn empty_torque_declaration_produces_canonical_empty_diagnostics() {
        let diagnostics = collect_torque_diagnostics(&EmptyProvider, &[0.0], &[0.0; 6], 6, 1)
            .expect("a model with no torque terms has no diagnostic rows");
        assert!(diagnostics.sample_times().is_empty());
        assert!(diagnostics.term_ids().is_empty());
        assert!(diagnostics.values_flat().is_empty());
        assert!(diagnostics.density_provenance().is_empty());
    }
}
