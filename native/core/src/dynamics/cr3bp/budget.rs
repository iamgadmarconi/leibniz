use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Maximum samples materialized on any one CR3BP time or seed axis.
pub const MAX_CR3BP_AXIS_SAMPLES: usize = 250_000;
/// Maximum trajectory rows materialized by one CR3BP operation.
pub const MAX_CR3BP_SAMPLE_ROWS: usize = 1_000_000;
/// Maximum aggregate integrator-step allowance for one CR3BP operation.
pub const MAX_CR3BP_INTEGRATOR_WORK: usize = 50_000_000;
/// Maximum periodic-orbit family members accepted at the CR3BP facade.
pub const MAX_CR3BP_FAMILY_MEMBERS: usize = 10_000;

/// Allocation-free resource policy for CR3BP family, manifold, and map grids.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cr3bpWorkBudget {
    max_axis_samples: usize,
    max_sample_rows: usize,
    max_integrator_work: usize,
    max_family_members: usize,
}

/// Checked grid cardinalities used by one manifold execution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ManifoldGridPlan {
    fraction_count: usize,
    branch_interval_count: usize,
    branch_sample_count: usize,
    sample_rows: usize,
    integrator_work: usize,
}

impl ManifoldGridPlan {
    pub(crate) const fn fraction_count(self) -> usize {
        self.fraction_count
    }

    pub(crate) const fn branch_interval_count(self) -> usize {
        self.branch_interval_count
    }

    pub(crate) const fn branch_sample_count(self) -> usize {
        self.branch_sample_count
    }

    pub(crate) const fn sample_rows(self) -> usize {
        self.sample_rows
    }

    pub(crate) const fn integrator_work(self) -> usize {
        self.integrator_work
    }
}

impl Cr3bpWorkBudget {
    pub const fn max_axis_samples(self) -> usize {
        self.max_axis_samples
    }

    pub const fn max_sample_rows(self) -> usize {
        self.max_sample_rows
    }

    pub const fn max_integrator_work(self) -> usize {
        self.max_integrator_work
    }

    pub const fn max_family_members(self) -> usize {
        self.max_family_members
    }

    /// Validate the natural-continuation step before seed correction. The
    /// continuation runtime uses the same supported interval.
    pub fn validate_continuation_step(self, step: f64) -> LeibnizResult<()> {
        let magnitude = step.abs();
        if !step.is_finite() || !(1.0e-10..=1.0).contains(&magnitude) {
            return Err(LeibnizError::validation(
                "CR3BP continuation step magnitude must be finite and in 1e-10..=1",
            ));
        }
        Ok(())
    }

    /// Validate a periodic-orbit family output grid before correction or
    /// continuation begins.
    pub fn preflight_orbit_family(
        self,
        max_members: usize,
        propagation_steps: usize,
    ) -> LeibnizResult<usize> {
        validate_bounded_nonzero_count(
            "CR3BP orbit-family member count",
            max_members,
            self.max_family_members,
        )?;
        let samples_per_member = propagation_steps.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("CR3BP orbit-family sample-count arithmetic overflow")
        })?;
        validate_bounded_nonzero_count(
            "CR3BP orbit-family integration step limit per member",
            propagation_steps,
            self.max_axis_samples.saturating_sub(1),
        )?;
        validate_bounded_nonzero_count(
            "CR3BP orbit-family samples per member",
            samples_per_member,
            self.max_axis_samples,
        )?;
        let sample_rows = self.checked_sample_rows(
            "CR3BP orbit-family",
            &[
                ("maximum member count", max_members),
                ("samples per member", samples_per_member),
            ],
        )?;
        let integrator_work = checked_product(
            "CR3BP orbit-family integrator work",
            &[
                ("maximum member count", max_members),
                ("step limit per member", propagation_steps),
            ],
        )?;
        if integrator_work > self.max_integrator_work {
            return Err(LeibnizError::validation(format!(
                "CR3BP orbit-family integrator work {integrator_work} exceeds the supported limit of {}",
                self.max_integrator_work
            )));
        }
        Ok(sample_rows)
    }

    /// Validate the complete orbit-family operation, including propagation
    /// integration and the bounded continuation-corrector attempts that can
    /// precede each accepted member.
    pub fn preflight_orbit_family_operation(
        self,
        max_members: usize,
        propagation_steps: usize,
        max_retries_per_step: usize,
        max_correction_attempts: usize,
    ) -> LeibnizResult<usize> {
        let sample_rows = self.preflight_orbit_family(max_members, propagation_steps)?;
        validate_bounded_nonzero_count(
            "CR3BP orbit-family correction attempts per solve",
            max_correction_attempts,
            self.max_integrator_work,
        )?;
        let propagation_work = checked_product(
            "CR3BP orbit-family propagation work",
            &[
                ("maximum member count", max_members),
                ("step limit per member", propagation_steps),
            ],
        )?;
        let attempts_per_member = max_retries_per_step.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("CR3BP orbit-family corrector retry-count arithmetic overflow")
        })?;
        let continuation_solves = max_members
            .saturating_sub(1)
            .checked_mul(attempts_per_member)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "CR3BP orbit-family continuation solve-count arithmetic overflow",
                )
            })?;
        // The facade corrects once before constructing the continuation, and
        // the continuation corrects its seed once more before predicting.
        let correction_solves = continuation_solves.checked_add(2).ok_or_else(|| {
            LeibnizError::validation(
                "CR3BP orbit-family correction solve-count arithmetic overflow",
            )
        })?;
        let correction_work = checked_product(
            "CR3BP orbit-family corrector work",
            &[
                ("maximum correction solve count", correction_solves),
                ("attempts per correction solve", max_correction_attempts),
            ],
        )?;
        let aggregate_work = propagation_work
            .checked_add(correction_work)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "CR3BP orbit-family aggregate integration/corrector work arithmetic overflow",
                )
            })?;
        if aggregate_work > self.max_integrator_work {
            return Err(LeibnizError::validation(format!(
                "CR3BP orbit-family aggregate integration/corrector work {aggregate_work} exceeds the supported limit of {}",
                self.max_integrator_work
            )));
        }
        Ok(sample_rows)
    }

    /// Derive every manifold grid cardinality and its aggregate work before a
    /// seed, index, or trajectory vector is allocated.
    pub(crate) fn preflight_manifold(
        self,
        fraction_step: f64,
        branch_duration: f64,
        branch_dt: f64,
        propagation_steps: usize,
    ) -> LeibnizResult<ManifoldGridPlan> {
        let fraction_count = checked_uniform_interval_count(
            "CR3BP manifold seed-fraction grid",
            1.0,
            fraction_step,
            self.max_axis_samples,
        )?;
        if fraction_count > 1 {
            let last = (fraction_count - 1) as f64 * fraction_step;
            let previous = (fraction_count - 2) as f64 * fraction_step;
            if !last.is_finite() || last >= 1.0 || last <= previous {
                return Err(LeibnizError::validation(
                    "CR3BP manifold seed-fraction grid is not strictly progressing below one",
                ));
            }
        }
        let branch_interval_count = checked_uniform_interval_count(
            "CR3BP manifold branch grid",
            branch_duration,
            branch_dt,
            self.max_axis_samples.saturating_sub(1),
        )?;
        let branch_sample_count = branch_interval_count.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("CR3BP manifold branch sample-count arithmetic overflow")
        })?;
        validate_bounded_nonzero_count(
            "CR3BP manifold branch sample count",
            branch_sample_count,
            self.max_axis_samples,
        )?;
        let sample_rows = self.checked_sample_rows(
            "CR3BP manifold",
            &[
                ("seed fraction count", fraction_count),
                ("branch sample count", branch_sample_count),
            ],
        )?;

        validate_bounded_nonzero_count(
            "CR3BP manifold integrator step limit",
            propagation_steps,
            crate::dynamics::propagation::MAX_INTEGRATOR_STEPS,
        )?;
        let integration_count = fraction_count.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("CR3BP manifold integration-count arithmetic overflow")
        })?;
        let integrator_work = checked_product(
            "CR3BP manifold integrator work",
            &[
                ("integration count", integration_count),
                ("step limit", propagation_steps),
            ],
        )?;
        if integrator_work > self.max_integrator_work {
            return Err(LeibnizError::validation(format!(
                "CR3BP manifold integrator work {integrator_work} exceeds the supported limit of {}",
                self.max_integrator_work
            )));
        }

        Ok(ManifoldGridPlan {
            fraction_count,
            branch_interval_count,
            branch_sample_count,
            sample_rows,
            integrator_work,
        })
    }

    /// Enforce the combined resource ceiling of a two-sided heteroclinic
    /// search before either manifold is executed.
    pub(crate) fn preflight_manifold_pair(
        self,
        source: ManifoldGridPlan,
        target: ManifoldGridPlan,
    ) -> LeibnizResult<()> {
        let sample_rows = source
            .sample_rows()
            .checked_add(target.sample_rows())
            .ok_or_else(|| {
                LeibnizError::validation("CR3BP heteroclinic sample-row arithmetic overflow")
            })?;
        if sample_rows > self.max_sample_rows {
            return Err(LeibnizError::validation(format!(
                "CR3BP heteroclinic sample rows {sample_rows} exceed the supported limit of {}",
                self.max_sample_rows
            )));
        }
        let integrator_work = source
            .integrator_work()
            .checked_add(target.integrator_work())
            .ok_or_else(|| {
                LeibnizError::validation("CR3BP heteroclinic integrator-work arithmetic overflow")
            })?;
        if integrator_work > self.max_integrator_work {
            return Err(LeibnizError::validation(format!(
                "CR3BP heteroclinic integrator work {integrator_work} exceeds the supported limit of {}",
                self.max_integrator_work
            )));
        }
        Ok(())
    }

    /// Validate the seed-by-iteration work of a center-manifold map before
    /// normal-form tables are allocated.
    pub fn preflight_center_map(
        self,
        seed_count: usize,
        iterations: usize,
    ) -> LeibnizResult<usize> {
        validate_bounded_nonzero_count(
            "CR3BP center-manifold seed count",
            seed_count,
            crate::dynamics::center_manifold::request::MAX_CENTER_MANIFOLD_SEEDS,
        )?;
        validate_bounded_nonzero_count(
            "CR3BP center-manifold iteration count",
            iterations,
            crate::dynamics::center_manifold::request::MAX_CENTER_MANIFOLD_ITERATIONS,
        )?;
        self.checked_sample_rows(
            "CR3BP center-manifold map",
            &[("seed count", seed_count), ("iteration count", iterations)],
        )
    }

    fn checked_sample_rows(self, label: &str, factors: &[(&str, usize)]) -> LeibnizResult<usize> {
        let rows = checked_product(&format!("{label} sample rows"), factors)?;
        if rows > self.max_sample_rows {
            return Err(LeibnizError::validation(format!(
                "{label} sample rows {rows} exceed the supported limit of {}",
                self.max_sample_rows
            )));
        }
        Ok(rows)
    }
}

impl Default for Cr3bpWorkBudget {
    fn default() -> Self {
        Self {
            max_axis_samples: MAX_CR3BP_AXIS_SAMPLES,
            max_sample_rows: MAX_CR3BP_SAMPLE_ROWS,
            max_integrator_work: MAX_CR3BP_INTEGRATOR_WORK,
            max_family_members: MAX_CR3BP_FAMILY_MEMBERS,
        }
    }
}

fn checked_uniform_interval_count(
    label: &str,
    span: f64,
    step: f64,
    maximum: usize,
) -> LeibnizResult<usize> {
    if !span.is_finite() || span <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} span must be finite and positive"
        )));
    }
    if !step.is_finite() || step <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} step must be finite and positive"
        )));
    }
    let raw_count = (span / step).ceil();
    if !raw_count.is_finite() || raw_count < 1.0 {
        return Err(LeibnizError::validation(format!(
            "{label} count is not finite and representable"
        )));
    }

    // Normalize the one excess interval produced when a mathematically
    // integral span/step quotient rounds just above its integer.
    let mut count = raw_count;
    if raw_count > 1.0 {
        let previous = raw_count - 1.0;
        if previous * step >= span {
            count = previous;
        }
    }
    if count > maximum as f64 {
        return Err(LeibnizError::validation(format!(
            "{label} interval count {count} exceeds the supported limit of {maximum}"
        )));
    }
    let count = count as usize;
    if count == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must contain at least one interval"
        )));
    }

    // Multiplication-based materialization must advance at both ends of the
    // grid. This catches sub-ULP steps without entering an accumulation loop.
    let first = step.min(span);
    let penultimate = span * (count.saturating_sub(1) as f64 / count as f64);
    if !(first > 0.0) || (count > 1 && !(penultimate < span)) {
        return Err(LeibnizError::validation(format!(
            "{label} step is below floating-point resolution"
        )));
    }
    Ok(count)
}

fn checked_product(label: &str, factors: &[(&str, usize)]) -> LeibnizResult<usize> {
    let mut product = 1usize;
    for &(factor_label, factor) in factors {
        product = product.checked_mul(factor).ok_or_else(|| {
            LeibnizError::validation(format!(
                "{label} arithmetic overflow while multiplying {factor_label}={factor}"
            ))
        })?;
    }
    Ok(product)
}

fn validate_bounded_nonzero_count(label: &str, count: usize, maximum: usize) -> LeibnizResult<()> {
    if count == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be greater than zero"
        )));
    }
    if count > maximum {
        return Err(LeibnizError::validation(format!(
            "{label} {count} exceeds the supported limit of {maximum}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::Cr3bpWorkBudget;

    #[test]
    fn orbit_family_preflight_rejects_aggregate_integrator_work_before_execution() {
        let budget = Cr3bpWorkBudget {
            max_axis_samples: 100,
            max_sample_rows: 1_000,
            max_integrator_work: 11,
            max_family_members: 100,
        };

        let error = budget
            .preflight_orbit_family(4, 3)
            .expect_err("four members with three steps each must exceed work limit eleven");

        assert!(
            error.to_string().contains("integrator work 12"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn orbit_family_preflight_accepts_exact_integrator_work_limit() {
        let budget = Cr3bpWorkBudget {
            max_axis_samples: 100,
            max_sample_rows: 1_000,
            max_integrator_work: 12,
            max_family_members: 100,
        };

        assert_eq!(
            budget
                .preflight_orbit_family(4, 3)
                .expect("the exact aggregate integrator-work limit must remain valid"),
            16
        );
    }

    #[test]
    fn orbit_family_preflight_rejects_zero_member_integration_steps() {
        let error = Cr3bpWorkBudget::default()
            .preflight_orbit_family(1, 0)
            .expect_err("zero per-member integration steps must fail before execution");

        assert!(
            error.to_string().contains("step limit per member"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn orbit_family_operation_preflight_counts_retries_and_correction_attempts() {
        let budget = Cr3bpWorkBudget {
            max_axis_samples: 100,
            max_sample_rows: 1_000,
            max_integrator_work: 66,
            max_family_members: 100,
        };

        let error = budget
            .preflight_orbit_family_operation(4, 3, 2, 5)
            .expect_err("propagation 12 plus correction work 55 must exceed limit 66");

        assert!(
            error
                .to_string()
                .contains("aggregate integration/corrector work 67"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn orbit_family_operation_preflight_accepts_exact_aggregate_work_limit() {
        let budget = Cr3bpWorkBudget {
            max_axis_samples: 100,
            max_sample_rows: 1_000,
            max_integrator_work: 67,
            max_family_members: 100,
        };

        assert_eq!(
            budget
                .preflight_orbit_family_operation(4, 3, 2, 5)
                .expect("the exact aggregate integration/corrector limit must remain valid"),
            16
        );
    }
}
