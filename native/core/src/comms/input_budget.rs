//! Allocation-free retained-input and nested-work budgets for communications.
//!
//! Every externally shaped communications vector validates here before
//! quadratic name/reference scans, nested clones, or output preallocation.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Maximum MODCOD ids retained by one modem ladder.
pub const MAX_MODEM_MODCODS: usize = 64;
/// Maximum antennas, transmitters, receivers, or transponders of one kind.
pub const MAX_RF_COMPONENTS_PER_KIND: usize = 128;
/// Maximum RF hardware elements retained by one terminal/subsystem in total.
pub const MAX_RF_COMPONENTS_TOTAL: usize = 256;
/// Maximum interpolation knots retained by one tabulated gain pattern.
pub const MAX_GAIN_PATTERN_POINTS: usize = 4_096;
/// Maximum tabulated gain knots retained across one RF chain.
pub const MAX_RF_CHAIN_GAIN_POINTS: usize = 65_536;
/// Maximum caller-supplied constraints added to a ground-contact search.
///
/// Two leaves are reserved for the built-in elevation and link-closure gates.
pub const MAX_CONTACT_EXTRA_CONSTRAINTS: usize =
    crate::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE - 2;
/// Maximum legs retained by one bent-pipe relay path.
pub const MAX_RELAY_LEGS: usize = 64;
/// Maximum named junction transponders retained by one relay path.
pub const MAX_RELAY_TRANSPONDERS: usize = MAX_RELAY_LEGS - 1;
/// Maximum per-leg sample rows retained across one relay execution.
pub const MAX_RELAY_SAMPLE_ROWS: usize = 1_000_000;
/// Maximum occluder identities cloned across all crosslink relay legs.
///
/// This is derived from the canonical analysis occluder ceiling so the relay
/// layer cannot advertise a second, unreachable independent authority.
pub const MAX_RELAY_OCCLUDER_CLONES: usize =
    MAX_RELAY_LEGS * crate::analysis::budget::MAX_OCCLUSION_BODIES;

/// Canonical allocation-free budget for communications input shapes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CommsInputBudget;

impl CommsInputBudget {
    /// Validate a modem ladder before registry lookup or duplicate scans.
    pub fn validate_modcod_count(self, count: usize) -> LeibnizResult<()> {
        validate_count("modem modcod_ids", count, MAX_MODEM_MODCODS)
    }

    /// Validate one tabulated gain pattern before knot scans/interpolation.
    pub fn validate_gain_pattern_points(self, count: usize) -> LeibnizResult<()> {
        validate_count(
            "tabulated gain pattern point count",
            count,
            MAX_GAIN_PATTERN_POINTS,
        )
    }

    /// Validate all retained RF hardware and nested gain knots before the
    /// quadratic uniqueness/reference scans shared by terminals/subsystems.
    pub fn validate_rf_chain_shape(
        self,
        antenna_count: usize,
        transmitter_count: usize,
        receiver_count: usize,
        transponder_count: usize,
        tabulated_gain_point_counts: impl IntoIterator<Item = usize>,
    ) -> LeibnizResult<()> {
        for (label, count) in [
            ("RF antenna count", antenna_count),
            ("RF transmitter count", transmitter_count),
            ("RF receiver count", receiver_count),
            ("RF transponder count", transponder_count),
        ] {
            validate_count(label, count, MAX_RF_COMPONENTS_PER_KIND)?;
        }
        let total_components = checked_sum(
            "RF component count",
            &[
                antenna_count,
                transmitter_count,
                receiver_count,
                transponder_count,
            ],
        )?;
        validate_count(
            "RF total component count",
            total_components,
            MAX_RF_COMPONENTS_TOTAL,
        )?;
        let mut total_gain_points = 0usize;
        for point_count in tabulated_gain_point_counts {
            self.validate_gain_pattern_points(point_count)?;
            total_gain_points = total_gain_points.checked_add(point_count).ok_or_else(|| {
                LeibnizError::validation("RF chain tabulated gain point arithmetic overflow")
            })?;
        }
        validate_count(
            "RF chain tabulated gain point count",
            total_gain_points,
            MAX_RF_CHAIN_GAIN_POINTS,
        )
    }

    /// Validate caller-supplied ground-contact constraints before building
    /// the retained constraint slice.
    pub fn validate_contact_extra_constraints(
        self,
        count: usize,
        leaf_evaluations: usize,
    ) -> LeibnizResult<()> {
        validate_count(
            "contact extra constraint count",
            count,
            MAX_CONTACT_EXTRA_CONSTRAINTS,
        )?;
        let total_leaves = leaf_evaluations.checked_add(2).ok_or_else(|| {
            LeibnizError::validation("contact constraint-work arithmetic overflow")
        })?;
        validate_count(
            "contact constraint leaf-evaluation count",
            total_leaves,
            crate::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE,
        )
    }

    /// Validate path vectors before leg/transponder loops or temporary views.
    pub fn validate_relay_path_shape(
        self,
        leg_count: usize,
        transponder_count: usize,
    ) -> LeibnizResult<()> {
        validate_count("relay leg count", leg_count, MAX_RELAY_LEGS)?;
        validate_count(
            "relay transponder count",
            transponder_count,
            MAX_RELAY_TRANSPONDERS,
        )
    }

    /// Validate aggregate relay retained rows and nested occluder work before
    /// sub-request construction clones occluders per crosslink leg.
    pub fn validate_relay_execution(
        self,
        leg_count: usize,
        crosslink_leg_count: usize,
        occluder_count: usize,
        sample_count: usize,
    ) -> LeibnizResult<()> {
        self.validate_relay_path_shape(leg_count, leg_count.saturating_sub(1))?;
        if crosslink_leg_count > leg_count {
            return Err(LeibnizError::validation(format!(
                "relay crosslink leg count {crosslink_leg_count} cannot exceed total leg count {leg_count}"
            )));
        }
        crate::analysis::budget::validate_occluder_count(occluder_count)?;

        let retained_rows = checked_product("relay retained sample rows", leg_count, sample_count)?;
        validate_count(
            "relay retained sample row count",
            retained_rows,
            MAX_RELAY_SAMPLE_ROWS,
        )?;

        let occluder_clones = checked_product(
            "relay occluder clone count",
            crosslink_leg_count,
            occluder_count,
        )?;
        validate_count(
            "relay occluder clone count",
            occluder_clones,
            MAX_RELAY_OCCLUDER_CLONES,
        )?;

        if crosslink_leg_count > 0 {
            crate::analysis::budget::AnalysisBudget::default().checked_total_work(&[
                ("relay samples", sample_count),
                ("relay crosslink legs", crosslink_leg_count),
                ("relay occlusion leaves", occluder_count.max(1)),
            ])?;
        }
        Ok(())
    }
}

fn validate_count(label: &str, count: usize, maximum: usize) -> LeibnizResult<()> {
    if count > maximum {
        return Err(LeibnizError::validation(format!(
            "{label} {count} exceeds the supported limit of {maximum}"
        )));
    }
    Ok(())
}

fn checked_sum(label: &str, counts: &[usize]) -> LeibnizResult<usize> {
    counts.iter().try_fold(0usize, |total, count| {
        total
            .checked_add(*count)
            .ok_or_else(|| LeibnizError::validation(format!("{label} arithmetic overflow")))
    })
}

fn checked_product(label: &str, left: usize, right: usize) -> LeibnizResult<usize> {
    left.checked_mul(right)
        .ok_or_else(|| LeibnizError::validation(format!("{label} arithmetic overflow")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn individual_vector_limits_accept_limit_and_reject_limit_plus_one() {
        let budget = CommsInputBudget;
        budget
            .validate_modcod_count(MAX_MODEM_MODCODS)
            .expect("MODCOD limit should validate");
        assert!(budget.validate_modcod_count(MAX_MODEM_MODCODS + 1).is_err());

        budget
            .validate_gain_pattern_points(MAX_GAIN_PATTERN_POINTS)
            .expect("gain-knot limit should validate");
        assert!(
            budget
                .validate_gain_pattern_points(MAX_GAIN_PATTERN_POINTS + 1)
                .is_err()
        );

        budget
            .validate_relay_path_shape(MAX_RELAY_LEGS, MAX_RELAY_TRANSPONDERS)
            .expect("relay path limits should validate");
        assert!(
            budget
                .validate_relay_path_shape(MAX_RELAY_LEGS + 1, MAX_RELAY_TRANSPONDERS)
                .is_err()
        );

        budget
            .validate_contact_extra_constraints(
                MAX_CONTACT_EXTRA_CONSTRAINTS,
                MAX_CONTACT_EXTRA_CONSTRAINTS,
            )
            .expect("extra-constraint limit should validate");
        assert!(
            budget
                .validate_contact_extra_constraints(
                    MAX_CONTACT_EXTRA_CONSTRAINTS + 1,
                    MAX_CONTACT_EXTRA_CONSTRAINTS + 1,
                )
                .is_err()
        );
        assert!(
            budget
                .validate_contact_extra_constraints(
                    1,
                    crate::analysis::budget::MAX_ACCESS_CONSTRAINT_LEAVES_PER_SAMPLE - 1,
                )
                .is_err()
        );
    }

    #[test]
    fn rf_aggregate_rejects_before_quadratic_chain_validation() {
        let budget = CommsInputBudget;
        budget
            .validate_rf_chain_shape(
                64,
                64,
                64,
                64,
                std::iter::repeat_n(
                    MAX_GAIN_PATTERN_POINTS,
                    MAX_RF_CHAIN_GAIN_POINTS / MAX_GAIN_PATTERN_POINTS,
                ),
            )
            .expect("aggregate RF limits should validate exactly");

        let error = budget
            .validate_rf_chain_shape(65, 64, 64, 64, [])
            .expect_err("aggregate RF limit + 1 must fail");
        assert!(error.to_string().contains("total component count"));
        let gain_counts = std::iter::repeat_n(
            MAX_GAIN_PATTERN_POINTS,
            MAX_RF_CHAIN_GAIN_POINTS / MAX_GAIN_PATTERN_POINTS,
        )
        .chain(std::iter::once(1));
        let error = budget
            .validate_rf_chain_shape(17, 0, 0, 0, gain_counts)
            .expect_err("aggregate gain-knot limit + 1 must fail");
        assert!(error.to_string().contains("tabulated gain point count"));
    }

    #[test]
    fn relay_aggregate_rows_and_nested_clones_are_preflighted() {
        let budget = CommsInputBudget;
        budget
            .validate_relay_execution(4, 1, 1, MAX_RELAY_SAMPLE_ROWS / 4)
            .expect("retained relay row limit should validate");
        assert!(
            budget
                .validate_relay_execution(4, 1, 1, MAX_RELAY_SAMPLE_ROWS / 4 + 1)
                .is_err()
        );

        budget
            .validate_relay_execution(2, 1, MAX_RELAY_OCCLUDER_CLONES, 1)
            .expect_err("the stricter canonical occluder count must win before cloning");
        budget
            .validate_relay_execution(
                MAX_RELAY_LEGS,
                MAX_RELAY_LEGS,
                crate::analysis::budget::MAX_OCCLUSION_BODIES,
                1,
            )
            .expect("the exact canonical nested-clone ceiling should pass");
        let error = budget
            .validate_relay_execution(MAX_RELAY_LEGS, MAX_RELAY_LEGS + 1, 1, 1)
            .expect_err("crosslink legs cannot exceed total relay legs");
        assert!(error.to_string().contains("crosslink leg count"));
        let error = budget
            .validate_relay_execution(
                MAX_RELAY_LEGS,
                MAX_RELAY_LEGS,
                crate::analysis::budget::MAX_OCCLUSION_BODIES + 1,
                1,
            )
            .expect_err("the canonical occluder limit + 1 must fail before cloning");
        assert!(error.to_string().contains("occluder count"));
    }
}
