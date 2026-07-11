//! Truth-dynamics specification for one simulated spacecraft lane.
//!
//! Frozen K2 conventions: truth models are LANE properties, not component
//! properties (see `.agents/architecture/kernel-unification.md` §5). The
//! coupled two-body base, the analytic Kepler reference orbit (attitude-only
//! mode), the truth magnetic field (dipole/IGRF, needed for magnetorquer torque
//! realization), and the environmental torque sources all live here on the lane
//! dynamics spec instead of on the ADCS/RPO component configs.
//!
//! This module defines the cross-package contract shape. The behavior that
//! consumes it (folding the coupled/attitude-only rigid-body composition and the
//! truth magnetic field into the trajectory prepare path) lands in package
//! `k2-core`.

use crate::{
    dynamics::{
        attitude::{
            ReferenceOrbit,
            torques::{TorqueModelConfig, validate_torque_model_count},
        },
        maneuvers::types::ManeuverPlan,
    },
    environment::magnetics::MagneticFieldConfig,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::Validatable,
    },
};

/// Truth-dynamics model for one simulated spacecraft lane (K2 frozen shape).
#[derive(Debug, Clone)]
pub enum LaneDynamicsModel {
    /// Scenario-derived full dynamics (today's auto trajectory). Planned/batch
    /// when the spec's maneuver plan is non-empty.
    Scenario,
    /// Coupled truth: two-body translational base at this mu, wrapped by the
    /// rigid-body decorator when the initial state is a coupled rigid body.
    /// K4: this is also the RPO chaser truth — a chaser lane is a normal
    /// live-input `two_body(mu)` + rigid-body dynamics lane whose safety
    /// events are located in-segment by the dynamics component.
    TwoBody { mu_km3_s2: f64 },
    /// Analytic translational reference orbit + integrated attitude
    /// (attitude-only rigid-body truth).
    ReferenceOrbit { orbit: ReferenceOrbit },
}

/// Truth-dynamics specification attached to one simulated spacecraft lane.
#[derive(Debug, Clone)]
pub struct LaneDynamicsSpec {
    /// Truth-dynamics model driving this lane.
    pub model: LaneDynamicsModel,
    /// Maneuver plan executed by the dynamics lane; must be empty unless model == Scenario.
    pub maneuver_plan: ManeuverPlan,
    /// Environmental torque models applied by the rigid-body truth dynamics.
    pub torques: Vec<TorqueModelConfig>,
    /// Truth-side magnetic field physically seen by magnetorquers (dipole/IGRF).
    pub truth_magnetic_field: Option<MagneticFieldConfig>,
}

impl LaneDynamicsSpec {
    /// Scenario-derived full dynamics (today's auto trajectory).
    pub fn scenario() -> Self {
        Self {
            model: LaneDynamicsModel::Scenario,
            maneuver_plan: ManeuverPlan::default(),
            torques: Vec::new(),
            truth_magnetic_field: None,
        }
    }

    /// Coupled two-body translational base truth at the given `mu`.
    pub fn two_body(mu_km3_s2: f64) -> Self {
        Self {
            model: LaneDynamicsModel::TwoBody { mu_km3_s2 },
            maneuver_plan: ManeuverPlan::default(),
            torques: Vec::new(),
            truth_magnetic_field: None,
        }
    }

    /// Analytic translational reference orbit + integrated attitude truth.
    pub fn reference_orbit(orbit: ReferenceOrbit) -> Self {
        Self {
            model: LaneDynamicsModel::ReferenceOrbit { orbit },
            maneuver_plan: ManeuverPlan::default(),
            torques: Vec::new(),
            truth_magnetic_field: None,
        }
    }

    /// Attach a maneuver plan executed by the dynamics lane.
    ///
    /// Only valid on [`LaneDynamicsModel::Scenario`] lanes; [`Self::validate`]
    /// rejects a non-empty plan on any other model.
    pub fn with_maneuver_plan(mut self, maneuver_plan: ManeuverPlan) -> Self {
        self.maneuver_plan = maneuver_plan;
        self
    }

    /// Attach environmental torque models applied by the rigid-body truth.
    pub fn with_torques(mut self, torques: Vec<TorqueModelConfig>) -> Self {
        self.torques = torques;
        self
    }

    /// Attach the truth-side magnetic field physically seen by magnetorquers.
    pub fn with_truth_magnetic_field(mut self, field: MagneticFieldConfig) -> Self {
        self.truth_magnetic_field = Some(field);
        self
    }

    /// Structural validation of the lane dynamics spec.
    ///
    /// Validates the reference orbit / two-body `mu` (finite and positive), each
    /// torque model, the truth magnetic field, and the maneuver plan; a
    /// non-empty maneuver plan is rejected on non-[`Scenario`](LaneDynamicsModel::Scenario)
    /// models because only scenario-derived dynamics execute a plan.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_torque_model_count(self.torques.len())?;
        match &self.model {
            LaneDynamicsModel::Scenario => {}
            LaneDynamicsModel::TwoBody { mu_km3_s2 } => {
                if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "lane dynamics two-body mu_km3_s2 must be finite and \
                         positive (got {mu_km3_s2})",
                    )));
                }
            }
            LaneDynamicsModel::ReferenceOrbit { orbit } => orbit.validate()?,
        }

        if !matches!(self.model, LaneDynamicsModel::Scenario) && !self.maneuver_plan.is_empty() {
            return Err(LeibnizError::validation(
                "lane dynamics maneuver_plan must be empty unless the model is \
                 scenario-derived; only scenario dynamics execute a maneuver plan",
            ));
        }

        // Validate maneuver plan contents (a no-op for the empty default).
        self.maneuver_plan.clone().validate()?;

        for torque in &self.torques {
            torque.validate()?;
        }

        if let Some(field) = &self.truth_magnetic_field {
            field.validate()?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand},
        environment::magnetics::MagneticFieldConfig,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const R_KM: f64 = 7000.0;

    fn circular_kepler() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / R_KM).sqrt(), 0.0],
        }
    }

    fn non_empty_plan() -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            10.0,
            [0.0, 0.001, 0.0],
        ))])
        .expect("maneuver plan should validate")
        .into_inner()
    }

    #[test]
    fn scenario_and_reference_orbit_specs_validate() {
        LaneDynamicsSpec::scenario()
            .validate()
            .expect("scenario dynamics should validate");
        LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2)
            .validate()
            .expect("two-body dynamics should validate");
        LaneDynamicsSpec::reference_orbit(circular_kepler())
            .validate()
            .expect("reference-orbit dynamics should validate");
        LaneDynamicsSpec::scenario()
            .with_maneuver_plan(non_empty_plan())
            .validate()
            .expect("scenario dynamics with a maneuver plan should validate");
    }

    #[test]
    fn two_body_rejects_non_finite_or_non_positive_mu() {
        for mu in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(
                LaneDynamicsSpec::two_body(mu).validate().is_err(),
                "two-body mu = {mu} must be rejected",
            );
        }
    }

    #[test]
    fn lane_dynamics_rejects_excessive_torques_before_other_nested_validation() {
        let spec = LaneDynamicsSpec::two_body(f64::NAN).with_torques(vec![
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: -1.0,
            };
            crate::dynamics::attitude::MAX_TORQUE_MODELS + 1
        ]);
        let error = spec
            .validate()
            .expect_err("torque count must be bounded before nested model validation");
        assert!(error.to_string().contains("torque models"), "{error}");
    }

    #[test]
    fn reference_orbit_delegates_to_orbit_validation() {
        let degenerate = ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [0.0, 0.0, 0.0],
        };
        assert!(
            LaneDynamicsSpec::reference_orbit(degenerate)
                .validate()
                .is_err(),
            "degenerate reference orbit must be rejected",
        );
    }

    #[test]
    fn non_scenario_models_reject_non_empty_maneuver_plan() {
        let err = LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2)
            .with_maneuver_plan(non_empty_plan())
            .validate()
            .expect_err("two-body dynamics with a maneuver plan must be rejected");
        assert!(
            err.to_string().contains("maneuver_plan must be empty"),
            "unexpected error: {err}",
        );

        let err = LaneDynamicsSpec::reference_orbit(circular_kepler())
            .with_maneuver_plan(non_empty_plan())
            .validate()
            .expect_err("reference-orbit dynamics with a maneuver plan must be rejected");
        assert!(
            err.to_string().contains("maneuver_plan must be empty"),
            "unexpected error: {err}",
        );
    }

    #[test]
    fn invalid_torque_and_magnetic_field_are_rejected() {
        let bad_torque = LaneDynamicsSpec::scenario()
            .with_torques(vec![TorqueModelConfig::GravityGradient { mu_km3_s2: -1.0 }]);
        assert!(
            bad_torque.validate().is_err(),
            "invalid torque config must be rejected",
        );

        let bad_field = LaneDynamicsSpec::two_body(MU_EARTH_KM3_S2).with_truth_magnetic_field(
            MagneticFieldConfig::Dipole {
                epoch_decimal_year: 1800.0,
                gmst0_rad: 0.0,
            },
        );
        assert!(
            bad_field.validate().is_err(),
            "out-of-window magnetic field must be rejected",
        );
    }
}
