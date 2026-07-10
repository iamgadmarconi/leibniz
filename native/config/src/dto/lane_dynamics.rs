//! Serde mirror DTO for the K2 lane dynamics spec.
//!
//! Lane dynamics are LANE properties, not component properties: the truth model
//! (scenario-derived / coupled two-body / analytic reference orbit), the
//! maneuver plan executed by the dynamics lane, the environmental torque
//! sources, and the truth-side magnetic field all live here. This mirrors
//! [`native_core::simulation::LaneDynamicsSpec`].
//!
//! House rules (identical to the sibling DTOs in [`crate::dto::adcs`]): DTOs
//! derive `Deserialize` with `deny_unknown_fields`, do only string/shape
//! parsing, and delegate ALL structural validation to the core validated
//! constructors; serde never leaks into `native-core`. Every lowering function
//! takes a JSON-pointer path and wraps failures with [`CliError::at`], reusing
//! the sibling ADCS lowerings so the field/torque/reference-orbit conventions
//! stay single-sourced.

use native_core::{
    dynamics::maneuvers::types::ManeuverPlan,
    simulation::{LaneDynamicsModel, LaneDynamicsSpec},
};
use serde::{Deserialize, Deserializer};

use crate::{
    dto::{
        adcs::{
            MagneticFieldDto, ReferenceOrbitDto, TorqueConfigDto,
            optional_magnetic_field_into_core, reference_orbit_into_core, torque_into_core,
        },
        deserialize_bounded_vec,
        maneuvers::ManeuverPlanDto,
    },
    error::CliError,
    translate::maneuver_plan_into_core,
};

fn deserialize_torque_configs<'de, D>(deserializer: D) -> Result<Vec<TorqueConfigDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::dynamics::attitude::MAX_TORQUE_MODELS }>(
        deserializer,
    )
}

#[cfg(feature = "schema")]
fn schema_torque_configs(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        TorqueConfigDto,
        { native_core::dynamics::attitude::MAX_TORQUE_MODELS },
    >(generator)
}

/// Truth-dynamics model mirror
/// ([`native_core::simulation::LaneDynamicsModel`]).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum LaneDynamicsModelDto {
    /// Scenario-derived full dynamics (today's auto trajectory).
    Scenario {},
    /// Coupled two-body translational base at this `mu`.
    TwoBody {
        /// Central-body gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
    },
    /// Analytic translational reference orbit + integrated attitude truth.
    ReferenceOrbit {
        /// Reference orbit driving the translational base.
        orbit: ReferenceOrbitDto,
    },
}

/// Lane dynamics spec mirror ([`native_core::simulation::LaneDynamicsSpec`]).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct LaneDynamicsDto {
    /// Truth-dynamics model driving this lane.
    pub model: LaneDynamicsModelDto,
    /// Maneuver plan executed by the dynamics lane; must be empty unless the
    /// model is scenario-derived.
    #[serde(default)]
    pub maneuvers: Option<ManeuverPlanDto>,
    /// Environmental torque models applied by the rigid-body truth dynamics.
    #[serde(default, deserialize_with = "deserialize_torque_configs")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_torque_configs"))]
    pub torques: Vec<TorqueConfigDto>,
    /// Truth-side magnetic field physically seen by magnetorquers.
    #[serde(default)]
    pub truth_magnetic_field: Option<MagneticFieldDto>,
}

/// Lower a [`LaneDynamicsModelDto`] into a validated core
/// [`LaneDynamicsModel`], pinning model failures to `{path}/model`.
fn lane_dynamics_model_into_core(
    dto: LaneDynamicsModelDto,
    path: &str,
) -> Result<LaneDynamicsModel, CliError> {
    match dto {
        LaneDynamicsModelDto::Scenario {} => Ok(LaneDynamicsModel::Scenario),
        LaneDynamicsModelDto::TwoBody { mu_km3_s2 } => {
            if !mu_km3_s2.is_finite() || mu_km3_s2 <= 0.0 {
                return Err(CliError::validation(
                    "lane dynamics two-body mu_km3_s2 must be finite and positive",
                )
                .at(&format!("{path}/model")));
            }
            Ok(LaneDynamicsModel::TwoBody { mu_km3_s2 })
        }
        LaneDynamicsModelDto::ReferenceOrbit { orbit } => {
            let orbit = reference_orbit_into_core(&orbit);
            orbit
                .validate()
                .map_err(|e| CliError::from(e).at(&format!("{path}/model")))?;
            Ok(LaneDynamicsModel::ReferenceOrbit { orbit })
        }
    }
}

/// Lower a [`LaneDynamicsDto`] into a validated core [`LaneDynamicsSpec`].
///
/// Sub-parts reuse the sibling ADCS lowerings (`torque_into_core`,
/// `optional_magnetic_field_into_core`, `reference_orbit_into_core`) and the
/// maneuver-plan lowering, so each surfaces its own path-annotated error. The
/// final [`LaneDynamicsSpec::validate`] enforces the cross-field rule that only
/// scenario-derived dynamics may carry a maneuver plan.
pub(crate) fn lane_dynamics_into_core(
    dto: LaneDynamicsDto,
    path: &str,
) -> Result<LaneDynamicsSpec, CliError> {
    let LaneDynamicsDto {
        model,
        maneuvers,
        torques,
        truth_magnetic_field,
    } = dto;

    let model = lane_dynamics_model_into_core(model, path)?;

    let torques = torques
        .iter()
        .enumerate()
        .map(|(i, torque)| torque_into_core(torque, &format!("{path}/torques/{i}")))
        .collect::<Result<Vec<_>, _>>()?;

    let truth_magnetic_field = optional_magnetic_field_into_core(
        truth_magnetic_field.as_ref(),
        &format!("{path}/truth_magnetic_field"),
    )?;

    let maneuver_plan = match maneuvers {
        Some(plan_dto) => maneuver_plan_into_core(plan_dto, &format!("{path}/maneuvers"))?,
        None => ManeuverPlan::default(),
    };

    let spec = LaneDynamicsSpec {
        model,
        maneuver_plan,
        torques,
        truth_magnetic_field,
    };
    // Cross-field rule (a maneuver plan is only valid on scenario dynamics) plus
    // defense in depth over the already path-annotated sub-lowerings.
    spec.validate()
        .map_err(|e| CliError::from(e).at(&format!("{path}/maneuvers")))?;
    Ok(spec)
}

/// Parse a lane dynamics JSON block into a validated core
/// [`LaneDynamicsSpec`].
///
/// This function's name and signature are the contract the bindings package
/// calls; do not change them.
pub fn lane_dynamics_from_json(json: &str) -> Result<LaneDynamicsSpec, CliError> {
    let dto: LaneDynamicsDto = serde_json::from_str(json)
        .map_err(|err| CliError::parse(format!("invalid lane dynamics JSON: {err}")))?;
    lane_dynamics_into_core(dto, "")
}

#[cfg(test)]
mod tests {
    use native_core::simulation::LaneDynamicsModel;

    use super::*;

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    #[test]
    fn scenario_model_parses_and_lowers() {
        let spec = lane_dynamics_from_json(r#"{ "model": { "type": "scenario" } }"#)
            .expect("scenario dynamics should lower");
        assert!(matches!(spec.model, LaneDynamicsModel::Scenario));
        assert!(spec.maneuver_plan.is_empty());
        assert!(spec.torques.is_empty());
        assert!(spec.truth_magnetic_field.is_none());
    }

    #[test]
    fn two_body_model_parses_and_lowers() {
        let json = r#"{ "model": { "type": "two_body", "mu_km3_s2": 398600.4418 } }"#;
        let spec = lane_dynamics_from_json(json).expect("two-body dynamics should lower");
        match spec.model {
            LaneDynamicsModel::TwoBody { mu_km3_s2 } => assert_eq!(mu_km3_s2, MU_EARTH_KM3_S2),
            other => panic!("expected two-body model, got {other:?}"),
        }
    }

    #[test]
    fn two_body_model_rejects_non_positive_mu() {
        let json = r#"{ "model": { "type": "two_body", "mu_km3_s2": 0.0 } }"#;
        let err = lane_dynamics_from_json(json).expect_err("non-positive mu must be rejected");
        assert_eq!(err.path.as_deref(), Some("/model"));
    }

    #[test]
    fn reference_orbit_model_parses_and_lowers() {
        let json = format!(
            r#"{{ "model": {{ "type": "reference_orbit", "orbit": {{ "type": "kepler",
                "mu_km3_s2": {MU_EARTH_KM3_S2}, "r0_km": [7000.0, 0.0, 0.0],
                "v0_km_s": [0.0, 7.546053, 0.0] }} }} }}"#
        );
        let spec = lane_dynamics_from_json(&json).expect("reference-orbit dynamics should lower");
        assert!(matches!(
            spec.model,
            LaneDynamicsModel::ReferenceOrbit { .. }
        ));
    }

    #[test]
    fn reference_orbit_model_rejects_degenerate_orbit() {
        let json = format!(
            r#"{{ "model": {{ "type": "reference_orbit", "orbit": {{ "type": "kepler",
                "mu_km3_s2": {MU_EARTH_KM3_S2}, "r0_km": [7000.0, 0.0, 0.0],
                "v0_km_s": [0.0, 0.0, 0.0] }} }} }}"#
        );
        let err = lane_dynamics_from_json(&json)
            .expect_err("degenerate reference orbit must be rejected");
        assert_eq!(err.path.as_deref(), Some("/model"));
    }

    #[test]
    fn torques_are_lowered_and_path_annotated() {
        let json = format!(
            r#"{{ "model": {{ "type": "two_body", "mu_km3_s2": {MU_EARTH_KM3_S2} }},
                "torques": [ {{ "type": "gravity_gradient", "mu_km3_s2": {MU_EARTH_KM3_S2} }} ] }}"#
        );
        let spec = lane_dynamics_from_json(&json).expect("gravity-gradient torque should lower");
        assert_eq!(spec.torques.len(), 1);

        let bad = format!(
            r#"{{ "model": {{ "type": "two_body", "mu_km3_s2": {MU_EARTH_KM3_S2} }},
                "torques": [ {{ "type": "gravity_gradient", "mu_km3_s2": -1.0 }} ] }}"#
        );
        let err = lane_dynamics_from_json(&bad).expect_err("invalid torque must be rejected");
        assert_eq!(err.path.as_deref(), Some("/torques/0"));
    }

    #[test]
    fn truth_magnetic_field_dipole_and_igrf_lower() {
        let dipole = format!(
            r#"{{ "model": {{ "type": "two_body", "mu_km3_s2": {MU_EARTH_KM3_S2} }},
                "truth_magnetic_field": {{ "type": "dipole", "epoch_decimal_year": 2025.0,
                "gmst0_rad": 0.0 }} }}"#
        );
        let spec = lane_dynamics_from_json(&dipole).expect("dipole field should lower");
        assert!(spec.truth_magnetic_field.is_some());

        let igrf = format!(
            r#"{{ "model": {{ "type": "two_body", "mu_km3_s2": {MU_EARTH_KM3_S2} }},
                "truth_magnetic_field": {{ "type": "igrf", "epoch_decimal_year": 2025.0,
                "gmst0_rad": 0.0 }} }}"#
        );
        let spec = lane_dynamics_from_json(&igrf).expect("igrf field should lower");
        assert!(spec.truth_magnetic_field.is_some());
    }

    #[test]
    fn truth_magnetic_field_out_of_window_is_rejected() {
        let json = r#"{ "model": { "type": "scenario" },
            "truth_magnetic_field": { "type": "dipole", "epoch_decimal_year": 1800.0,
            "gmst0_rad": 0.0 } }"#;
        let err = lane_dynamics_from_json(json).expect_err("out-of-window field must be rejected");
        assert_eq!(err.path.as_deref(), Some("/truth_magnetic_field"));
    }

    #[test]
    fn truth_magnetic_field_igrf_n_max_zero_is_rejected() {
        let json = r#"{ "model": { "type": "scenario" },
            "truth_magnetic_field": { "type": "igrf", "epoch_decimal_year": 2025.0,
            "gmst0_rad": 0.0, "n_max": 0 } }"#;
        let err = lane_dynamics_from_json(json).expect_err("n_max zero must be rejected");
        assert_eq!(err.path.as_deref(), Some("/truth_magnetic_field"));
        assert!(err.message.contains("n_max"), "{}", err.message);
    }

    #[test]
    fn maneuvers_on_scenario_model_are_accepted() {
        let json = r#"{ "model": { "type": "scenario" },
            "maneuvers": { "commands": [
                { "type": "impulsive",
                  "trigger": { "type": "epoch", "epoch_s": 100.0 },
                  "delta_v_kms": [0.0, 0.01, 0.0],
                  "frame": { "basis": "inertial",
                    "origin": { "type": "integration_origin" } } }
            ] } }"#;
        let spec = lane_dynamics_from_json(json).expect("scenario dynamics accept a maneuver plan");
        assert!(!spec.maneuver_plan.is_empty());
    }

    #[test]
    fn maneuvers_on_two_body_model_are_rejected_by_core_validate() {
        let json = format!(
            r#"{{ "model": {{ "type": "two_body", "mu_km3_s2": {MU_EARTH_KM3_S2} }},
                "maneuvers": {{ "commands": [
                    {{ "type": "impulsive",
                       "trigger": {{ "type": "epoch", "epoch_s": 100.0 }},
                       "delta_v_kms": [0.0, 0.01, 0.0],
                       "frame": {{ "basis": "inertial",
                         "origin": {{ "type": "integration_origin" }} }} }}
                ] }} }}"#
        );
        let err = lane_dynamics_from_json(&json)
            .expect_err("a maneuver plan on non-scenario dynamics must be rejected");
        assert!(
            err.message.contains("maneuver_plan must be empty"),
            "unexpected error: {err}"
        );
        assert_eq!(err.path.as_deref(), Some("/maneuvers"));
    }

    #[test]
    fn unknown_fields_are_rejected() {
        let json = r#"{ "model": { "type": "scenario" }, "bogus": true }"#;
        let err = lane_dynamics_from_json(json).expect_err("unknown fields must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Parse);
    }

    #[test]
    fn unknown_model_type_is_rejected() {
        let json = r#"{ "model": { "type": "warp_drive" } }"#;
        let err = lane_dynamics_from_json(json).expect_err("unknown model type must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Parse);
    }
}
