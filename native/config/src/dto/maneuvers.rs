//! Closed transport vocabulary for executable maneuver plans.
//!
//! The DTOs in this module mirror the complete symbolic maneuver grammar in
//! [`native_core::dynamics::maneuvers`]. Runtime providers and prepared event
//! detectors remain core-owned; configuration carries only triggers, event
//! conditions, frame references, propulsion selections, and concrete built-in
//! guidance declarations.

use serde::{Deserialize, Deserializer};

use crate::dto::{deserialize_bounded_string, deserialize_bounded_vec};

fn deserialize_maneuver_commands<'de, D>(
    deserializer: D,
) -> Result<Vec<ManeuverCommandDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<
        _,
        _,
        { native_core::dynamics::maneuvers::types::MAX_MANEUVER_COMMANDS },
    >(deserializer)
}

fn deserialize_thruster_throttles<'de, D>(
    deserializer: D,
) -> Result<Vec<ThrusterThrottleDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<
        _,
        _,
        { native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY },
    >(deserializer)
}

fn deserialize_thruster_name<'de, D>(deserializer: D) -> Result<String, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_string::<
        _,
        { native_core::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES },
    >(deserializer)
}

#[cfg(feature = "schema")]
fn schema_maneuver_commands(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        ManeuverCommandDto,
        { native_core::dynamics::maneuvers::types::MAX_MANEUVER_COMMANDS },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_thruster_throttles(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        ThrusterThrottleDto,
        { native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_thruster_name(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_string_schema::<
        { native_core::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES },
    >(generator)
}

/// Mirror of [`native_core::dynamics::maneuvers::types::ManeuverPlan`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ManeuverPlanDto {
    /// Ordered maneuver commands.
    #[serde(deserialize_with = "deserialize_maneuver_commands")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_maneuver_commands"))]
    pub commands: Vec<ManeuverCommandDto>,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::ManeuverCommand`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ManeuverCommandDto {
    /// Instantaneous velocity change.
    Impulsive(ImpulsiveBurnDto),
    /// Continuous thrust command.
    Finite(FiniteBurnDto),
}

/// Mirror of [`native_core::dynamics::maneuvers::types::ImpulsiveBurnSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ImpulsiveBurnDto {
    /// Symbolic firing trigger.
    pub trigger: BurnTriggerDto,
    /// Delta-V vector (km/s) expressed in `frame`.
    pub delta_v_kms: [f64; 3],
    /// Complete basis and origin used to interpret `delta_v_kms`.
    pub frame: FrameReferenceDto,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::FiniteBurnSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FiniteBurnDto {
    /// Named spacecraft thrusters and their commanded throttle fractions.
    #[serde(deserialize_with = "deserialize_thruster_throttles")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_thruster_throttles")
    )]
    pub thruster_throttles: Vec<ThrusterThrottleDto>,
    /// Symbolic burn-start trigger.
    pub trigger: BurnTriggerDto,
    /// Burn completion condition.
    pub duration: FiniteBurnDurationDto,
    /// Complete basis and origin used by local-frame burn geometry.
    pub frame: FrameReferenceDto,
    /// Concrete built-in guidance strategy.
    pub guidance: FiniteBurnGuidanceDto,
}

/// One named thruster selection in a finite-burn command.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ThrusterThrottleDto {
    /// Stable spacecraft thruster name.
    #[serde(deserialize_with = "deserialize_thruster_name")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_thruster_name"))]
    pub name: String,
    /// Commanded fraction in `[0, 1]`, validated by the core maneuver contract.
    pub throttle: f64,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::BurnTrigger`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BurnTriggerDto {
    /// Absolute seconds on the propagation time axis.
    Epoch { epoch_s: f64 },
    /// The selected occurrence of an orbital event, optionally windowed and
    /// followed by a non-negative time offset.
    Event {
        condition: EventConditionDto,
        occurrence: u32,
        #[serde(default)]
        window_s: Option<[f64; 2]>,
        #[serde(default)]
        offset_s: f64,
    },
}

/// Mirror of [`native_core::dynamics::maneuvers::types::EventBodyRef`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum EventBodyRefDto {
    /// Body identified by its index in the scenario body order.
    Index { index: usize },
    /// Body identified by a canonicalized registry name.
    Name { name: String },
}

/// Mirror of [`native_core::dynamics::maneuvers::types::OrbitalEventFrameRef`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum OrbitalEventFrameRefDto {
    /// Use the scenario's declared central body (the default for bare events).
    CentralBody,
    /// Use one explicit body reference.
    Body { body: EventBodyRefDto },
}

/// Mirror of [`native_core::dynamics::maneuvers::types::CrossingDirection`].
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum CrossingDirectionDto {
    /// Detect crossings in either direction.
    #[default]
    Either,
    /// Value increasing through the threshold.
    Ascending,
    /// Value decreasing through the threshold.
    Descending,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::EventCondition`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum EventConditionDto {
    Periapsis,
    Apoapsis,
    AscendingNode,
    DescendingNode,
    PlaneCrossing {
        normal: [f64; 3],
    },
    TrueAnomaly {
        angle_deg: f64,
    },
    Radius {
        radius_km: f64,
        #[serde(default)]
        direction: CrossingDirectionDto,
    },
    ClosestApproach {
        body: EventBodyRefDto,
    },
    SoiEntry {
        body: EventBodyRefDto,
    },
    SoiExit {
        body: EventBodyRefDto,
    },
    EclipseEntry {
        occulting_body: EventBodyRefDto,
        sun: EventBodyRefDto,
    },
    EclipseExit {
        occulting_body: EventBodyRefDto,
        sun: EventBodyRefDto,
    },
    /// Evaluate one orbital condition around one explicit immutable body frame.
    InOrbitalFrame {
        condition: Box<EventConditionDto>,
        frame: OrbitalEventFrameRefDto,
    },
}

/// Mirror of [`native_core::dynamics::maneuvers::types::FrameReference`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FrameReferenceDto {
    /// Basis directions used to interpret the burn vector.
    pub basis: BurnFrameDto,
    /// Origin used to construct local orbital bases and event geometry.
    pub origin: FrameOriginRefDto,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::BurnFrame`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum BurnFrameDto {
    Inertial,
    Lvlh,
    Vnb,
}

/// Mirror of [`native_core::dynamics::maneuvers::types::FrameOriginRef`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum FrameOriginRefDto {
    IntegrationOrigin,
    CentralBody,
    Body { body: String },
}

/// Mirror of [`native_core::dynamics::maneuvers::types::FiniteBurnDuration`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum FiniteBurnDurationDto {
    FixedSeconds { seconds: f64 },
    UntilEvent { condition: EventConditionDto },
    UntilDepletion,
}

/// Closed set of concrete, serializable finite-burn guidance strategies.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum FiniteBurnGuidanceDto {
    /// Constant direction in the command frame and constant throttle.
    Fixed { direction: [f64; 3], throttle: f64 },
    /// Align with inertial velocity at each evaluation.
    VelocityAligned { throttle: f64 },
}

#[cfg(test)]
mod tests {
    use super::*;

    fn canonical_impulsive_command() -> serde_json::Value {
        serde_json::json!({
            "type": "impulsive",
            "trigger": { "type": "epoch", "epoch_s": 100.0 },
            "delta_v_kms": [0.0, 0.01, 0.0],
            "frame": {
                "basis": "inertial",
                "origin": { "type": "integration_origin" }
            }
        })
    }

    #[test]
    fn canonical_impulsive_command_deserializes() {
        serde_json::from_value::<ManeuverCommandDto>(canonical_impulsive_command())
            .expect("canonical impulsive command should deserialize");
    }

    #[test]
    fn removed_epoch_field_shape_is_rejected() {
        let error = serde_json::from_value::<ManeuverCommandDto>(serde_json::json!({
            "type": "impulsive",
            "epoch_s": 100.0,
            "delta_v_kms": [0.0, 0.01, 0.0],
            "frame": "inertial"
        }))
        .expect_err("the removed flat impulsive shape must not deserialize");

        assert!(
            error.to_string().contains("epoch_s") || error.to_string().contains("trigger"),
            "{error}"
        );
    }

    #[test]
    fn finite_thruster_selection_rejects_more_than_spacecraft_ceiling() {
        let throttles = (0
            ..=native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY)
            .map(|index| serde_json::json!({"name": format!("thruster-{index}"), "throttle": 1.0}))
            .collect::<Vec<_>>();
        let error = serde_json::from_value::<ManeuverCommandDto>(serde_json::json!({
            "type": "finite",
            "thruster_throttles": throttles,
            "trigger": { "type": "epoch", "epoch_s": 100.0 },
            "duration": { "type": "fixed_seconds", "seconds": 10.0 },
            "frame": {
                "basis": "inertial",
                "origin": { "type": "integration_origin" }
            },
            "guidance": {
                "type": "fixed",
                "direction": [1.0, 0.0, 0.0],
                "throttle": 1.0
            }
        }))
        .expect_err("finite thruster selections above the core ceiling must fail at serde");

        assert!(
            error
                .to_string()
                .contains("sequence length exceeds ceiling"),
            "{error}"
        );
    }
}
