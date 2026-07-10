//! Versioned v1 transport DTO for
//! [`native_core::mission::spacecraft::Spacecraft`].

use serde::{Deserialize, Deserializer};

use crate::dto::adcs::AttitudeSubsystemDto;

macro_rules! bounded_spacecraft_vec {
    ($deserialize:ident, $schema:ident, $item:ty, $maximum:expr) => {
        fn $deserialize<'de, D>(deserializer: D) -> Result<Vec<$item>, D::Error>
        where
            D: Deserializer<'de>,
        {
            crate::dto::deserialize_bounded_vec::<_, _, { $maximum }>(deserializer)
        }

        #[cfg(feature = "schema")]
        fn $schema(generator: &mut schemars::r#gen::SchemaGenerator) -> schemars::schema::Schema {
            crate::dto::bounded_vec_schema::<$item, { $maximum }>(generator)
        }
    };
}

bounded_spacecraft_vec!(
    deserialize_payloads,
    schema_payloads,
    String,
    native_core::mission::spacecraft::MAX_SPACECRAFT_PAYLOADS
);
bounded_spacecraft_vec!(
    deserialize_thrusters,
    schema_thrusters,
    ThrusterDto,
    native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY
);
bounded_spacecraft_vec!(
    deserialize_tanks,
    schema_tanks,
    FuelTankDto,
    native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY
);
bounded_spacecraft_vec!(
    deserialize_thruster_tank_map,
    schema_thruster_tank_map,
    usize,
    native_core::mission::spacecraft::MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY
);

fn deserialize_item_name<'de, D>(deserializer: D) -> Result<String, D::Error>
where
    D: Deserializer<'de>,
{
    crate::dto::deserialize_bounded_string::<
        _,
        { native_core::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES },
    >(deserializer)
}

#[cfg(feature = "schema")]
fn schema_item_name(generator: &mut schemars::r#gen::SchemaGenerator) -> schemars::schema::Schema {
    crate::dto::bounded_string_schema::<
        { native_core::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES },
    >(generator)
}

/// Mirror of [`native_core::mission::spacecraft::PhysicalProperties`] wrapped in
/// a [`native_core::mission::spacecraft::Spacecraft`].
///
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SpacecraftDto {
    /// Dry/seed mass in kilograms (must be finite and positive).
    pub mass_kg: f64,
    /// Reference area in square metres (drag/SRP), non-negative.
    pub area_m2: f64,
    /// Drag coefficient (non-negative).
    pub cd: f64,
    /// Radiation-pressure coefficient (non-negative).
    pub cr: f64,
    /// Optional attitude subsystem (mass properties plus actuator/sensor
    /// hardware). Required by ADCS/RPO components.
    #[serde(default)]
    pub attitude: Option<AttitudeSubsystemDto>,
    /// Optional propulsion hardware. This is the same v1 transport shape used
    /// by the Python spacecraft facade.
    #[serde(default)]
    pub propulsion: Option<PropulsionSystemDto>,
    /// Payload names attached to this spacecraft. Detailed payload assessment
    /// geometry remains part of the dedicated `assess-payload` operation;
    /// simulation v1 carries the core spacecraft payload-name capability.
    #[serde(default, deserialize_with = "deserialize_payloads")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_payloads"))]
    pub payloads: Vec<String>,
}

/// Mirror of [`native_core::mission::spacecraft::PropulsionSystem`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PropulsionSystemDto {
    /// Thruster definitions.
    #[serde(deserialize_with = "deserialize_thrusters")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_thrusters"))]
    pub thrusters: Vec<ThrusterDto>,
    /// Fuel-tank definitions.
    #[serde(deserialize_with = "deserialize_tanks")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_tanks"))]
    pub tanks: Vec<FuelTankDto>,
    /// Tank index feeding each thruster, parallel to `thrusters`.
    #[serde(deserialize_with = "deserialize_thruster_tank_map")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_thruster_tank_map"))]
    pub thruster_tank_map: Vec<usize>,
}

/// Mirror of [`native_core::mission::spacecraft::ThrusterSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ThrusterDto {
    /// Stable non-empty thruster name.
    #[serde(deserialize_with = "deserialize_item_name")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_item_name"))]
    pub name: String,
    /// Body-frame mounting position, metres.
    pub position_b: [f64; 3],
    /// Body-frame thrust direction (unit vector).
    pub direction_b: [f64; 3],
    /// Maximum thrust, newtons.
    pub max_thrust_n: f64,
    /// Specific impulse, seconds.
    pub isp_s: f64,
}

/// Mirror of [`native_core::mission::spacecraft::FuelTank`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FuelTankDto {
    /// Stable non-empty tank name.
    #[serde(deserialize_with = "deserialize_item_name")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_item_name"))]
    pub name: String,
    /// Initial fuel mass, kilograms.
    pub fuel_mass_kg: f64,
}
