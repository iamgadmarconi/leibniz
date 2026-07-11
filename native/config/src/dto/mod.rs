//! Serde mirror DTOs for the JSON-config-driven interface.
//!
//! These DTOs are the ONLY place serde lives. `native-core` has no serde
//! derives, so each DTO is a faithful, public-surface mirror of a core type
//! that converts into the real core type through the core's *validated*
//! constructors (see [`crate::translate`]). DTOs do only string-enum parsing;
//! all structural validation is delegated to the core `::new()` constructors
//! and the `Validatable`/`Validated<T>` pattern.

use std::{fmt, marker::PhantomData};

use serde::{Deserialize, Deserializer, de};

pub(crate) const RETAINED_DATA_LIMIT_ERROR: &str = "retained-data sequence length exceeds ceiling";

/// Deserialize a sequence without allocating or lowering more than `MAX`
/// typed entries. The operation-level validators remain the semantic
/// authority; this is the early retained-data guard at the serde boundary.
pub(crate) fn deserialize_bounded_vec<'de, D, T, const MAX: usize>(
    deserializer: D,
) -> Result<Vec<T>, D::Error>
where
    D: Deserializer<'de>,
    T: Deserialize<'de>,
{
    struct BoundedVecVisitor<T, const MAX: usize>(PhantomData<T>);

    impl<'de, T, const MAX: usize> de::Visitor<'de> for BoundedVecVisitor<T, MAX>
    where
        T: Deserialize<'de>,
    {
        type Value = Vec<T>;

        fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(formatter, "a sequence containing at most {MAX} entries")
        }

        fn visit_seq<A>(self, mut sequence: A) -> Result<Self::Value, A::Error>
        where
            A: de::SeqAccess<'de>,
        {
            if sequence.size_hint().is_some_and(|length| length > MAX) {
                return Err(de::Error::custom(format!(
                    "{RETAINED_DATA_LIMIT_ERROR} {MAX}"
                )));
            }
            let mut values = Vec::with_capacity(sequence.size_hint().unwrap_or(0).min(MAX));
            while values.len() < MAX {
                let Some(value) = sequence.next_element()? else {
                    return Ok(values);
                };
                values.push(value);
            }
            if sequence.next_element::<de::IgnoredAny>()?.is_some() {
                return Err(de::Error::custom(format!(
                    "{RETAINED_DATA_LIMIT_ERROR} {MAX}"
                )));
            }
            Ok(values)
        }
    }

    deserializer.deserialize_seq(BoundedVecVisitor::<T, MAX>(PhantomData))
}

/// Deserialize a string while enforcing the canonical retained UTF-8 byte
/// ceiling used by the corresponding core identifier or name.
pub(crate) fn deserialize_bounded_string<'de, D, const MAX: usize>(
    deserializer: D,
) -> Result<String, D::Error>
where
    D: Deserializer<'de>,
{
    let value = String::deserialize(deserializer)?;
    if value.len() > MAX {
        return Err(de::Error::custom(format!(
            "retained-data string length {} exceeds ceiling {MAX}",
            value.len()
        )));
    }
    Ok(value)
}

/// Optional counterpart to [`deserialize_bounded_string`].
pub(crate) fn deserialize_bounded_optional_string<'de, D, const MAX: usize>(
    deserializer: D,
) -> Result<Option<String>, D::Error>
where
    D: Deserializer<'de>,
{
    let value = Option::<String>::deserialize(deserializer)?;
    if let Some(value) = &value
        && value.len() > MAX
    {
        return Err(de::Error::custom(format!(
            "retained-data string length {} exceeds ceiling {MAX}",
            value.len()
        )));
    }
    Ok(value)
}

/// Derive a vector schema whose `maxItems` comes from the same canonical
/// constant as [`deserialize_bounded_vec`].
#[cfg(feature = "schema")]
pub(crate) fn bounded_vec_schema<T, const MAX: usize>(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema
where
    T: schemars::JsonSchema,
{
    use schemars::JsonSchema;

    let mut schema = Vec::<T>::json_schema(generator);
    let schemars::schema::Schema::Object(schema_object) = &mut schema else {
        return schema;
    };
    schema_object.array().max_items = Some(
        MAX.try_into()
            .expect("bounded vector schema ceiling must fit JSON Schema's u32 maxItems"),
    );
    schema
}

/// Derive a string schema whose `maxLength` comes from the same canonical
/// constant as [`deserialize_bounded_string`]. The cap is expressed in UTF-8
/// bytes at runtime; JSON Schema's `maxLength` is a conservative, adapter-
/// visible character ceiling for ASCII identifiers.
#[cfg(feature = "schema")]
pub(crate) fn bounded_string_schema<const MAX: usize>(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    use schemars::JsonSchema;

    let mut schema = String::json_schema(generator);
    let schemars::schema::Schema::Object(schema_object) = &mut schema else {
        return schema;
    };
    schema_object.string().max_length = Some(
        MAX.try_into()
            .expect("bounded string schema ceiling must fit JSON Schema's u32 maxLength"),
    );
    schema
}

/// Optional counterpart to [`bounded_string_schema`].
#[cfg(feature = "schema")]
pub(crate) fn bounded_optional_string_schema<const MAX: usize>(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    use schemars::JsonSchema;

    let mut schema = Option::<String>::json_schema(generator);
    let schemars::schema::Schema::Object(schema_object) = &mut schema else {
        return schema;
    };
    // schemars 0.8 represents Option<String> as a string instance type plus
    // null. Its shared string validation applies to the string branch.
    schema_object.string().max_length = Some(
        MAX.try_into()
            .expect("bounded optional string ceiling must fit JSON Schema's u32 maxLength"),
    );
    schema
}

pub mod adcs;
pub mod analysis;
pub mod assess;
pub mod comms;
pub mod cr3bp;
pub mod dynamics;
pub mod environment;
pub mod lane_dynamics;
pub mod maneuvers;
pub mod options;
pub mod planning;
pub mod power;
pub mod rpo;
pub mod scenario;
pub mod simulation;
pub mod spacecraft;
pub mod state;
pub mod transfers;

pub use environment::{
    CustomBodyDto, CustomBodyEphemerisDto, CustomBodyRegistrationPolicyDto, EnvironmentSetupDto,
};
pub use maneuvers::{ManeuverCommandDto, ManeuverPlanDto};
pub use options::PropagationOptionsDto;
pub use scenario::ScenarioSpecDto;
pub use simulation::SimulationDto;
pub use spacecraft::SpacecraftDto;
pub use state::SpacecraftStateDto;

#[cfg(test)]
mod tests {
    use serde::Deserialize;

    use super::deserialize_bounded_vec;

    fn deserialize_two<'de, D>(deserializer: D) -> Result<Vec<u64>, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        deserialize_bounded_vec::<_, _, 2>(deserializer)
    }

    #[derive(Debug, Deserialize)]
    struct TwoValues {
        #[serde(deserialize_with = "deserialize_two")]
        values: Vec<u64>,
    }

    #[test]
    fn bounded_vector_deserializer_rejects_excess_entries() {
        let exact: TwoValues = serde_json::from_value(serde_json::json!({"values": [1, 2]}))
            .expect("the exact ceiling should deserialize");
        assert_eq!(exact.values, vec![1, 2]);

        let error = serde_json::from_value::<TwoValues>(serde_json::json!({
            "values": [1, 2, 3]
        }))
        .expect_err("the serde boundary must reject excessive retained entries");
        assert!(error.to_string().contains("ceiling 2"), "{error}");
    }
}
