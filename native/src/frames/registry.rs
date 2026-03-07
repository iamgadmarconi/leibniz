use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};

use super::spec::{
    FrameId, FrameParamValue, FrameSpec, expect_no_frame_params, normalize_body_name,
    normalize_frame_type, reject_unknown_params, required_string_param,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FrameCapabilities {
    pub flat_transform: bool,
    pub ground_track: bool,
    pub requires_time_context: bool,
}

pub(crate) struct FrameDefinition {
    pub id: FrameId,
    pub accepted_params: &'static [&'static str],
    pub capabilities: FrameCapabilities,
    pub parse: fn(&str, HashMap<String, FrameParamValue>) -> LeibnizResult<FrameSpec>,
}

const SIMPLE_CAPABILITIES: FrameCapabilities = FrameCapabilities {
    flat_transform: true,
    ground_track: true,
    requires_time_context: false,
};

const SUN_CAPABILITIES: FrameCapabilities = FrameCapabilities {
    flat_transform: true,
    ground_track: false,
    requires_time_context: false,
};

const BODY_FIXED_CAPABILITIES: FrameCapabilities = FrameCapabilities {
    flat_transform: false,
    ground_track: true,
    requires_time_context: true,
};

const CR3BP_CAPABILITIES: FrameCapabilities = FrameCapabilities {
    flat_transform: false,
    ground_track: true,
    requires_time_context: false,
};

const SUN_INERTIAL_DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::SunInertial,
    accepted_params: &[],
    capabilities: SUN_CAPABILITIES,
    parse: parse_sun_inertial,
};

const BODY_INERTIAL_DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::BodyInertial,
    accepted_params: &[],
    capabilities: SIMPLE_CAPABILITIES,
    parse: parse_body_inertial,
};

const BODY_ORBITAL_ROTATING_DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::BodyOrbitalRotating,
    accepted_params: &[],
    capabilities: SIMPLE_CAPABILITIES,
    parse: parse_body_orbital_rotating,
};

const BODY_FIXED_ROTATING_DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::BodyFixedRotating,
    accepted_params: &[],
    capabilities: BODY_FIXED_CAPABILITIES,
    parse: parse_body_fixed_rotating,
};

const CR3BP_ROTATING_DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::Cr3bpRotating,
    accepted_params: &["primary_body", "secondary_body"],
    capabilities: CR3BP_CAPABILITIES,
    parse: parse_cr3bp_rotating,
};

pub(crate) fn frame_definitions() -> [&'static FrameDefinition; 5] {
    [
        &SUN_INERTIAL_DEFINITION,
        &BODY_INERTIAL_DEFINITION,
        &BODY_ORBITAL_ROTATING_DEFINITION,
        &BODY_FIXED_ROTATING_DEFINITION,
        &CR3BP_ROTATING_DEFINITION,
    ]
}

pub(crate) fn lookup_frame_definition(frame_type: &str) -> Option<&'static FrameDefinition> {
    let normalized = normalize_frame_type(frame_type);
    frame_definitions()
        .into_iter()
        .find(|definition| definition.id.as_str() == normalized)
}

pub(crate) fn frame_definition_by_id(frame_id: FrameId) -> &'static FrameDefinition {
    frame_definitions()
        .into_iter()
        .find(|definition| definition.id == frame_id)
        .expect("frame definition must exist for every frame id")
}

pub(crate) fn parse_frame_spec(
    frame_type: &str,
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    let definition = lookup_frame_definition(frame_type).ok_or_else(|| {
        let supported = FrameId::supported_ids().join("|");
        LeibnizError::ValueError(format!(
            "unknown frame_type '{}', expected {}",
            normalize_frame_type(frame_type),
            supported
        ))
    })?;
    (definition.parse)(reference_body, frame_params)
}

fn parse_sun_inertial(
    _reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::SunInertial, &frame_params)?;
    Ok(FrameSpec::SunInertial)
}

fn parse_body_inertial(
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyInertial, &frame_params)?;
    Ok(FrameSpec::BodyInertial {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

fn parse_body_orbital_rotating(
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyOrbitalRotating, &frame_params)?;
    Ok(FrameSpec::BodyOrbitalRotating {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

fn parse_body_fixed_rotating(
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyFixedRotating, &frame_params)?;
    Ok(FrameSpec::BodyFixedRotating {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

fn parse_cr3bp_rotating(
    _reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    let primary_body =
        required_string_param(FrameId::Cr3bpRotating, &frame_params, "primary_body")?;
    let secondary_body =
        required_string_param(FrameId::Cr3bpRotating, &frame_params, "secondary_body")?;
    reject_unknown_params(FrameId::Cr3bpRotating, &frame_params)?;
    if primary_body == secondary_body {
        return Err(LeibnizError::ValueError(
            "cr3bp_rotating requires distinct primary_body and secondary_body".into(),
        ));
    }
    Ok(FrameSpec::Cr3bpRotating {
        primary_body,
        secondary_body,
    })
}
