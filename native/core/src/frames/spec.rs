use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;

use super::{FrameContext, body_inertial, body_rotating};

#[derive(Clone, Debug, PartialEq)]
pub enum FrameParamValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    String(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FrameId {
    SunInertial,
    BodyInertial,
    BodyOrbitalRotating,
    BodyFixedRotating,
    Cr3bpRotating,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameCapabilities {
    pub flat_transform: bool,
    pub ground_track: bool,
    pub requires_time_context: bool,
}

type FrameParseFn = fn(&str, HashMap<String, FrameParamValue>) -> LeibnizResult<FrameSpec>;
type FrameTransformFn = fn(
    Option<&dyn SpiceBackend>,
    &FrameSpec,
    &FrameContext<'_>,
) -> LeibnizResult<super::engines::FrameTransformResult>;
type FlatTransformFn = fn(&[f64], &[f64], usize) -> Vec<f64>;

pub(crate) struct FrameDescriptor {
    pub id: FrameId,
    pub accepted_params: &'static [&'static str],
    pub capabilities: FrameCapabilities,
    pub parse_spec: FrameParseFn,
    pub transform: FrameTransformFn,
    pub flat_transform: Option<FlatTransformFn>,
}

const FRAME_DESCRIPTORS: [FrameDescriptor; 5] = [
    FrameDescriptor {
        id: FrameId::SunInertial,
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: true,
            ground_track: false,
            requires_time_context: false,
        },
        parse_spec: parse_sun_inertial,
        transform: transform_sun_inertial,
        flat_transform: Some(flat_transform_identity),
    },
    FrameDescriptor {
        id: FrameId::BodyInertial,
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: true,
            ground_track: true,
            requires_time_context: false,
        },
        parse_spec: parse_body_inertial,
        transform: transform_body_inertial,
        flat_transform: Some(body_inertial),
    },
    FrameDescriptor {
        id: FrameId::BodyOrbitalRotating,
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: true,
            ground_track: true,
            requires_time_context: false,
        },
        parse_spec: parse_body_orbital_rotating,
        transform: transform_body_orbital_rotating,
        flat_transform: Some(body_rotating),
    },
    FrameDescriptor {
        id: FrameId::BodyFixedRotating,
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: false,
            ground_track: true,
            requires_time_context: true,
        },
        parse_spec: parse_body_fixed_rotating,
        transform: super::engines::body_fixed_rotating::transform,
        flat_transform: None,
    },
    FrameDescriptor {
        id: FrameId::Cr3bpRotating,
        accepted_params: &["primary_body", "secondary_body"],
        capabilities: FrameCapabilities {
            flat_transform: true,
            ground_track: true,
            requires_time_context: false,
        },
        parse_spec: parse_cr3bp_rotating,
        transform: transform_cr3bp_rotating,
        flat_transform: None,
    },
];

pub(crate) fn descriptors() -> &'static [FrameDescriptor] {
    &FRAME_DESCRIPTORS
}

impl FrameId {
    pub(crate) fn descriptor(self) -> &'static FrameDescriptor {
        descriptors()
            .iter()
            .find(|descriptor| descriptor.id == self)
            .expect("frame descriptor must exist for every frame id")
    }

    pub fn as_str(self) -> &'static str {
        self.descriptor().id_name()
    }

    pub fn parse(frame_type: &str) -> Option<Self> {
        let normalized = normalize_frame_type(frame_type);
        descriptors()
            .iter()
            .find(|descriptor| descriptor.id_name() == normalized)
            .map(|descriptor| descriptor.id)
    }

    pub fn supported_ids() -> Vec<&'static str> {
        descriptors().iter().map(FrameDescriptor::id_name).collect()
    }

    pub fn supported_flat_transform_ids() -> Vec<&'static str> {
        descriptors()
            .iter()
            .filter_map(|descriptor| descriptor.flat_transform.map(|_| descriptor.id_name()))
            .collect()
    }

    pub fn accepted_params(self) -> &'static [&'static str] {
        self.descriptor().accepted_params
    }

    pub fn capabilities(self) -> FrameCapabilities {
        self.descriptor().capabilities
    }
}

impl FrameDescriptor {
    fn id_name(&self) -> &'static str {
        match self.id {
            FrameId::SunInertial => "sun_inertial",
            FrameId::BodyInertial => "body_inertial",
            FrameId::BodyOrbitalRotating => "body_orbital_rotating",
            FrameId::BodyFixedRotating => "body_fixed_rotating",
            FrameId::Cr3bpRotating => "cr3bp_rotating",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameSpec {
    SunInertial,
    BodyInertial {
        reference_body: String,
    },
    BodyOrbitalRotating {
        reference_body: String,
    },
    BodyFixedRotating {
        reference_body: String,
    },
    Cr3bpRotating {
        primary_body: String,
        secondary_body: String,
    },
}

impl FrameSpec {
    pub fn parse(
        frame_type: &str,
        reference_body: &str,
        frame_params: HashMap<String, FrameParamValue>,
    ) -> LeibnizResult<Self> {
        let frame_id = FrameId::parse(frame_type).ok_or_else(|| {
            let supported = FrameId::supported_ids().join("|");
            LeibnizError::ValueError(format!(
                "unknown frame_type '{}', expected {}",
                normalize_frame_type(frame_type),
                supported
            ))
        })?;
        (frame_id.descriptor().parse_spec)(reference_body, frame_params)
    }

    pub fn frame_id(&self) -> FrameId {
        match self {
            Self::SunInertial => FrameId::SunInertial,
            Self::BodyInertial { .. } => FrameId::BodyInertial,
            Self::BodyOrbitalRotating { .. } => FrameId::BodyOrbitalRotating,
            Self::BodyFixedRotating { .. } => FrameId::BodyFixedRotating,
            Self::Cr3bpRotating { .. } => FrameId::Cr3bpRotating,
        }
    }

    pub fn frame_type(&self) -> &'static str {
        self.frame_id().as_str()
    }

    pub fn reference_body(&self) -> Option<&str> {
        match self {
            Self::BodyInertial { reference_body }
            | Self::BodyOrbitalRotating { reference_body }
            | Self::BodyFixedRotating { reference_body } => Some(reference_body.as_str()),
            Self::SunInertial | Self::Cr3bpRotating { .. } => None,
        }
    }

    pub fn cr3bp_bodies(&self) -> Option<(&str, &str)> {
        match self {
            Self::Cr3bpRotating {
                primary_body,
                secondary_body,
            } => Some((primary_body.as_str(), secondary_body.as_str())),
            _ => None,
        }
    }

    pub fn capabilities(&self) -> FrameCapabilities {
        self.frame_id().capabilities()
    }

    pub(crate) fn transform(
        &self,
        spice: Option<&dyn SpiceBackend>,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<super::engines::FrameTransformResult> {
        (self.frame_id().descriptor().transform)(spice, self, ctx)
    }
}

fn flat_transform_identity(
    positions_flat: &[f64],
    _ref_positions_flat: &[f64],
    _n_points: usize,
) -> Vec<f64> {
    positions_flat.to_vec()
}

fn transform_sun_inertial(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<super::engines::FrameTransformResult> {
    super::engines::sun_inertial::transform(spec, ctx)
}

fn transform_body_inertial(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<super::engines::FrameTransformResult> {
    super::engines::body_inertial::transform(spec, ctx)
}

fn transform_body_orbital_rotating(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<super::engines::FrameTransformResult> {
    super::engines::body_orbital_rotating::transform(spec, ctx)
}

fn transform_cr3bp_rotating(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<super::engines::FrameTransformResult> {
    super::engines::cr3bp_rotating::transform(spec, ctx)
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

pub(crate) fn normalize_body_name(body_name: &str, label: &str) -> LeibnizResult<String> {
    let normalized = body_name.trim().to_ascii_lowercase();
    if normalized.is_empty() {
        return Err(LeibnizError::ValueError(format!(
            "{label} must be a non-empty string"
        )));
    }
    Ok(normalized)
}

pub(crate) fn required_string_param(
    frame_id: FrameId,
    frame_params: &HashMap<String, FrameParamValue>,
    key: &str,
) -> LeibnizResult<String> {
    match frame_params.get(key) {
        Some(FrameParamValue::String(value)) => normalize_body_name(value, key),
        Some(_) => Err(LeibnizError::ValueError(format!(
            "frame_params['{key}'] must be a string"
        ))),
        None => Err(LeibnizError::ValueError(format!(
            "frame '{}' requires frame_params['{key}']",
            frame_id.as_str()
        ))),
    }
}

pub(crate) fn expect_no_frame_params(
    frame_id: FrameId,
    frame_params: &HashMap<String, FrameParamValue>,
) -> LeibnizResult<()> {
    if frame_params.is_empty() {
        return Ok(());
    }
    let mut keys = frame_params.keys().cloned().collect::<Vec<_>>();
    keys.sort();
    Err(LeibnizError::ValueError(format!(
        "frame '{}' does not accept frame_params; unexpected keys: {}",
        frame_id.as_str(),
        keys.join(", ")
    )))
}

pub(crate) fn reject_unknown_params(
    frame_id: FrameId,
    frame_params: &HashMap<String, FrameParamValue>,
) -> LeibnizResult<()> {
    let mut unexpected = frame_params
        .keys()
        .filter(|key| {
            !frame_id
                .accepted_params()
                .iter()
                .any(|expected| expected == &key.as_str())
        })
        .cloned()
        .collect::<Vec<_>>();
    unexpected.sort();
    if unexpected.is_empty() {
        return Ok(());
    }
    Err(LeibnizError::ValueError(format!(
        "frame '{}' does not accept frame_params keys: {}",
        frame_id.as_str(),
        unexpected.join(", ")
    )))
}

pub fn normalize_frame_type(frame_type: &str) -> String {
    frame_type.trim().to_ascii_lowercase()
}

#[cfg(test)]
mod tests {
    use super::{FrameId, FrameParamValue, FrameSpec, descriptors};
    use std::collections::HashMap;

    #[test]
    fn rejects_unexpected_frame_params() {
        let err = FrameSpec::parse(
            "sun_inertial",
            "earth",
            HashMap::from([("foo".to_string(), FrameParamValue::Int(1))]),
        )
        .expect_err("unexpected params should fail");
        assert!(err.to_string().contains("does not accept frame_params"));
    }

    #[test]
    fn cr3bp_rotating_requires_explicit_primary_and_secondary_bodies() {
        let spec = FrameSpec::parse(
            "cr3bp_rotating",
            "",
            HashMap::from([
                (
                    "primary_body".to_string(),
                    FrameParamValue::String("Earth".to_string()),
                ),
                (
                    "secondary_body".to_string(),
                    FrameParamValue::String("Moon".to_string()),
                ),
            ]),
        )
        .expect("cr3bp params should parse");
        assert_eq!(spec.cr3bp_bodies(), Some(("earth", "moon")));
    }

    #[test]
    fn removed_placeholder_frames_are_not_supported() {
        assert!(FrameId::parse("cr3bp_center").is_none());
        assert!(FrameId::parse("cr3bp_modal").is_none());
        assert!(FrameId::parse("cr3bp_center_modal").is_none());
    }

    #[test]
    fn descriptor_registry_covers_supported_frame_ids() {
        let ids = descriptors()
            .iter()
            .map(|descriptor| descriptor.id_name())
            .collect::<Vec<_>>();
        assert_eq!(ids, FrameId::supported_ids());
        assert_eq!(
            FrameId::supported_flat_transform_ids(),
            vec!["sun_inertial", "body_inertial", "body_orbital_rotating",]
        );
    }
}
