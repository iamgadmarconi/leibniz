use std::collections::HashMap;

use super::{FrameContext, engines::FrameTransformResult};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    spice::SpiceBackend,
};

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
    Lvlh,
    Vnb,
    Rtn,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameCapabilities {
    pub flat_transform: bool,
    pub requires_time_context: bool,
}

type FrameParseFn = fn(&str, &HashMap<String, FrameParamValue>) -> LeibnizResult<FrameSpec>;
type FrameTransformFn = fn(
    Option<&dyn SpiceBackend>,
    &FrameSpec,
    &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult>;
type FlatTransformFn = fn(&[f64], &[f64], usize) -> Vec<f64>;

pub(crate) struct FrameDescriptor {
    pub id: FrameId,
    pub id_name: &'static str,
    pub accepted_params: &'static [&'static str],
    pub capabilities: FrameCapabilities,
    pub parse_spec: FrameParseFn,
    pub transform: FrameTransformFn,
    pub flat_transform: Option<FlatTransformFn>,
}

const FRAME_DESCRIPTORS: [FrameDescriptor; 8] = [
    super::engines::sun_inertial::descriptor(),
    super::engines::body_inertial::descriptor(),
    super::engines::body_orbital_rotating::descriptor(),
    super::engines::body_fixed_rotating::descriptor(),
    super::engines::cr3bp_rotating::descriptor(),
    super::engines::lvlh::descriptor(),
    super::engines::vnb::descriptor(),
    super::engines::rtn::descriptor(),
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
            .filter(|descriptor| descriptor.capabilities.flat_transform)
            .map(FrameDescriptor::id_name)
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
        self.id_name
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
    Lvlh {
        reference_body: String,
    },
    Vnb {
        reference_body: String,
    },
    Rtn {
        reference_body: String,
    },
}

impl FrameSpec {
    pub fn parse(
        frame_type: &str,
        reference_body: &str,
        frame_params: &HashMap<String, FrameParamValue>,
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
            Self::Lvlh { .. } => FrameId::Lvlh,
            Self::Vnb { .. } => FrameId::Vnb,
            Self::Rtn { .. } => FrameId::Rtn,
        }
    }

    pub fn frame_type(&self) -> &'static str {
        self.frame_id().as_str()
    }

    pub fn reference_body(&self) -> Option<&str> {
        match self {
            Self::BodyInertial { reference_body }
            | Self::BodyOrbitalRotating { reference_body }
            | Self::BodyFixedRotating { reference_body }
            | Self::Lvlh { reference_body }
            | Self::Vnb { reference_body }
            | Self::Rtn { reference_body } => Some(reference_body.as_str()),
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
}

impl FrameSpec {
    /// Convert a [`Frame`] back to a [`FrameSpec`] for internal engine dispatch.
    ///
    /// This is the reverse of [`to_frame()`]. Returns an error for frame
    /// combinations not supported by the visualization engine.
    pub(crate) fn from_frame(frame: &super::frame::Frame) -> crate::errors::LeibnizResult<Self> {
        use super::frame::{FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType};
        match (&frame.origin, &frame.axes) {
            (FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000)) => {
                Ok(Self::SunInertial)
            }
            (FrameOrigin::CentralBody(body), FrameAxes::Inertial(_)) => {
                Ok(Self::BodyInertial { reference_body: body.clone() })
            }
            (FrameOrigin::CentralBody(body), FrameAxes::Synodic { .. }) => {
                Ok(Self::BodyOrbitalRotating { reference_body: body.clone() })
            }
            (FrameOrigin::CentralBody(body), FrameAxes::BodyFixed(_)) => {
                Ok(Self::BodyFixedRotating { reference_body: body.clone() })
            }
            (FrameOrigin::SystemBarycenter { primary, secondary }, FrameAxes::Synodic { .. }) => {
                Ok(Self::Cr3bpRotating {
                    primary_body: primary.clone(),
                    secondary_body: secondary.clone(),
                })
            }
            (FrameOrigin::CentralBody(body), FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh)) => {
                Ok(Self::Lvlh { reference_body: body.clone() })
            }
            (FrameOrigin::CentralBody(body), FrameAxes::LocalOrbital(LocalOrbitalType::Vnb)) => {
                Ok(Self::Vnb { reference_body: body.clone() })
            }
            (FrameOrigin::CentralBody(body), FrameAxes::LocalOrbital(LocalOrbitalType::Rtn)) => {
                Ok(Self::Rtn { reference_body: body.clone() })
            }
            _ => Err(crate::errors::LeibnizError::validation(format!(
                "unsupported frame combination: origin={}, axes={}",
                frame.origin, frame.axes
            )))
        }
    }

    /// Convert this display-frame spec to a trajectory [`Frame`] (Origin + Axes).
    ///
    /// The `FrameSpec` from the visualization system maps to the trajectory
    /// frame type system as follows:
    ///
    /// | FrameSpec variant      | Frame.axes                         | Frame.origin            |
    /// |------------------------|------------------------------------|-------------------------|
    /// | SunInertial            | Inertial(J2000)                    | Sun                     |
    /// | BodyInertial           | Inertial(J2000)                    | CentralBody(body)       |
    /// | BodyOrbitalRotating    | Synodic (body→Sun)                 | CentralBody(body)       |
    /// | BodyFixedRotating      | BodyFixed(body)                    | CentralBody(body)       |
    /// | Cr3bpRotating          | Synodic { primary, secondary }     | SystemBarycenter{p, s}  |
    /// | Lvlh                   | LocalOrbital(Lvlh)                 | CentralBody(body)       |
    /// | Vnb                    | LocalOrbital(Vnb)                  | CentralBody(body)       |
    /// | Rtn                    | LocalOrbital(Rtn)                  | CentralBody(body)       |
    pub fn to_frame(&self) -> super::frame::Frame {
        use super::frame::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType};
        match self {
            Self::SunInertial => Frame::new(
                FrameOrigin::Sun,
                FrameAxes::Inertial(InertialAxes::J2000),
            ),
            Self::BodyInertial { reference_body } => Frame::new(
                FrameOrigin::CentralBody(reference_body.clone()),
                FrameAxes::Inertial(InertialAxes::J2000),
            ),
            Self::BodyOrbitalRotating { reference_body } => Frame::new(
                FrameOrigin::CentralBody(reference_body.clone()),
                FrameAxes::Synodic {
                    primary: reference_body.clone(),
                    secondary: "sun".to_string(),
                },
            ),
            Self::BodyFixedRotating { reference_body } => Frame::new(
                FrameOrigin::CentralBody(reference_body.clone()),
                FrameAxes::BodyFixed(reference_body.clone()),
            ),
            Self::Cr3bpRotating {
                primary_body,
                secondary_body,
            } => Frame::new(
                FrameOrigin::SystemBarycenter {
                    primary: primary_body.clone(),
                    secondary: secondary_body.clone(),
                },
                FrameAxes::Synodic {
                    primary: primary_body.clone(),
                    secondary: secondary_body.clone(),
                },
            ),
            Self::Lvlh { reference_body } => Frame::new(
                FrameOrigin::CentralBody(reference_body.clone()),
                FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
            ),
            Self::Vnb { reference_body } => Frame::new(
                FrameOrigin::CentralBody(reference_body.clone()),
                FrameAxes::LocalOrbital(LocalOrbitalType::Vnb),
            ),
            Self::Rtn { reference_body } => Frame::new(
                FrameOrigin::CentralBody(reference_body.clone()),
                FrameAxes::LocalOrbital(LocalOrbitalType::Rtn),
            ),
        }
    }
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
    let mut keys = frame_params.keys().collect::<Vec<_>>();
    keys.sort();
    let keys_str = keys
        .iter()
        .map(|k| k.as_str())
        .collect::<Vec<_>>()
        .join(", ");
    Err(LeibnizError::ValueError(format!(
        "frame '{}' does not accept frame_params; unexpected keys: {}",
        frame_id.as_str(),
        keys_str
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
        .collect::<Vec<_>>();
    unexpected.sort();
    if unexpected.is_empty() {
        return Ok(());
    }
    let keys_str = unexpected
        .iter()
        .map(|k| k.as_str())
        .collect::<Vec<_>>()
        .join(", ");
    Err(LeibnizError::ValueError(format!(
        "frame '{}' does not accept frame_params keys: {}",
        frame_id.as_str(),
        keys_str
    )))
}

pub fn normalize_frame_type(frame_type: &str) -> String {
    frame_type.trim().to_ascii_lowercase()
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::{FrameId, FrameParamValue, FrameSpec, descriptors};

    #[test]
    fn rejects_unexpected_frame_params() {
        let err = FrameSpec::parse(
            "sun_inertial",
            "earth",
            &HashMap::from([("foo".to_string(), FrameParamValue::Int(1))]),
        )
        .expect_err("unexpected params should fail");
        assert!(err.to_string().contains("does not accept frame_params"));
    }

    #[test]
    fn cr3bp_rotating_requires_explicit_primary_and_secondary_bodies() {
        let spec = FrameSpec::parse(
            "cr3bp_rotating",
            "",
            &HashMap::from([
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
        assert!(FrameId::parse("vnb").is_some());
        assert!(FrameId::parse("rtn").is_some());
    }
}
