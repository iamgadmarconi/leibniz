use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};

#[derive(Clone, Debug, PartialEq)]
pub enum FrameParamValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    String(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameDescriptor {
    pub id: FrameId,
    pub accepted_params: &'static [&'static str],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FrameId {
    SunInertial,
    BodyInertial,
    BodyOrbitalRotating,
    BodyFixedRotating,
    Cr3bpRotating,
}

impl FrameId {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::SunInertial => "sun_inertial",
            Self::BodyInertial => "body_inertial",
            Self::BodyOrbitalRotating => "body_orbital_rotating",
            Self::BodyFixedRotating => "body_fixed_rotating",
            Self::Cr3bpRotating => "cr3bp_rotating",
        }
    }

    pub fn parse(frame_type: &str) -> Option<Self> {
        let normalized = normalize_frame_type(frame_type);
        frame_descriptors()
            .into_iter()
            .find(|descriptor| descriptor.id.as_str() == normalized)
            .map(|descriptor| descriptor.id)
    }

    pub fn supported_ids() -> Vec<&'static str> {
        frame_descriptors()
            .into_iter()
            .map(|descriptor| descriptor.id.as_str())
            .collect()
    }
}

pub fn frame_descriptors() -> [FrameDescriptor; 5] {
    [
        FrameDescriptor {
            id: FrameId::SunInertial,
            accepted_params: &[],
        },
        FrameDescriptor {
            id: FrameId::BodyInertial,
            accepted_params: &[],
        },
        FrameDescriptor {
            id: FrameId::BodyOrbitalRotating,
            accepted_params: &[],
        },
        FrameDescriptor {
            id: FrameId::BodyFixedRotating,
            accepted_params: &[],
        },
        FrameDescriptor {
            id: FrameId::Cr3bpRotating,
            accepted_params: &["primary_body", "secondary_body"],
        },
    ]
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameSpec {
    SunInertial,
    BodyInertial { reference_body: String },
    BodyOrbitalRotating { reference_body: String },
    BodyFixedRotating { reference_body: String },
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

        match frame_id {
            FrameId::SunInertial => {
                expect_no_frame_params(frame_id, &frame_params)?;
                Ok(Self::SunInertial)
            }
            FrameId::BodyInertial => {
                expect_no_frame_params(frame_id, &frame_params)?;
                Ok(Self::BodyInertial {
                    reference_body: normalize_body_name(reference_body, "reference_body")?,
                })
            }
            FrameId::BodyOrbitalRotating => {
                expect_no_frame_params(frame_id, &frame_params)?;
                Ok(Self::BodyOrbitalRotating {
                    reference_body: normalize_body_name(reference_body, "reference_body")?,
                })
            }
            FrameId::BodyFixedRotating => {
                expect_no_frame_params(frame_id, &frame_params)?;
                Ok(Self::BodyFixedRotating {
                    reference_body: normalize_body_name(reference_body, "reference_body")?,
                })
            }
            FrameId::Cr3bpRotating => {
                let primary_body = required_string_param(&frame_params, "primary_body")?;
                let secondary_body = required_string_param(&frame_params, "secondary_body")?;
                reject_unknown_params(frame_id, &frame_params, &["primary_body", "secondary_body"])?;
                if primary_body == secondary_body {
                    return Err(LeibnizError::ValueError(
                        "cr3bp_rotating requires distinct primary_body and secondary_body".into(),
                    ));
                }
                Ok(Self::Cr3bpRotating {
                    primary_body,
                    secondary_body,
                })
            }
        }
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
}

fn normalize_body_name(body_name: &str, label: &str) -> LeibnizResult<String> {
    let normalized = body_name.trim().to_ascii_lowercase();
    if normalized.is_empty() {
        return Err(LeibnizError::ValueError(format!(
            "{label} must be a non-empty string"
        )));
    }
    Ok(normalized)
}

fn required_string_param(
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
            FrameId::Cr3bpRotating.as_str()
        ))),
    }
}

fn expect_no_frame_params(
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

fn reject_unknown_params(
    frame_id: FrameId,
    frame_params: &HashMap<String, FrameParamValue>,
    expected_keys: &[&str],
) -> LeibnizResult<()> {
    let mut unexpected = frame_params
        .keys()
        .filter(|key| !expected_keys.iter().any(|expected| expected == &key.as_str()))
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
    let ft = frame_type.trim().to_ascii_lowercase();
    if ft == "body_rotating" {
        FrameId::BodyOrbitalRotating.as_str().to_string()
    } else {
        ft
    }
}

#[cfg(test)]
mod tests {
    use super::{FrameId, FrameParamValue, FrameSpec, normalize_frame_type};
    use std::collections::HashMap;

    #[test]
    fn normalizes_legacy_body_rotating_alias() {
        assert_eq!(
            normalize_frame_type("body_rotating"),
            "body_orbital_rotating"
        );
    }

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
}
