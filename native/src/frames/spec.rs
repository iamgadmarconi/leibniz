use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};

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
        match normalize_frame_type(frame_type).as_str() {
            "sun_inertial" => Some(Self::SunInertial),
            "body_inertial" => Some(Self::BodyInertial),
            "body_orbital_rotating" => Some(Self::BodyOrbitalRotating),
            "body_fixed_rotating" => Some(Self::BodyFixedRotating),
            "cr3bp_rotating" => Some(Self::Cr3bpRotating),
            _ => None,
        }
    }

    pub fn supported_ids() -> Vec<&'static str> {
        vec![
            Self::SunInertial.as_str(),
            Self::BodyInertial.as_str(),
            Self::BodyOrbitalRotating.as_str(),
            Self::BodyFixedRotating.as_str(),
            Self::Cr3bpRotating.as_str(),
        ]
    }

    pub fn accepted_params(self) -> &'static [&'static str] {
        match self {
            Self::Cr3bpRotating => &["primary_body", "secondary_body"],
            _ => &[],
        }
    }

    pub fn capabilities(self) -> FrameCapabilities {
        match self {
            Self::SunInertial => FrameCapabilities {
                flat_transform: true,
                ground_track: false,
                requires_time_context: false,
            },
            Self::BodyFixedRotating => FrameCapabilities {
                flat_transform: false,
                ground_track: true,
                requires_time_context: true,
            },
            Self::BodyInertial | Self::BodyOrbitalRotating | Self::Cr3bpRotating => {
                FrameCapabilities {
                    flat_transform: true,
                    ground_track: true,
                    requires_time_context: false,
                }
            }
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
                let primary_body =
                    required_string_param(FrameId::Cr3bpRotating, &frame_params, "primary_body")?;
                let secondary_body = required_string_param(
                    FrameId::Cr3bpRotating,
                    &frame_params,
                    "secondary_body",
                )?;
                reject_unknown_params(FrameId::Cr3bpRotating, &frame_params)?;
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

    pub fn capabilities(&self) -> FrameCapabilities {
        self.frame_id().capabilities()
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
    use super::{FrameId, FrameParamValue, FrameSpec};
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
}
