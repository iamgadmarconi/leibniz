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
    Cr3bpCenter,
    Cr3bpModal,
    Cr3bpCenterModal,
}

impl FrameId {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::SunInertial => "sun_inertial",
            Self::BodyInertial => "body_inertial",
            Self::BodyOrbitalRotating => "body_orbital_rotating",
            Self::BodyFixedRotating => "body_fixed_rotating",
            Self::Cr3bpRotating => "cr3bp_rotating",
            Self::Cr3bpCenter => "cr3bp_center",
            Self::Cr3bpModal => "cr3bp_modal",
            Self::Cr3bpCenterModal => "cr3bp_center_modal",
        }
    }

    pub fn parse(frame_type: &str) -> Option<Self> {
        match normalize_frame_type(frame_type).as_str() {
            "sun_inertial" => Some(Self::SunInertial),
            "body_inertial" => Some(Self::BodyInertial),
            "body_orbital_rotating" => Some(Self::BodyOrbitalRotating),
            "body_fixed_rotating" => Some(Self::BodyFixedRotating),
            "cr3bp_rotating" => Some(Self::Cr3bpRotating),
            "cr3bp_center" => Some(Self::Cr3bpCenter),
            "cr3bp_modal" => Some(Self::Cr3bpModal),
            "cr3bp_center_modal" => Some(Self::Cr3bpCenterModal),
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
            Self::Cr3bpCenter.as_str(),
            Self::Cr3bpModal.as_str(),
            Self::Cr3bpCenterModal.as_str(),
        ]
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EmptyFrameParams;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FrameParams {
    None(EmptyFrameParams),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FrameSpec {
    pub frame_id: FrameId,
    pub reference_body: String,
    pub params: FrameParams,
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

        if !frame_params.is_empty() {
            let mut keys = frame_params.keys().cloned().collect::<Vec<_>>();
            keys.sort();
            return Err(LeibnizError::ValueError(format!(
                "frame '{}' does not accept frame_params; unexpected keys: {}",
                frame_id.as_str(),
                keys.join(", ")
            )));
        }

        Ok(Self {
            frame_id,
            reference_body: reference_body.trim().to_ascii_lowercase(),
            params: FrameParams::None(EmptyFrameParams),
        })
    }

    pub fn frame_type(&self) -> &'static str {
        self.frame_id.as_str()
    }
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
    use super::{FrameParamValue, FrameSpec, normalize_frame_type};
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
}
