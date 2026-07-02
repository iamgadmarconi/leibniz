use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// A single typed value in a frame's `frame_params` map.
///
/// Frame types (e.g. `cr3bp_rotating`, `sun_inertial`) accept an optional set
/// of named parameters; each parameter is carried as one of these variants and
/// interpreted by [`Frame::parse`](crate::environment::frames::Frame::parse).
#[derive(Clone, Debug, PartialEq)]
pub enum FrameParamValue {
    /// A boolean flag parameter.
    Bool(bool),
    /// An integer-valued parameter.
    Int(i64),
    /// A floating-point-valued parameter.
    Float(f64),
    /// A string-valued parameter (e.g. a body name).
    String(String),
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

/// Canonicalize a frame-type identifier for lookup.
///
/// Trims surrounding whitespace and lowercases the input so that frame-type
/// parsing is case- and whitespace-insensitive (e.g. `" LVLH "` -> `"lvlh"`).
pub fn normalize_frame_type(frame_type: &str) -> String {
    frame_type.trim().to_ascii_lowercase()
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use crate::environment::frames::{Frame, FrameParamValue};

    #[test]
    fn rejects_unexpected_frame_params() {
        let err = Frame::parse(
            "sun_inertial",
            "earth",
            &HashMap::from([("foo".to_string(), FrameParamValue::Int(1))]),
        )
        .expect_err("unexpected params should fail");
        assert!(err.to_string().contains("does not accept frame_params"));
    }

    #[test]
    fn cr3bp_rotating_requires_explicit_primary_and_secondary_bodies() {
        let frame = Frame::parse(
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
        match &frame.origin {
            crate::environment::frames::frame::FrameOrigin::SystemBarycenter {
                primary,
                secondary,
            } => {
                assert_eq!(primary, "earth");
                assert_eq!(secondary, "moon");
            }
            _ => panic!("expected SystemBarycenter origin"),
        }
    }

    #[test]
    fn removed_placeholder_frames_are_not_supported() {
        assert!(Frame::parse("cr3bp_center", "", &HashMap::new()).is_err());
        assert!(Frame::parse("cr3bp_modal", "", &HashMap::new()).is_err());
        assert!(Frame::parse("cr3bp_center_modal", "", &HashMap::new()).is_err());
    }

    #[test]
    fn supported_frame_types_covers_all() {
        let types = Frame::supported_frame_types();
        assert!(types.contains(&"sun_inertial"));
        assert!(types.contains(&"body_inertial"));
        assert!(types.contains(&"body_orbital_rotating"));
        assert!(types.contains(&"body_fixed_rotating"));
        assert!(types.contains(&"cr3bp_rotating"));
        assert!(types.contains(&"lvlh"));
        assert!(types.contains(&"vnb"));
        assert!(types.contains(&"rtn"));
    }
}
