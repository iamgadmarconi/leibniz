use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;

use crate::frames::{FrameBody, FrameBundle, FrameContext, FrameSpec, resolve_body_positions};

pub(crate) mod body_fixed_rotating;
pub(crate) mod body_inertial;
pub(crate) mod body_orbital_rotating;
pub(crate) mod cr3bp_rotating;
pub(crate) mod sun_inertial;

pub(crate) type FrameTransformResult = (FrameBundle, Option<Vec<Vec<f64>>>);

pub(crate) trait FrameEngine: Send + Sync {
    fn transform(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult>;
}

pub(crate) fn require_reference_positions<'a>(
    frame_name: &str,
    spec: &'a FrameSpec,
    ctx: &'a FrameContext<'_>,
) -> LeibnizResult<(&'a str, &'a [[f64; 3]])> {
    let reference_body = spec.reference_body().ok_or_else(|| {
        LeibnizError::ValueError(format!("{frame_name} requires a reference body"))
    })?;
    let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body).ok_or_else(|| {
        LeibnizError::ValueError(format!(
            "reference body '{}' not in cached data",
            reference_body
        ))
    })?;
    Ok((reference_body, ref_positions))
}

pub(crate) fn validate_body_length(
    label: &str,
    actual_len: usize,
    expected_len: usize,
) -> LeibnizResult<()> {
    if actual_len != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "{label} length {actual_len} does not match reference length {expected_len}"
        )));
    }
    Ok(())
}

pub(crate) fn clone_trajectory_states(
    states: Option<&[Vec<f64>]>,
) -> Option<Vec<Vec<f64>>> {
    states.map(|rows| rows.to_vec())
}

pub(crate) fn frame_body(name: &str, positions: Vec<[f64; 3]>) -> FrameBody {
    FrameBody {
        name: name.to_string(),
        positions,
    }
}
