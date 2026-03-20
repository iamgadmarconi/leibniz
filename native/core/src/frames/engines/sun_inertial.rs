use std::collections::HashMap;

use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameParamValue, FrameSpec};
use crate::spice::SpiceBackend;

use super::super::spec::{FrameCapabilities, FrameDescriptor, FrameId, expect_no_frame_params};
use super::{FrameTransformResult, clone_trajectory_states};

pub(crate) const fn descriptor() -> FrameDescriptor {
    FrameDescriptor {
        id: FrameId::SunInertial,
        id_name: "sun_inertial",
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: true,
            ground_track: false,
            requires_time_context: false,
        },
        parse_spec,
        transform: transform_with_spice,
        flat_transform: Some(flat_transform),
    }
}

fn parse_spec(
    _reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::SunInertial, frame_params)?;
    Ok(FrameSpec::SunInertial)
}

fn transform_with_spice(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    transform(spec, ctx)
}

fn flat_transform(
    positions_flat: &[f64],
    _ref_positions_flat: &[f64],
    _n_points: usize,
) -> Vec<f64> {
    positions_flat.to_vec()
}

pub(crate) fn transform(
    _spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    Ok((
        ctx.body_ephemeris.clone(),
        clone_trajectory_states(ctx.trajectory_states),
    ))
}
