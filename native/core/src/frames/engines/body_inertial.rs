use std::collections::HashMap;

use super::{
    super::{
        math,
        spec::{
            FrameCapabilities, FrameDescriptor, FrameId, expect_no_frame_params,
            normalize_body_name,
        },
    },
    FrameTransformResult, require_reference_positions, transform_relative_frame,
};
use crate::{
    errors::LeibnizResult,
    frames::{FrameContext, FrameParamValue, FrameSpec},
    spice::SpiceBackend,
};

pub(crate) const fn descriptor() -> FrameDescriptor {
    FrameDescriptor {
        id: FrameId::BodyInertial,
        id_name: "body_inertial",
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: true,
            ground_track: true,
            requires_time_context: false,
        },
        parse_spec,
        transform: transform_with_spice,
        flat_transform: Some(flat_transform),
    }
}

fn parse_spec(
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyInertial, frame_params)?;
    Ok(FrameSpec::BodyInertial {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

fn transform_with_spice(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    transform(spec, ctx)
}

fn flat_transform(positions_flat: &[f64], ref_positions_flat: &[f64], n_points: usize) -> Vec<f64> {
    math::body_inertial(positions_flat, ref_positions_flat, n_points)
}

pub(crate) fn transform(
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (_, ref_positions) = require_reference_positions("body_inertial", spec, ctx)?;
    transform_relative_frame(ctx, ref_positions, |position, reference| {
        [
            position[0] - reference[0],
            position[1] - reference[1],
            position[2] - reference[2],
        ]
    })
}
