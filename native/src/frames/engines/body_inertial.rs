use std::collections::HashMap;

use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameId, FrameParamValue, FrameSpec};
use crate::frames::spec::{expect_no_frame_params, normalize_body_name};
use crate::spice::SpiceBackend;

use super::{
    FrameDefinition, FrameEngine, FrameTransformResult, require_reference_positions,
    transform_relative_frame,
};

pub(crate) struct BodyInertialEngine;

pub(crate) const DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::BodyInertial,
    accepted_params: &[],
    parse: parse_spec,
    engine: &BodyInertialEngine,
};

fn parse_spec(
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyInertial, &frame_params)?;
    Ok(FrameSpec::BodyInertial {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

impl FrameEngine for BodyInertialEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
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
}
