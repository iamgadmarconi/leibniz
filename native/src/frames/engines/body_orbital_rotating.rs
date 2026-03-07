use std::collections::HashMap;

use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameId, FrameParamValue, FrameSpec};
use crate::frames::spec::{expect_no_frame_params, normalize_body_name};
use crate::spice::SpiceBackend;

use super::{
    FrameDefinition, FrameEngine, FrameTransformResult, require_reference_positions,
    transform_relative_frame,
};

pub(crate) struct BodyOrbitalRotatingEngine;

pub(crate) const DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::BodyOrbitalRotating,
    accepted_params: &[],
    parse: parse_spec,
    engine: &BodyOrbitalRotatingEngine,
};

fn parse_spec(
    reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::BodyOrbitalRotating, &frame_params)?;
    Ok(FrameSpec::BodyOrbitalRotating {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

impl FrameEngine for BodyOrbitalRotatingEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        let (_, ref_positions) = require_reference_positions("body_orbital_rotating", spec, ctx)?;
        transform_relative_frame(ctx, ref_positions, |position, reference| {
            let dx = position[0] - reference[0];
            let dy = position[1] - reference[1];
            let dz = position[2] - reference[2];
            let theta = -reference[1].atan2(reference[0]);
            let (sin_t, cos_t) = theta.sin_cos();
            [dx * cos_t - dy * sin_t, dx * sin_t + dy * cos_t, dz]
        })
    }
}
