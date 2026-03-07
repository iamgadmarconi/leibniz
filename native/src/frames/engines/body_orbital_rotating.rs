use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameSpec};
use crate::spice::SpiceBackend;

use super::{
    FrameEngine, FrameTransformResult, require_reference_positions, transform_relative_frame,
};

pub(crate) struct BodyOrbitalRotatingEngine;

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
