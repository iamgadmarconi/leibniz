use std::collections::HashMap;

use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameId, FrameParamValue, FrameSpec};
use crate::frames::spec::expect_no_frame_params;
use crate::spice::SpiceBackend;

use super::{FrameDefinition, FrameEngine, FrameTransformResult, clone_trajectory_states};

pub(crate) struct SunInertialEngine;

pub(crate) const DEFINITION: FrameDefinition = FrameDefinition {
    id: FrameId::SunInertial,
    accepted_params: &[],
    parse: parse_spec,
    engine: &SunInertialEngine,
};

fn parse_spec(
    _reference_body: &str,
    frame_params: HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::SunInertial, &frame_params)?;
    Ok(FrameSpec::SunInertial)
}

impl FrameEngine for SunInertialEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        _spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        Ok((
            ctx.body_ephemeris.clone(),
            clone_trajectory_states(ctx.trajectory_states),
        ))
    }
}
