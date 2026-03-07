use crate::errors::LeibnizResult;
use crate::frames::{FrameContext, FrameSpec};
use crate::spice::SpiceBackend;

use super::{FrameEngine, FrameTransformResult, clone_trajectory_states};

pub(crate) struct SunInertialEngine;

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
