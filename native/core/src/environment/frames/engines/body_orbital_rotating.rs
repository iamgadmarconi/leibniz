// Uses a simplified 2D rotation (atan2 in XY plane) equivalent to the general
// synodic_rotation_matrix for coplanar orbits. The orientation module
// (orientation::synodic_to_j2000) is canonical for single-epoch queries.
// Batch mode operates on pre-fetched position arrays for performance.

use super::{FrameEngine, FrameTransformResult, require_reference_positions, transform_relative_frame};
use crate::{
    runtime::context::Context,
    runtime::errors::LeibnizResult,
    environment::frames::{
        FrameContext,
        frame::{Frame, FrameAxes, FrameOrigin},
    },
};

pub(super) struct BodyOrbitalRotatingEngine;

impl FrameEngine for BodyOrbitalRotatingEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        // Matches Synodic axes for non-SystemBarycenter origins
        // (SystemBarycenter+Synodic is handled by Cr3bpRotatingEngine).
        matches!(&frame.axes, FrameAxes::Synodic { .. })
            && !matches!(&frame.origin, FrameOrigin::SystemBarycenter { .. })
    }

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        transform(ctx, frame, frame_ctx)
    }
}

pub(crate) fn transform(
    _ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (_, ref_positions) =
        require_reference_positions("body_orbital_rotating", frame, frame_ctx)?;
    transform_relative_frame(frame_ctx, ref_positions, |position, reference| {
        let dx = position[0] - reference[0];
        let dy = position[1] - reference[1];
        let dz = position[2] - reference[2];
        let theta = -reference[1].atan2(reference[0]);
        let (sin_t, cos_t) = theta.sin_cos();
        [dx * cos_t - dy * sin_t, dx * sin_t + dy * cos_t, dz]
    })
}
