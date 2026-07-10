use super::FrameEngine;
use crate::environment::frames::frame::{Frame, FrameAxes, FrameOrigin};

pub(super) struct BodyOrbitalRotatingEngine;

impl FrameEngine for BodyOrbitalRotatingEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        // Synodic axes without SystemBarycenter origin (CR3BP handled separately).
        matches!(&frame.axes, FrameAxes::Synodic { .. })
            && !matches!(&frame.origin, FrameOrigin::SystemBarycenter { .. })
    }
}
