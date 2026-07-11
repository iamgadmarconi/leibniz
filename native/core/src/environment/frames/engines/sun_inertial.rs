use super::FrameEngine;
use crate::environment::frames::frame::{Frame, FrameAxes, FrameOrigin, InertialAxes};

pub(super) struct SunInertialEngine;

impl FrameEngine for SunInertialEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        matches!(
            (&frame.origin, &frame.axes),
            (FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000))
        )
    }
}
