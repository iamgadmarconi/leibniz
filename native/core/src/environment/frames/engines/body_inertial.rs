use super::FrameEngine;
use crate::environment::frames::frame::{Frame, FrameAxes, FrameOrigin, InertialAxes};

pub(super) struct BodyInertialEngine;

impl FrameEngine for BodyInertialEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        // Any inertial axes except Sun+J2000 (handled by SunInertialEngine).
        matches!(&frame.axes, FrameAxes::Inertial(_))
            && !matches!(
                (&frame.origin, &frame.axes),
                (FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000))
            )
    }
}
