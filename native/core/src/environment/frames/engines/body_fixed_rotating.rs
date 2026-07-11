use super::FrameEngine;
use crate::environment::frames::frame::{Frame, FrameAxes};

pub(super) struct BodyFixedRotatingEngine;

impl FrameEngine for BodyFixedRotatingEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        matches!(&frame.axes, FrameAxes::BodyFixed(_))
    }
}
