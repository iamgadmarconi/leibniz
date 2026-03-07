use std::collections::HashMap;

use super::spec::FrameId;
use super::{
    FRAME_BODY_FIXED_ROTATING, FRAME_BODY_INERTIAL, FRAME_BODY_ORBITAL_ROTATING,
    FRAME_CR3BP_ROTATING, FRAME_SUN_INERTIAL,
};
use crate::frames::engines::body_fixed_rotating::BodyFixedRotatingEngine;
use crate::frames::engines::body_inertial::BodyInertialEngine;
use crate::frames::engines::body_orbital_rotating::BodyOrbitalRotatingEngine;
use crate::frames::engines::cr3bp_rotating::Cr3bpRotatingEngine;
use crate::frames::engines::sun_inertial::SunInertialEngine;
use crate::frames::engines::FrameEngine;

pub(crate) struct FrameRegistry {
    engines: HashMap<&'static str, Box<dyn FrameEngine>>,
}

impl Default for FrameRegistry {
    fn default() -> Self {
        let mut engines: HashMap<&'static str, Box<dyn FrameEngine>> = HashMap::new();
        engines.insert(FRAME_SUN_INERTIAL, Box::new(SunInertialEngine));
        engines.insert(FRAME_BODY_INERTIAL, Box::new(BodyInertialEngine));
        engines.insert(
            FRAME_BODY_ORBITAL_ROTATING,
            Box::new(BodyOrbitalRotatingEngine),
        );
        engines.insert(FRAME_BODY_FIXED_ROTATING, Box::new(BodyFixedRotatingEngine));
        engines.insert(FRAME_CR3BP_ROTATING, Box::new(Cr3bpRotatingEngine));
        Self { engines }
    }
}

impl FrameRegistry {
    pub(crate) fn resolve(&self, frame_id: FrameId) -> Option<&dyn FrameEngine> {
        self.engines.get(frame_id.as_str()).map(|engine| engine.as_ref())
    }
}
