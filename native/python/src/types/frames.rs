use pyo3::prelude::*;

#[pyclass(eq, eq_int)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameType {
    SunInertial = 0,
    BodyInertial = 1,
    BodyOrbitalRotating = 2,
    BodyFixedRotating = 3,
    Cr3bpRotating = 4,
    LVLH = 5,
}

#[pymethods]
impl FrameType {
    fn as_str(&self) -> &str {
        match self {
            Self::SunInertial => "sun_inertial",
            Self::BodyInertial => "body_inertial",
            Self::BodyOrbitalRotating => "body_orbital_rotating",
            Self::BodyFixedRotating => "body_fixed_rotating",
            Self::Cr3bpRotating => "cr3bp_rotating",
            Self::LVLH => "lvlh",
        }
    }
}
