use pyo3::{exceptions::PyValueError, prelude::*};

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
// Variant names are part of the public Python API; keep the flight-dynamics
// acronym spelling (LVLH) rather than the clippy-preferred casing.
#[expect(
    clippy::upper_case_acronyms,
    reason = "The Python API preserves canonical frame acronyms in these exported enum variants."
)]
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

    #[staticmethod]
    fn from_str(s: &str) -> PyResult<Self> {
        match s.to_ascii_lowercase().as_str() {
            "sun_inertial" => Ok(Self::SunInertial),
            "body_inertial" => Ok(Self::BodyInertial),
            "body_orbital_rotating" => Ok(Self::BodyOrbitalRotating),
            "body_fixed_rotating" => Ok(Self::BodyFixedRotating),
            "cr3bp_rotating" => Ok(Self::Cr3bpRotating),
            "lvlh" => Ok(Self::LVLH),
            _ => Err(PyValueError::new_err(format!("unknown frame type '{s}'"))),
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "FrameType.{}",
            match self {
                Self::SunInertial => "SunInertial",
                Self::BodyInertial => "BodyInertial",
                Self::BodyOrbitalRotating => "BodyOrbitalRotating",
                Self::BodyFixedRotating => "BodyFixedRotating",
                Self::Cr3bpRotating => "Cr3bpRotating",
                Self::LVLH => "LVLH",
            }
        )
    }
}
