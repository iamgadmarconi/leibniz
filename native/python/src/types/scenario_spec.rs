use native_core::spacecraft::{
    FrameSpec as CoreFrameSpec, PhysicalProperties as CorePhysicalProperties,
    Spacecraft as CoreSpacecraft, SpacecraftState as CoreSpacecraftState, TimeTag,
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::types::burn::ImpulsiveBurn;

// ---------------------------------------------------------------------------
// PyScenarioSpec — high-level scenario config passed from Python
// ---------------------------------------------------------------------------

#[pyclass]
#[derive(Debug)]
pub struct PyScenarioSpec {
    /// "two_body" | "cr3bp" | "nbody"
    pub(crate) dynamics_type: String,
    /// Gravitational parameter — used by two_body
    pub(crate) mu: Option<f64>,
    /// Named CR3BP system id (e.g. "earth_moon")
    pub(crate) cr3bp_system: Option<String>,
    /// Override mu for CR3BP
    pub(crate) cr3bp_mu: Option<f64>,
    /// Body names in the scenario (used by nbody)
    pub(crate) body_names: Vec<String>,
    /// N-body reference epoch (ET seconds)
    pub(crate) nbody_epoch: Option<f64>,
    /// Scenario epoch (ET seconds)
    pub(crate) epoch_et: Option<f64>,
    /// Central body name
    pub(crate) central_body: Option<String>,
    /// Raw perturbations dict from Scenario — parsed in Rust during propagation
    pub(crate) perturbations: Option<Py<PyDict>>,
}

#[pymethods]
impl PyScenarioSpec {
    #[new]
    #[pyo3(signature = (
        dynamics_type,
        mu = None,
        cr3bp_system = None,
        cr3bp_mu = None,
        body_names = None,
        nbody_epoch = None,
        epoch_et = None,
        central_body = None,
        perturbations = None,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        dynamics_type: &str,
        mu: Option<f64>,
        cr3bp_system: Option<String>,
        cr3bp_mu: Option<f64>,
        body_names: Option<Vec<String>>,
        nbody_epoch: Option<f64>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        perturbations: Option<Py<PyDict>>,
    ) -> PyResult<Self> {
        match dynamics_type {
            "two_body" => {
                if mu.is_none() {
                    return Err(PyValueError::new_err("two_body dynamics requires mu"));
                }
            }
            "cr3bp" => {
                if cr3bp_system.is_none() && cr3bp_mu.is_none() {
                    return Err(PyValueError::new_err(
                        "cr3bp dynamics requires cr3bp_system or cr3bp_mu",
                    ));
                }
            }
            "nbody" => {
                if body_names.as_ref().is_none_or(|b| b.is_empty()) {
                    return Err(PyValueError::new_err("nbody dynamics requires body_names"));
                }
                if central_body.is_none() {
                    return Err(PyValueError::new_err(
                        "nbody dynamics requires central_body",
                    ));
                }
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unsupported dynamics_type '{other}'; expected two_body, cr3bp, or nbody"
                )));
            }
        }

        Ok(Self {
            dynamics_type: dynamics_type.to_owned(),
            mu,
            cr3bp_system,
            cr3bp_mu,
            body_names: body_names.unwrap_or_default(),
            nbody_epoch,
            epoch_et,
            central_body,
            perturbations,
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "PyScenarioSpec(dynamics={}, central_body={:?})",
            self.dynamics_type, self.central_body
        )
    }
}

// ---------------------------------------------------------------------------
// PySpacecraftSpec — per-spacecraft config passed from Python
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PySpacecraftSpec {
    pub(crate) name: String,
    pub(crate) mass_kg: f64,
    pub(crate) area_m2: f64,
    pub(crate) cd: f64,
    pub(crate) cr: f64,
    pub(crate) burns: Vec<ImpulsiveBurn>,
    /// Legacy compatibility field for `propagate_scenario_batch`.
    pub(crate) y0: Option<Vec<f64>>,
}

#[pymethods]
impl PySpacecraftSpec {
    #[new]
    #[pyo3(signature = (name, mass_kg, area_m2, cd, cr, burns = None, y0 = None))]
    fn new(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        burns: Option<Vec<ImpulsiveBurn>>,
        y0: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        Self::from_parts(name, mass_kg, area_m2, cd, cr, burns, y0)
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftSpec(name={}, has_y0={})",
            self.name,
            self.y0.is_some()
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PySpacecraftState {
    pub(crate) position: [f64; 3],
    pub(crate) velocity: [f64; 3],
    pub(crate) frame: String,
    pub(crate) epoch: Option<f64>,
}

#[pymethods]
impl PySpacecraftState {
    #[new]
    #[pyo3(signature = (state_vector, frame = "J2000", epoch = None))]
    fn new(state_vector: Vec<f64>, frame: &str, epoch: Option<f64>) -> PyResult<Self> {
        Self::from_parts(state_vector, frame.to_string(), epoch)
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftState(frame={}, epoch={:?})",
            self.frame, self.epoch
        )
    }
}

// ---------------------------------------------------------------------------
// Convenience constructors callable from Python (Scenario.to_native / Spacecraft.to_native)
// ---------------------------------------------------------------------------

impl PyScenarioSpec {
    /// Access the perturbations dict bound to the GIL.
    pub(crate) fn perturbations_dict<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyDict>> {
        self.perturbations.as_ref().map(|p| p.bind(py).clone())
    }
}

impl PySpacecraftSpec {
    /// Does this spacecraft have impulsive burns?
    pub(crate) fn has_burns(&self) -> bool {
        !self.burns.is_empty()
    }

    pub(crate) fn from_parts(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        burns: Option<Vec<ImpulsiveBurn>>,
        y0: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        if let Some(state_vector) = y0.as_ref() {
            if state_vector.len() < 6 {
                return Err(PyValueError::new_err(
                    "y0 must have at least 6 elements (position + velocity)",
                ));
            }
        }
        Ok(Self {
            name,
            mass_kg,
            area_m2,
            cd,
            cr,
            burns: burns.unwrap_or_default(),
            y0,
        })
    }

    pub(crate) fn to_core_spacecraft(&self) -> PyResult<CoreSpacecraft> {
        let physical =
            CorePhysicalProperties::new(self.mass_kg, self.area_m2, self.cd, self.cr)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
        CoreSpacecraft::new(physical).map_err(|err| PyValueError::new_err(err.to_string()))
    }

    pub(crate) fn legacy_y0(&self) -> PyResult<&[f64]> {
        self.y0.as_deref().ok_or_else(|| {
            PyValueError::new_err(
                "spacecraft y0 is only available on the propagate_scenario_batch compatibility path",
            )
        })
    }
}

impl PySpacecraftState {
    pub(crate) fn from_parts(
        state_vector: Vec<f64>,
        frame: String,
        epoch: Option<f64>,
    ) -> PyResult<Self> {
        if state_vector.len() != 6 {
            return Err(PyValueError::new_err(
                "state_vector must have exactly 6 elements (position + velocity)",
            ));
        }
        Ok(Self {
            position: [state_vector[0], state_vector[1], state_vector[2]],
            velocity: [state_vector[3], state_vector[4], state_vector[5]],
            frame,
            epoch,
        })
    }

    pub(crate) fn state_vector(&self) -> Vec<f64> {
        let mut state = Vec::with_capacity(6);
        state.extend_from_slice(&self.position);
        state.extend_from_slice(&self.velocity);
        state
    }

    pub(crate) fn to_core_state(
        &self,
        time: TimeTag,
        frame: CoreFrameSpec,
    ) -> PyResult<CoreSpacecraftState> {
        CoreSpacecraftState::from_state_vector(time, frame, self.state_vector())
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}
