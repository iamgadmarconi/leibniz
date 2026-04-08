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
                    return Err(PyValueError::new_err(
                        "two_body dynamics requires mu",
                    ));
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
                    return Err(PyValueError::new_err(
                        "nbody dynamics requires body_names",
                    ));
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
    pub(crate) y0: Vec<f64>,
    pub(crate) mass_kg: f64,
    pub(crate) area_m2: f64,
    pub(crate) cd: f64,
    pub(crate) cr: f64,
    pub(crate) burns: Vec<ImpulsiveBurn>,
}

#[pymethods]
impl PySpacecraftSpec {
    #[new]
    #[pyo3(signature = (name, y0, mass_kg, area_m2, cd, cr, burns = None))]
    fn new(
        name: String,
        y0: Vec<f64>,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        burns: Option<Vec<ImpulsiveBurn>>,
    ) -> PyResult<Self> {
        if y0.len() < 6 {
            return Err(PyValueError::new_err(
                "y0 must have at least 6 elements (position + velocity)",
            ));
        }
        Ok(Self {
            name,
            y0,
            mass_kg,
            area_m2,
            cd,
            cr,
            burns: burns.unwrap_or_default(),
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftSpec(name={}, y0_len={})",
            self.name,
            self.y0.len()
        )
    }
}

// ---------------------------------------------------------------------------
// Convenience constructors callable from Python (Scenario.to_native / Spacecraft.to_native)
// ---------------------------------------------------------------------------

impl PyScenarioSpec {
    /// Access the perturbations dict bound to the GIL.
    pub(crate) fn perturbations_dict<'py>(
        &self,
        py: Python<'py>,
    ) -> Option<Bound<'py, PyDict>> {
        self.perturbations.as_ref().map(|p| p.bind(py).clone())
    }
}

impl PySpacecraftSpec {
    /// Does this spacecraft have impulsive burns?
    pub(crate) fn has_burns(&self) -> bool {
        !self.burns.is_empty()
    }
}
