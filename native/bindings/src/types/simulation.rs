//! Python-facing DTOs for the unified spacecraft-centric simulation API.
//!
//! The native-core surface returns one result per simulated spacecraft. Each
//! result can carry propagation, maneuver, ADCS, and RPO/guidance payloads;
//! comms stays an analysis layer over the completed trajectory.

use leibniz_config::{
    dto::{adcs::adcs_request_from_json, rpo::rpo_request_from_json},
    error::CliError,
};
use native_core::{
    runtime::validation::Validatable,
    simulation::{
        SimulatedObjectId, SimulatedSpacecraft as CoreSimulatedSpacecraft,
        SimulationRun as CoreSimulationRun,
    },
};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};
use serde_json::Value;

use crate::{
    support::py_errors::to_py_err,
    types::{
        adcs::result::PyAdcsResult,
        dynamics::trajectory::Trajectory,
        mission::{
            maneuver_plan::PyManeuverPlan,
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
        rpo::result::PyRpoResult,
        runtime::result::{
            AccelerationDiagnostics, ManeuverExecutionReport, PyCacheStats, PyEventOutcome,
            PyProviderCacheStats,
        },
    },
};

#[pyclass(name = "SimulationSpacecraft", from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationSpacecraft {
    pub(crate) id: String,
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: PySpacecraftState,
    pub(crate) maneuver_plan: Option<PyManeuverPlan>,
    pub(crate) adcs_spec_json: Option<String>,
    pub(crate) rpo_spec_json: Option<String>,
}

#[pymethods]
impl SimulationSpacecraft {
    #[new]
    #[pyo3(signature = (id, spacecraft, state, maneuver_plan = None, adcs_spec_json = None, rpo_spec_json = None))]
    fn new(
        id: String,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        maneuver_plan: Option<PyManeuverPlan>,
        adcs_spec_json: Option<String>,
        rpo_spec_json: Option<String>,
    ) -> Self {
        Self {
            id,
            spacecraft,
            state,
            maneuver_plan,
            adcs_spec_json,
            rpo_spec_json,
        }
    }

    #[getter]
    fn id(&self) -> String {
        self.id.clone()
    }

    #[getter]
    fn spacecraft(&self) -> PySpacecraftSpec {
        self.spacecraft.clone()
    }

    #[getter]
    fn state(&self) -> PySpacecraftState {
        self.state.clone()
    }

    #[getter]
    fn maneuver_plan(&self) -> Option<PyManeuverPlan> {
        self.maneuver_plan.clone()
    }

    #[getter]
    fn has_adcs(&self) -> bool {
        self.adcs_spec_json.is_some()
    }

    #[getter]
    fn has_rpo(&self) -> bool {
        self.rpo_spec_json.is_some()
    }

    fn __repr__(&self) -> String {
        format!("SimulationSpacecraft(id={})", self.id)
    }
}

impl SimulationSpacecraft {
    pub(crate) fn into_core(self) -> PyResult<CoreSimulatedSpacecraft> {
        let mut object = CoreSimulatedSpacecraft::new(
            SimulatedObjectId::new(self.id).map_err(to_py_err)?,
            self.spacecraft.to_core()?,
            self.state.to_core()?,
        )
        .map_err(to_py_err)?;

        if let Some(plan) = self.maneuver_plan {
            object = object
                .with_maneuver_plan(plan.core_plan().clone())
                .map_err(to_py_err)?;
        }

        if let Some(spec_json) = self.adcs_spec_json {
            validate_embedded_spacecraft_matches_parent("ADCS", &spec_json, &self.spacecraft)?;
            let request = adcs_request_from_json(&spec_json)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            object = object.with_adcs(request).map_err(to_py_err)?;
        }

        if let Some(spec_json) = self.rpo_spec_json {
            validate_embedded_spacecraft_matches_parent("RPO", &spec_json, &self.spacecraft)?;
            let request = rpo_request_from_json(&spec_json)
                .map_err(|err| PyValueError::new_err(err.to_string()))?
                .validate()
                .map(|validated| validated.into_inner())
                .map_err(|err| PyValueError::new_err(CliError::from(err).at("/rpo").to_string()))?;
            object = object.with_rpo(request).map_err(to_py_err)?;
        }

        Ok(object)
    }
}

fn validate_embedded_spacecraft_matches_parent(
    component: &str,
    spec_json: &str,
    parent: &PySpacecraftSpec,
) -> PyResult<()> {
    let spec: Value =
        serde_json::from_str(spec_json).map_err(|err| PyValueError::new_err(err.to_string()))?;
    if let Some(message) = embedded_spacecraft_mismatch(component, &spec, parent) {
        return Err(PyValueError::new_err(message));
    }
    Ok(())
}

fn embedded_spacecraft_mismatch(
    component: &str,
    spec: &Value,
    parent: &PySpacecraftSpec,
) -> Option<String> {
    let spacecraft = match component {
        "ADCS" => spec.get("spacecraft"),
        "RPO" => spec
            .get("chaser")
            .and_then(|chaser| chaser.get("spacecraft")),
        _ => None,
    }?;
    for (field, parent_value) in [
        ("mass_kg", parent.mass_kg),
        ("area_m2", parent.area_m2),
        ("cd", parent.cd),
        ("cr", parent.cr),
    ] {
        let Some(embedded_value) = spacecraft.get(field).and_then(Value::as_f64) else {
            continue;
        };
        if (embedded_value - parent_value).abs() > 1.0e-12 {
            return Some(format!(
                "{component} embedded spacecraft {field} ({embedded_value}) must match parent simulation spacecraft {field} ({parent_value})"
            ));
        }
    }
    None
}

#[pyclass(name = "SpacecraftSimulationResult", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SpacecraftSimulationResult {
    pub(crate) id: String,
    pub(crate) trajectory: Trajectory,
    pub(crate) event: Option<PyEventOutcome>,
    pub(crate) maneuver_report: Option<ManeuverExecutionReport>,
    pub(crate) accel_diagnostics: Option<AccelerationDiagnostics>,
    pub(crate) provider_cache_stats: Option<PyProviderCacheStats>,
    pub(crate) egm_cache_stats: Option<PyCacheStats>,
    pub(crate) adcs: Option<PyAdcsResult>,
    pub(crate) rpo: Option<PyRpoResult>,
}

#[pymethods]
impl SpacecraftSimulationResult {
    #[getter]
    fn id(&self) -> String {
        self.id.clone()
    }

    #[getter]
    fn trajectory(&self) -> Trajectory {
        self.trajectory.clone()
    }

    #[getter]
    fn event(&self) -> Option<PyEventOutcome> {
        self.event.clone()
    }

    #[getter]
    fn maneuver_report(&self) -> Option<ManeuverExecutionReport> {
        self.maneuver_report.clone()
    }

    #[getter]
    fn accel_diagnostics(&self) -> Option<AccelerationDiagnostics> {
        self.accel_diagnostics.clone()
    }

    #[getter]
    fn provider_cache_stats(&self) -> Option<PyProviderCacheStats> {
        self.provider_cache_stats.clone()
    }

    #[getter]
    fn egm_cache_stats(&self) -> Option<PyCacheStats> {
        self.egm_cache_stats
    }

    #[getter]
    fn adcs(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match &self.adcs {
            Some(result) => Ok(Py::new(py, result.clone())?.into_any()),
            None => Ok(py.None()),
        }
    }

    #[getter]
    fn rpo(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match &self.rpo {
            Some(result) => Ok(Py::new(py, result.clone())?.into_any()),
            None => Ok(py.None()),
        }
    }

    #[getter]
    fn components<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let components = PyDict::new(py);
        if let Some(adcs) = &self.adcs {
            components.set_item("adcs", Py::new(py, adcs.clone())?)?;
        }
        if let Some(rpo) = &self.rpo {
            components.set_item("rpo", Py::new(py, rpo.clone())?)?;
        }
        Ok(components)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let components = PyDict::new(py);
        d.set_item("id", self.id.clone())?;
        let trajectory = Py::new(py, self.trajectory.clone())?;
        d.set_item("trajectory", trajectory.bind(py).call_method0("to_dict")?)?;
        if let Some(event) = &self.event {
            d.set_item("event", event.to_dict(py)?)?;
        } else {
            d.set_item("event", py.None())?;
        }
        if let Some(report) = &self.maneuver_report {
            d.set_item("maneuver_report", report.to_dict(py)?)?;
        } else {
            d.set_item("maneuver_report", py.None())?;
        }
        if let Some(diag) = &self.accel_diagnostics {
            d.set_item("accel_diagnostics", diag.to_dict(py)?)?;
        } else {
            d.set_item("accel_diagnostics", py.None())?;
        }
        if let Some(stats) = &self.provider_cache_stats {
            d.set_item("provider_cache_stats", stats.to_dict(py)?)?;
        } else {
            d.set_item("provider_cache_stats", py.None())?;
        }
        if let Some(stats) = &self.egm_cache_stats {
            d.set_item("egm_cache_stats", stats.to_dict(py)?)?;
        } else {
            d.set_item("egm_cache_stats", py.None())?;
        }
        if let Some(adcs) = &self.adcs {
            let adcs = Py::new(py, adcs.clone())?;
            let value = adcs.bind(py).call_method0("to_dict")?;
            d.set_item("adcs", &value)?;
            components.set_item("adcs", value)?;
        } else {
            d.set_item("adcs", py.None())?;
        }
        if let Some(rpo) = &self.rpo {
            let rpo = Py::new(py, rpo.clone())?;
            let value = rpo.bind(py).call_method0("to_dict")?;
            d.set_item("rpo", &value)?;
            components.set_item("rpo", value)?;
        } else {
            d.set_item("rpo", py.None())?;
        }
        d.set_item("components", components)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SpacecraftSimulationResult(id={}, points={})",
            self.id,
            self.trajectory.inner.n_points()
        )
    }
}

impl SpacecraftSimulationResult {
    fn from_core(run: &native_core::simulation::SpacecraftRun) -> PyResult<Self> {
        Ok(Self {
            id: run.id().as_str().to_string(),
            trajectory: Trajectory::from_core(run.trajectory().clone())?,
            event: run.event().cloned().map(PyEventOutcome::from_core),
            maneuver_report: run
                .maneuver_report()
                .cloned()
                .map(ManeuverExecutionReport::from_core),
            accel_diagnostics: run
                .accel_diagnostics()
                .cloned()
                .map(AccelerationDiagnostics::from_core),
            provider_cache_stats: run
                .provider_cache_stats()
                .cloned()
                .map(PyProviderCacheStats::from_core),
            egm_cache_stats: run.egm_cache_stats().cloned().map(PyCacheStats::from_core),
            adcs: run.adcs().cloned().map(PyAdcsResult::from_response),
            rpo: run.rpo().cloned().map(PyRpoResult::from_response),
        })
    }
}

#[pyclass(name = "SimulationRun", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationRun {
    pub(crate) spacecraft: Vec<SpacecraftSimulationResult>,
}

#[pymethods]
impl SimulationRun {
    #[getter]
    fn spacecraft(&self) -> Vec<SpacecraftSimulationResult> {
        self.spacecraft.clone()
    }

    #[getter]
    fn spacecraft_ids(&self) -> Vec<String> {
        self.spacecraft
            .iter()
            .map(|result| result.id.clone())
            .collect()
    }

    fn spacecraft_by_id(&self, id: &str) -> Option<SpacecraftSimulationResult> {
        self.spacecraft
            .iter()
            .find(|result| result.id == id)
            .cloned()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let spacecraft = PyList::empty(py);
        for result in &self.spacecraft {
            spacecraft.append(result.to_dict(py)?)?;
        }
        d.set_item("spacecraft", spacecraft)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("SimulationRun(spacecraft={})", self.spacecraft.len())
    }
}

impl SimulationRun {
    pub(crate) fn from_core(run: CoreSimulationRun) -> PyResult<Self> {
        let spacecraft = run
            .spacecraft()
            .iter()
            .map(SpacecraftSimulationResult::from_core)
            .collect::<PyResult<Vec<_>>>()?;
        Ok(Self { spacecraft })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parent_spacecraft() -> PySpacecraftSpec {
        PySpacecraftSpec::from_parts("sat".to_string(), 500.0, 10.0, 2.2, 1.2, None, None)
            .expect("parent spacecraft spec should construct")
    }

    #[test]
    fn adcs_embedded_spacecraft_mismatch_is_rejected() {
        let spec = serde_json::json!({
            "spacecraft": {
                "mass_kg": 800.0,
                "area_m2": 10.0,
                "cd": 2.2,
                "cr": 1.2
            }
        });

        let mismatch = embedded_spacecraft_mismatch("ADCS", &spec, &parent_spacecraft())
            .expect("ADCS mass mismatch should be detected");

        assert!(mismatch.contains("ADCS embedded spacecraft mass_kg"));
        assert!(mismatch.contains("parent simulation spacecraft mass_kg"));
    }

    #[test]
    fn rpo_embedded_chaser_spacecraft_mismatch_is_rejected() {
        let spec = serde_json::json!({
            "chaser": {
                "spacecraft": {
                    "mass_kg": 500.0,
                    "area_m2": 12.0,
                    "cd": 2.2,
                    "cr": 1.2
                }
            }
        });

        let mismatch = embedded_spacecraft_mismatch("RPO", &spec, &parent_spacecraft())
            .expect("RPO area mismatch should be detected");

        assert!(mismatch.contains("RPO embedded spacecraft area_m2"));
        assert!(mismatch.contains("parent simulation spacecraft area_m2"));
    }

    #[test]
    fn component_without_embedded_spacecraft_has_no_mismatch() {
        let spec = serde_json::json!({
            "initial_state": {},
            "run": {}
        });

        assert!(embedded_spacecraft_mismatch("ADCS", &spec, &parent_spacecraft()).is_none());
    }
}
