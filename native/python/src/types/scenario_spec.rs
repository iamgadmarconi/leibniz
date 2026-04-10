use std::{collections::HashMap, sync::Arc};

use native_core::{
    atmosphere::{
        AtmosphereConfig, ExponentialAtmosphereConfig, WEATHER_AP_STRIDE, normalize_atmosphere_name,
    },
    bodies::BodyRegistry,
    dynamics::perturbations::srp::EclipseModel as CoreEclipseModel,
    scenario::{
        BodyId as CoreBodyId, DragPerturbationDecl as CoreDragPerturbationDecl,
        DynamicsSpec as CoreDynamicsSpec, Egm2008PerturbationDecl as CoreEgm2008PerturbationDecl,
        GravityPerturbationDecl as CoreGravityPerturbationDecl,
        PerturbationSpec as CorePerturbationSpec, ScenarioSpec as CoreScenarioSpec,
        SrpPerturbationDecl as CoreSrpPerturbationDecl,
    },
    units::GravParam,
    validation::Validated,
};
use pyo3::{exceptions::PyValueError, prelude::*};

#[cfg(test)]
use crate::types::spacecraft::{PyFuelTankTransport, PyPropulsionTransport, PyThrusterTransport};
pub use crate::types::spacecraft::{PySpacecraftSpec, PySpacecraftState};

#[pyclass(name = "ScenarioZonalHarmonics", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioZonalHarmonics {
    pub(crate) body_name: String,
    pub(crate) degree: usize,
}

#[pymethods]
impl PyScenarioZonalHarmonics {
    #[new]
    #[pyo3(signature = (body_name, degree))]
    fn new(body_name: String, degree: usize) -> PyResult<Self> {
        Self::declarative(&body_name, degree)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree))]
    fn declarative(body_name: &str, degree: usize) -> PyResult<Self> {
        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            degree,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioZonalHarmonics(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioEgm2008", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioEgm2008 {
    pub(crate) body_name: String,
    pub(crate) degree: usize,
    pub(crate) order: Option<usize>,
}

#[pymethods]
impl PyScenarioEgm2008 {
    #[new]
    #[pyo3(signature = (body_name, degree, order = None))]
    fn new(body_name: String, degree: usize, order: Option<usize>) -> PyResult<Self> {
        Self::declarative(&body_name, degree, order)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree, order = None))]
    fn declarative(body_name: &str, degree: usize, order: Option<usize>) -> PyResult<Self> {
        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            degree,
            order,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioEgm2008(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioAtmosphericDrag", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioAtmosphericDrag {
    pub(crate) body_name: String,
    pub(crate) atmosphere: AtmosphereConfig,
}

#[pymethods]
impl PyScenarioAtmosphericDrag {
    #[new]
    #[pyo3(signature = (
        body_name,
        atmosphere = "exponential",
        rho0 = 1.225,
        h0 = 0.0,
        scale_height = 8.5,
        f107 = 150.0,
        f107a = None,
        ap = 4.0,
        ap_history = None,
        epoch_day = 1.0,
        epoch_utsec = 0.0,
        weather_sample_times = None,
        f107_series = None,
        f107a_series = None,
        ap_series_flat = None,
        allow_fallback = false
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        body_name: String,
        atmosphere: &str,
        rho0: f64,
        h0: f64,
        scale_height: f64,
        f107: f64,
        f107a: Option<f64>,
        ap: f64,
        ap_history: Option<Vec<f64>>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather_sample_times: Option<Vec<f64>>,
        f107_series: Option<Vec<f64>>,
        f107a_series: Option<Vec<f64>>,
        ap_series_flat: Option<Vec<f64>>,
        allow_fallback: bool,
    ) -> PyResult<Self> {
        Self::declarative(
            &body_name,
            atmosphere,
            rho0,
            h0,
            scale_height,
            f107,
            f107a,
            ap,
            ap_history,
            epoch_day,
            epoch_utsec,
            weather_sample_times,
            f107_series,
            f107a_series,
            ap_series_flat,
            allow_fallback,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (
        body_name,
        atmosphere = "exponential",
        rho0 = 1.225,
        h0 = 0.0,
        scale_height = 8.5,
        f107 = 150.0,
        f107a = None,
        ap = 4.0,
        ap_history = None,
        epoch_day = 1.0,
        epoch_utsec = 0.0,
        weather_sample_times = None,
        f107_series = None,
        f107a_series = None,
        ap_series_flat = None,
        allow_fallback = false
    ))]
    #[expect(clippy::too_many_arguments)]
    fn declarative(
        body_name: &str,
        atmosphere: &str,
        rho0: f64,
        h0: f64,
        scale_height: f64,
        f107: f64,
        f107a: Option<f64>,
        ap: f64,
        ap_history: Option<Vec<f64>>,
        epoch_day: f64,
        epoch_utsec: f64,
        weather_sample_times: Option<Vec<f64>>,
        f107_series: Option<Vec<f64>>,
        f107a_series: Option<Vec<f64>>,
        ap_series_flat: Option<Vec<f64>>,
        allow_fallback: bool,
    ) -> PyResult<Self> {
        let atmosphere_name = normalize_atmosphere_name(atmosphere);
        let atmosphere = if atmosphere_name == "nrlmsis21" {
            let ap_history = if let Some(values) = ap_history {
                if values.len() != WEATHER_AP_STRIDE {
                    return Err(PyValueError::new_err("ap_history must have 7 elements"));
                }
                Some([
                    values[0], values[1], values[2], values[3], values[4], values[5], values[6],
                ])
            } else {
                None
            };
            AtmosphereConfig::nrlmsis21_from_inputs(
                f107,
                f107a.unwrap_or(f107),
                ap,
                ap_history,
                epoch_day,
                epoch_utsec,
                weather_sample_times.map(Arc::<[f64]>::from),
                f107_series.map(Arc::<[f64]>::from),
                f107a_series.map(Arc::<[f64]>::from),
                ap_series_flat.map(Arc::<[f64]>::from),
                allow_fallback,
                ExponentialAtmosphereConfig {
                    rho0,
                    h0,
                    scale_height,
                },
            )
            .map_err(|err| PyValueError::new_err(err.to_string()))?
        } else {
            AtmosphereConfig::exponential(rho0, h0, scale_height)
        };

        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            atmosphere,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioAtmosphericDrag(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioSolarRadiationPressure", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioSolarRadiationPressure {
    pub(crate) body_name: String,
    pub(crate) eclipse_model: CoreEclipseModel,
}

#[pymethods]
impl PyScenarioSolarRadiationPressure {
    #[new]
    #[pyo3(signature = (body_name, eclipse_model = "conical"))]
    fn new(body_name: String, eclipse_model: &str) -> PyResult<Self> {
        Self::declarative(&body_name, eclipse_model)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, eclipse_model = "conical"))]
    fn declarative(body_name: &str, eclipse_model: &str) -> PyResult<Self> {
        let eclipse_model = CoreEclipseModel::parse(eclipse_model).ok_or_else(|| {
            PyValueError::new_err(format!(
                "eclipse_model must be one of {}, got '{eclipse_model}'",
                CoreEclipseModel::supported_ids().join("|")
            ))
        })?;
        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            eclipse_model,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioSolarRadiationPressure(body={})", self.body_name)
    }
}

#[derive(Debug, Clone, PartialEq)]
enum PyDynamicsPayload {
    TwoBody {
        mu: Option<f64>,
    },
    Cr3bp {
        system: Option<String>,
        primary_body: Option<String>,
        secondary_body: Option<String>,
        mu: Option<f64>,
    },
    NBody,
    Custom {
        equations: Vec<String>,
        constants: HashMap<String, f64>,
    },
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PyDynamicsSpec {
    payload: PyDynamicsPayload,
}

#[pymethods]
impl PyDynamicsSpec {
    #[staticmethod]
    #[pyo3(name = "two_body", signature = (mu = None))]
    fn py_two_body(mu: Option<f64>) -> Self {
        mu.map_or_else(Self::symbolic_two_body, Self::two_body)
    }

    #[staticmethod]
    #[pyo3(
        name = "cr3bp",
        signature = (system = None, mu = None, primary_body = None, secondary_body = None)
    )]
    fn py_cr3bp(
        system: Option<String>,
        mu: Option<f64>,
        primary_body: Option<String>,
        secondary_body: Option<String>,
    ) -> Self {
        Self::cr3bp_with_bodies(system, mu, primary_body, secondary_body)
    }

    #[staticmethod]
    #[pyo3(name = "nbody")]
    fn py_nbody() -> Self {
        Self::nbody()
    }

    #[staticmethod]
    #[pyo3(name = "custom")]
    fn py_custom(equations: Vec<String>, constants: Option<HashMap<String, f64>>) -> Self {
        Self::custom(equations, constants.unwrap_or_default())
    }

    #[getter]
    fn kind(&self) -> &'static str {
        self.kind_name()
    }

    fn __repr__(&self) -> String {
        format!("PyDynamicsSpec(type={})", self.kind_name())
    }
}

#[pyclass]
#[derive(Debug)]
pub struct PyScenarioSpec {
    pub(crate) dynamics: PyDynamicsSpec,
    pub(crate) body_names: Vec<String>,
    pub(crate) epoch_et: Option<f64>,
    pub(crate) central_body: Option<String>,
    pub(crate) frame: String,
    pub(crate) typed_perturbations: Vec<Py<PyAny>>,
}

#[pymethods]
impl PyScenarioSpec {
    #[new]
    #[pyo3(signature = (
        dynamics,
        body_names = None,
        nbody_epoch = None,
        epoch_et = None,
        central_body = None,
        frame = "J2000",
        perturbations = None,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        py: Python<'_>,
        dynamics: Py<PyDynamicsSpec>,
        body_names: Option<Vec<String>>,
        nbody_epoch: Option<f64>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        frame: &str,
        perturbations: Option<Vec<Py<PyAny>>>,
    ) -> PyResult<Self> {
        Self::from_parts(
            dynamics.borrow(py).clone(),
            body_names,
            nbody_epoch,
            epoch_et,
            central_body,
            frame.to_string(),
            perturbations,
        )
    }

    #[getter]
    fn dynamics(&self) -> PyDynamicsSpec {
        self.dynamics.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyScenarioSpec(dynamics={}, central_body={:?}, frame={})",
            self.dynamics.kind_name(),
            self.central_body,
            self.frame
        )
    }
}

fn canonical_scenario_epoch_et(
    nbody_epoch: Option<f64>,
    epoch_et: Option<f64>,
) -> PyResult<Option<f64>> {
    match (nbody_epoch, epoch_et) {
        (Some(nbody_epoch), Some(epoch_et))
            if !nbody_epoch.is_finite()
                || !epoch_et.is_finite()
                || (nbody_epoch - epoch_et).abs() > f64::EPSILON =>
        {
            Err(PyValueError::new_err(
                "scenario uses a single canonical epoch_et; nbody_epoch and epoch_et must match when both are provided",
            ))
        }
        (Some(nbody_epoch), Some(_)) | (Some(nbody_epoch), None) => Ok(Some(nbody_epoch)),
        (None, epoch_et) => Ok(epoch_et),
    }
}

impl PyScenarioSpec {
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn from_parts(
        dynamics: PyDynamicsSpec,
        body_names: Option<Vec<String>>,
        nbody_epoch: Option<f64>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        frame: String,
        perturbations: Option<Vec<Py<PyAny>>>,
    ) -> PyResult<Self> {
        if dynamics.is_nbody() {
            if body_names.as_ref().is_none_or(|names| names.is_empty()) {
                return Err(PyValueError::new_err("nbody dynamics requires body_names"));
            }
            if central_body.is_none() {
                return Err(PyValueError::new_err(
                    "nbody dynamics requires central_body",
                ));
            }
        }

        if dynamics.is_two_body() {
            if body_names.as_ref().is_none_or(|names| names.is_empty()) {
                return Err(PyValueError::new_err(
                    "two_body dynamics requires body_names",
                ));
            }
            if central_body.is_none() {
                return Err(PyValueError::new_err(
                    "two_body dynamics requires central_body",
                ));
            }
        }

        if let PyDynamicsPayload::Cr3bp {
            system,
            primary_body,
            secondary_body,
            ..
        } = &dynamics.payload
        {
            if body_names.as_ref().is_none_or(|names| names.is_empty()) {
                return Err(PyValueError::new_err("cr3bp dynamics requires body_names"));
            }
            if system.as_ref().is_none_or(|value| value.trim().is_empty())
                && (primary_body.is_none() || secondary_body.is_none())
            {
                return Err(PyValueError::new_err(
                    "cr3bp dynamics requires a named system or explicit primary_body and secondary_body",
                ));
            }
        }

        if frame.trim().is_empty() {
            return Err(PyValueError::new_err("scenario frame must be non-empty"));
        }

        let epoch_et = canonical_scenario_epoch_et(nbody_epoch, epoch_et)?;

        Ok(Self {
            dynamics,
            body_names: body_names.unwrap_or_default(),
            epoch_et,
            central_body,
            frame,
            typed_perturbations: perturbations.unwrap_or_default(),
        })
    }

    pub(crate) fn clone_ref(&self, py: Python<'_>) -> Self {
        Self {
            dynamics: self.dynamics.clone(),
            body_names: self.body_names.clone(),
            epoch_et: self.epoch_et,
            central_body: self.central_body.clone(),
            frame: self.frame.clone(),
            typed_perturbations: self
                .typed_perturbations
                .iter()
                .map(|payload| payload.clone_ref(py))
                .collect(),
        }
    }

    pub(crate) fn to_core_scenario(&self, py: Python<'_>) -> PyResult<Validated<CoreScenarioSpec>> {
        let body_ids = self
            .body_names
            .iter()
            .cloned()
            .map(CoreBodyId::new)
            .collect::<Result<Vec<_>, _>>()
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let central_body = self
            .central_body
            .as_ref()
            .map(|name| CoreBodyId::new(name.clone()))
            .transpose()
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let perturbations = extract_scenario_perturbations(py, &self.typed_perturbations)?;

        CoreScenarioSpec::new(
            self.dynamics.to_core(self.central_body.as_deref())?,
            self.frame.clone(),
            self.epoch_et,
            central_body,
            body_ids,
            perturbations,
        )
        .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

impl PyDynamicsSpec {
    pub(crate) fn two_body(mu: f64) -> Self {
        Self {
            payload: PyDynamicsPayload::TwoBody { mu: Some(mu) },
        }
    }

    pub(crate) fn symbolic_two_body() -> Self {
        Self {
            payload: PyDynamicsPayload::TwoBody { mu: None },
        }
    }

    pub(crate) fn cr3bp(system: Option<String>, mu: Option<f64>) -> Self {
        Self::cr3bp_with_bodies(system, mu, None, None)
    }

    pub(crate) fn cr3bp_with_bodies(
        system: Option<String>,
        mu: Option<f64>,
        primary_body: Option<String>,
        secondary_body: Option<String>,
    ) -> Self {
        Self {
            payload: PyDynamicsPayload::Cr3bp {
                system,
                primary_body,
                secondary_body,
                mu,
            },
        }
    }

    pub(crate) fn nbody() -> Self {
        Self {
            payload: PyDynamicsPayload::NBody,
        }
    }

    pub(crate) fn custom(equations: Vec<String>, constants: HashMap<String, f64>) -> Self {
        Self {
            payload: PyDynamicsPayload::Custom {
                equations,
                constants,
            },
        }
    }

    pub(crate) fn kind_name(&self) -> &'static str {
        match &self.payload {
            PyDynamicsPayload::TwoBody { .. } => "two_body",
            PyDynamicsPayload::Cr3bp { .. } => "cr3bp",
            PyDynamicsPayload::NBody => "nbody",
            PyDynamicsPayload::Custom { .. } => "custom",
        }
    }

    pub(crate) fn is_nbody(&self) -> bool {
        matches!(self.payload, PyDynamicsPayload::NBody)
    }

    pub(crate) fn is_two_body(&self) -> bool {
        matches!(self.payload, PyDynamicsPayload::TwoBody { .. })
    }

    pub(crate) fn to_core(&self, central_body: Option<&str>) -> PyResult<CoreDynamicsSpec> {
        Ok(match &self.payload {
            PyDynamicsPayload::TwoBody { mu } => {
                let mu = match mu {
                    Some(value) => *value,
                    None => resolve_two_body_mu(central_body)?,
                };
                CoreDynamicsSpec::TwoBody {
                    mu: GravParam::new(mu),
                }
            }
            PyDynamicsPayload::Cr3bp {
                system,
                primary_body,
                secondary_body,
                mu,
            } => {
                let resolved_system = system
                    .as_deref()
                    .map(native_core::cr3bp::named_system)
                    .transpose()
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                let resolved_primary = primary_body.clone().or_else(|| {
                    resolved_system
                        .as_ref()
                        .map(|system| system.primary.to_string())
                });
                let resolved_secondary = secondary_body.clone().or_else(|| {
                    resolved_system
                        .as_ref()
                        .map(|system| system.secondary.to_string())
                });
                CoreDynamicsSpec::Cr3bp {
                    system: system.clone(),
                    primary: resolved_primary
                        .map(CoreBodyId::new)
                        .transpose()
                        .map_err(|err| PyValueError::new_err(err.to_string()))?,
                    secondary: resolved_secondary
                        .map(CoreBodyId::new)
                        .transpose()
                        .map_err(|err| PyValueError::new_err(err.to_string()))?,
                    mu: mu.map(GravParam::new),
                }
            }
            PyDynamicsPayload::NBody => CoreDynamicsSpec::NBody,
            PyDynamicsPayload::Custom {
                equations,
                constants,
            } => CoreDynamicsSpec::Custom {
                equations: equations.clone(),
                constants: constants.clone(),
            },
        })
    }
}

fn resolve_two_body_mu(central_body: Option<&str>) -> PyResult<f64> {
    let body_name = central_body.ok_or_else(|| {
        PyValueError::new_err("two_body dynamics without mu requires central_body")
    })?;
    let registry = BodyRegistry::default_solar_system();
    let body = registry.get(body_name).ok_or_else(|| {
        PyValueError::new_err(format!(
            "unknown central body '{body_name}' for symbolic two_body dynamics"
        ))
    })?;
    Ok(body.mu_km3_s2)
}

fn extract_scenario_perturbations(
    py: Python<'_>,
    perturbations: &[Py<PyAny>],
) -> PyResult<Vec<CorePerturbationSpec>> {
    let mut specs = Vec::with_capacity(perturbations.len());
    for payload in perturbations {
        let payload = payload.bind(py);
        if let Ok(spec) = payload.extract::<PyScenarioZonalHarmonics>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = CoreGravityPerturbationDecl {
                body,
                degree: spec.degree,
            };
            specs.push(CorePerturbationSpec::ZonalGravity(decl));
        } else if let Ok(spec) = payload.extract::<PyScenarioEgm2008>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = CoreEgm2008PerturbationDecl {
                body,
                degree: spec.degree,
                order: spec.order,
            };
            specs.push(CorePerturbationSpec::Egm2008(decl));
        } else if let Ok(spec) = payload.extract::<PyScenarioAtmosphericDrag>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = CoreDragPerturbationDecl {
                body,
                atmosphere: spec.atmosphere,
            };
            specs.push(CorePerturbationSpec::Drag(decl));
        } else if let Ok(spec) = payload.extract::<PyScenarioSolarRadiationPressure>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = CoreSrpPerturbationDecl {
                body,
                eclipse_model: spec.eclipse_model,
            };
            specs.push(CorePerturbationSpec::Srp(decl));
        } else {
            return Err(PyValueError::new_err(
                "scenario perturbation must be one of: ScenarioZonalHarmonics, ScenarioEgm2008, ScenarioAtmosphericDrag, ScenarioSolarRadiationPressure",
            ));
        }
    }
    Ok(specs)
}

#[cfg(test)]
mod tests {
    use native_core::{
        spacecraft::{
            FrameSpec as CoreFrameSpec, FuelTank as CoreFuelTank,
            PropulsionSystem as CorePropulsionSystem, SpacecraftState as CoreSpacecraftState,
            ThrusterSpec as CoreThrusterSpec, TimeTag,
        },
        state_layout::StateLayout,
    };

    use super::*;

    #[test]
    fn py_scenario_spec_rejects_conflicting_epoch_sources() {
        Python::initialize();
        let err = PyScenarioSpec::from_parts(
            PyDynamicsSpec::nbody(),
            Some(vec!["earth".into(), "moon".into()]),
            Some(10.0),
            Some(20.0),
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect_err("conflicting scenario epochs should fail");

        assert!(
            err.to_string().contains("single canonical epoch_et"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn py_scenario_spec_promotes_nbody_epoch_alias_to_epoch_et() {
        let spec = PyScenarioSpec::from_parts(
            PyDynamicsSpec::nbody(),
            Some(vec!["earth".into(), "moon".into()]),
            Some(10.0),
            None,
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect("legacy nbody epoch alias should normalize");

        assert_eq!(spec.epoch_et, Some(10.0));
    }

    #[test]
    fn py_scenario_spec_rejects_two_body_without_complete_world_metadata() {
        Python::initialize();
        let err = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(398600.4418),
            Some(vec!["earth".into(), "moon".into()]),
            None,
            Some(0.0),
            None,
            "J2000".into(),
            None,
        )
        .expect_err("two-body DTO without central_body should fail");
        assert!(
            err.to_string().contains("central_body"),
            "unexpected error: {err}"
        );

        let err = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(398600.4418),
            None,
            None,
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect_err("two-body DTO without body_names should fail");
        assert!(
            err.to_string().contains("body_names"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn py_scenario_spec_rejects_cr3bp_without_body_names() {
        Python::initialize();
        let err = PyScenarioSpec::from_parts(
            PyDynamicsSpec::cr3bp(Some("earth_moon".into()), None),
            None,
            None,
            None,
            None,
            "EM_ROT".into(),
            None,
        )
        .expect_err("cr3bp DTO without body_names should fail");

        assert!(
            err.to_string().contains("body_names"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn zonal_declarative_constructor_extracts_declarative_core_spec() {
        Python::initialize();
        Python::attach(|py| {
            let payload = PyScenarioZonalHarmonics::declarative("earth", 4)
                .expect("constructor should validate and build");
            let payload = Py::new(py, payload)
                .expect("payload should allocate")
                .into_any();

            let specs = extract_scenario_perturbations(py, &[payload])
                .expect("payload should convert to core perturbation spec");

            match &specs[0] {
                CorePerturbationSpec::ZonalGravity(decl) => {
                    assert_eq!(decl.body.as_str(), "earth");
                    assert_eq!(decl.degree, 4);
                }
                other => panic!("expected declarative zonal gravity spec, got {other:?}"),
            }
        });
    }

    #[test]
    fn zonal_constructor_is_declarative() {
        Python::initialize();
        Python::attach(|py| {
            let payload =
                PyScenarioZonalHarmonics::new("earth".into(), 3).expect("constructor should build");
            let payload = Py::new(py, payload)
                .expect("payload should allocate")
                .into_any();

            let specs = extract_scenario_perturbations(py, &[payload])
                .expect("payload should convert to core perturbation spec");

            match &specs[0] {
                CorePerturbationSpec::ZonalGravity(decl) => {
                    assert_eq!(decl.degree, 3);
                }
                other => panic!("expected declarative zonal gravity spec, got {other:?}"),
            }
        });
    }

    #[test]
    fn symbolic_two_body_dynamics_resolve_through_native_conversion() {
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::symbolic_two_body(),
            Some(vec!["earth".into()]),
            None,
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect("symbolic two-body scenario should build");

        Python::initialize();
        Python::attach(|py| {
            let core = scenario
                .to_core_scenario(py)
                .expect("symbolic two-body scenario should convert");
            match &core.dynamics {
                CoreDynamicsSpec::TwoBody { mu } => {
                    assert!((mu.raw() - 398600.4418).abs() < 1.0);
                }
                other => panic!("expected two-body dynamics, got {other:?}"),
            }
        });
    }

    #[test]
    fn egm2008_constructor_is_declarative() {
        Python::initialize();
        Python::attach(|py| {
            let payload = PyScenarioEgm2008::new("earth".into(), 8, Some(6))
                .expect("constructor should build");
            let payload = Py::new(py, payload)
                .expect("payload should allocate")
                .into_any();

            let specs = extract_scenario_perturbations(py, &[payload])
                .expect("payload should convert to core perturbation spec");

            match &specs[0] {
                CorePerturbationSpec::Egm2008(decl) => {
                    assert_eq!(decl.body.as_str(), "earth");
                    assert_eq!(decl.degree, 8);
                    assert_eq!(decl.order, Some(6));
                }
                other => panic!("expected declarative egm2008 spec, got {other:?}"),
            }
        });
    }

    fn thruster(
        name: &str,
        position_b: [f64; 3],
        direction_b: [f64; 3],
        max_thrust_n: f64,
        isp_s: f64,
    ) -> PyThrusterTransport {
        PyThrusterTransport {
            name: name.to_string(),
            position_b,
            direction_b,
            max_thrust_n,
            isp_s,
        }
    }

    fn tank(name: &str, fuel_mass_kg: f64) -> PyFuelTankTransport {
        PyFuelTankTransport {
            name: name.to_string(),
            fuel_mass_kg,
        }
    }

    fn explicit_propulsion() -> PyPropulsionTransport {
        PyPropulsionTransport {
            thrusters: vec![
                thruster("RCS-1", [0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 22.0, 220.0),
                thruster("RCS-2", [-0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 18.0, 215.0),
            ],
            tanks: vec![tank("main-tank", 50.0), tank("acs-tank", 8.0)],
            thruster_tank_map: vec![0, 1],
        }
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_converts_explicit_multi_thruster_input() {
        let spec = PySpacecraftSpec::from_parts(
            "orbiter".into(),
            750.0,
            12.0,
            2.2,
            1.3,
            Some(explicit_propulsion()),
        )
        .expect("spacecraft should build");

        let propulsion = spec
            .to_core_propulsion()
            .expect("explicit propulsion should convert")
            .expect("explicit propulsion should be present");

        assert_eq!(
            propulsion,
            CorePropulsionSystem {
                thrusters: vec![
                    CoreThrusterSpec {
                        name: "RCS-1".into(),
                        position_b: [0.5, 0.0, 0.0],
                        direction_b: [0.0, 0.0, 1.0],
                        max_thrust_n: 22.0,
                        isp_s: 220.0,
                    },
                    CoreThrusterSpec {
                        name: "RCS-2".into(),
                        position_b: [-0.5, 0.0, 0.0],
                        direction_b: [0.0, 0.0, 1.0],
                        max_thrust_n: 18.0,
                        isp_s: 215.0,
                    },
                ],
                tanks: vec![
                    CoreFuelTank {
                        name: "main-tank".into(),
                        fuel_mass_kg: 50.0,
                    },
                    CoreFuelTank {
                        name: "acs-tank".into(),
                        fuel_mass_kg: 8.0,
                    },
                ],
                thruster_tank_map: vec![0, 1],
            }
        );
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_rejects_out_of_bounds_tank_index() {
        Python::initialize();
        let spec = PySpacecraftSpec::from_parts(
            "invalid".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(PyPropulsionTransport {
                thrusters: vec![thruster(
                    "RCS-1",
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    1.0,
                    220.0,
                )],
                tanks: vec![tank("main-tank", 4.0)],
                thruster_tank_map: vec![1],
            }),
        )
        .expect("spacecraft should build");

        let err = spec
            .to_core_propulsion()
            .expect_err("out-of-bounds tank index should fail");

        assert!(err.to_string().contains("out-of-bounds"));
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_rejects_empty_thrusters() {
        Python::initialize();
        let spec = PySpacecraftSpec::from_parts(
            "invalid".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(PyPropulsionTransport {
                thrusters: Vec::new(),
                tanks: vec![tank("main-tank", 4.0)],
                thruster_tank_map: Vec::new(),
            }),
        )
        .expect("spacecraft should build");

        let err = spec
            .to_core_propulsion()
            .expect_err("empty thruster list should fail");

        assert!(err.to_string().contains("at least one thruster"));
    }

    #[test]
    fn py_spacecraft_state_accepts_mass_extended_state_vector() {
        let state = PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0, 450.0],
            "J2000".into(),
            Some(0.0),
        )
        .expect("7-element state should build");

        let core = state
            .to_core_state()
            .expect("7-element state should convert to core");

        assert_eq!(state.state_vector().len(), 7);
        assert_eq!(state.frame_semantics, "physical_cartesian");
        assert_eq!(state.time_tag, "ephemeris_time");
        assert_eq!(core.mass_kg, Some(450.0));
        assert_eq!(core.time, TimeTag::EphemerisTime(0.0));
        assert_eq!(core.frame, CoreFrameSpec::physical("J2000"));
        assert_eq!(core.to_state_vector(), state.state_vector());
    }

    #[test]
    fn py_spacecraft_state_from_core_state_preserves_mass_layout_and_epoch() {
        let core = CoreSpacecraftState::translational_mass(
            TimeTag::EphemerisTime(42.0),
            CoreFrameSpec::physical("J2000"),
            [7000.0, 1.0, 2.0],
            [0.1, 7.5, 0.2],
            450.0,
        )
        .expect("core state should build");

        let state = PySpacecraftState::from_core_state(core);

        assert_eq!(state.position, [7000.0, 1.0, 2.0]);
        assert_eq!(state.velocity, [0.1, 7.5, 0.2]);
        assert_eq!(state.mass_kg, Some(450.0));
        assert_eq!(state.frame, "J2000");
        assert_eq!(state.epoch, Some(42.0));
        assert_eq!(state.state_layout, "translational_mass7");
        assert_eq!(state.frame_semantics, "physical_cartesian");
        assert_eq!(state.time_tag, "ephemeris_time");
        assert!(state.additional_state.is_empty());
    }

    #[test]
    fn py_spacecraft_state_from_core_state_preserves_variational_additional_state() {
        let mut state_vector = Vec::with_capacity(42);
        state_vector.extend((1..=36).map(|value| value as f64));
        state_vector.extend([7000.0, 0.0, 10.0, 0.0, 7.5, 0.0]);
        let core = CoreSpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.25),
            CoreFrameSpec::rotating_nondimensional("EM_ROT"),
            StateLayout::Variational42,
            state_vector,
        )
        .expect("variational core state should build");

        let state = PySpacecraftState::from_core_state(core);

        assert_eq!(state.position, [7000.0, 0.0, 10.0]);
        assert_eq!(state.velocity, [0.0, 7.5, 0.0]);
        assert_eq!(state.mass_kg, None);
        assert_eq!(state.frame, "EM_ROT");
        assert_eq!(state.epoch, Some(0.25));
        assert_eq!(state.state_layout, "variational42");
        assert_eq!(state.frame_semantics, "rotating_nondimensional");
        assert_eq!(state.time_tag, "nondimensional");
        assert_eq!(state.additional_state.len(), 36);
        assert_eq!(state.additional_state[0], 1.0);
        assert_eq!(state.additional_state[35], 36.0);
    }
}
