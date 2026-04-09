use std::{collections::HashMap, sync::Arc};

use native_core::{
    atmosphere::{
        AtmosphereConfig, ExponentialAtmosphereConfig, WEATHER_AP_STRIDE, normalize_atmosphere_name,
    },
    dynamics::perturbations::srp::EclipseModel as CoreEclipseModel,
    scenario::{
        BodyId as CoreBodyId, DragPerturbationDecl as CoreDragPerturbationDecl,
        DragResolutionOverrides as CoreDragResolutionOverrides, DynamicsSpec as CoreDynamicsSpec,
        Egm2008PerturbationDecl as CoreEgm2008PerturbationDecl,
        GravityBodyOverrides as CoreGravityBodyOverrides,
        GravityPerturbationDecl as CoreGravityPerturbationDecl,
        PerturbationSpec as CorePerturbationSpec, ScenarioSpec as CoreScenarioSpec,
        SrpPerturbationDecl as CoreSrpPerturbationDecl,
        SrpResolutionOverrides as CoreSrpResolutionOverrides,
        ZonalGravityOverrides as CoreZonalGravityOverrides,
    },
    spacecraft::{
        FrameSpec as CoreFrameSpec, FuelTank as CoreFuelTank,
        PhysicalProperties as CorePhysicalProperties, PropulsionSystem as CorePropulsionSystem,
        Spacecraft as CoreSpacecraft, SpacecraftState as CoreSpacecraftState,
        ThrusterSpec as CoreThrusterSpec, TimeTag,
    },
    state_layout::StateLayout,
    units::{AngleDeg, BodyRadiusKm, GravParam},
    validation::Validated,
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::types::context::PyContext;

#[derive(Debug, Clone)]
enum PyScenarioZonalHarmonicsPayload {
    Declarative {
        degree: usize,
    },
    Explicit {
        body_mu: f64,
        body_radius: f64,
        j_coeffs: Vec<f64>,
        pole_ra: f64,
        pole_dec: f64,
    },
}

#[derive(Debug, Clone)]
enum PyScenarioEgm2008Payload {
    Declarative {
        degree: usize,
        order: Option<usize>,
        coeff_path: Option<String>,
    },
    Explicit {
        body_mu: f64,
        body_radius: f64,
        coeff_path: String,
        degree: usize,
        order: Option<usize>,
    },
}

#[derive(Debug, Clone)]
enum PyScenarioAtmosphericDragPayload {
    Declarative,
    Explicit {
        body_radius_km: f64,
        omega: [f64; 3],
    },
}

#[derive(Debug, Clone)]
enum PyScenarioSolarRadiationPressurePayload {
    Declarative,
    Explicit {
        occulting_body_radius_km: f64,
        sun_radius_km: f64,
    },
}

#[pyclass(name = "ScenarioZonalHarmonics", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioZonalHarmonics {
    pub(crate) body_name: String,
    payload: PyScenarioZonalHarmonicsPayload,
}

#[pymethods]
impl PyScenarioZonalHarmonics {
    #[new]
    #[pyo3(signature = (body_name, body_mu, body_radius, j_coeffs, pole_ra = 0.0, pole_dec = 90.0))]
    fn new(
        body_name: String,
        body_mu: f64,
        body_radius: f64,
        j_coeffs: Vec<f64>,
        pole_ra: f64,
        pole_dec: f64,
    ) -> Self {
        Self {
            body_name,
            payload: PyScenarioZonalHarmonicsPayload::Explicit {
                body_mu,
                body_radius,
                j_coeffs,
                pole_ra,
                pole_dec,
            },
        }
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree, ctx))]
    fn for_body(body_name: &str, degree: usize, ctx: &PyContext) -> PyResult<Self> {
        let registry = ctx.inner.bodies();
        registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        if degree > 4 {
            return Err(PyValueError::new_err(format!(
                "degree {degree} exceeds available registry data (max 4 for J2/J3/J4)"
            )));
        }
        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            payload: PyScenarioZonalHarmonicsPayload::Declarative { degree },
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
    payload: PyScenarioEgm2008Payload,
}

#[pymethods]
impl PyScenarioEgm2008 {
    #[new]
    #[pyo3(signature = (body_name, body_mu, body_radius, coeff_path, degree, order = None))]
    fn new(
        body_name: String,
        body_mu: f64,
        body_radius: f64,
        coeff_path: String,
        degree: usize,
        order: Option<usize>,
    ) -> Self {
        Self {
            body_name,
            payload: PyScenarioEgm2008Payload::Explicit {
                body_mu,
                body_radius,
                coeff_path,
                degree,
                order,
            },
        }
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree, ctx, order = None, coeff_path = None))]
    fn for_body(
        body_name: &str,
        degree: usize,
        ctx: &PyContext,
        order: Option<usize>,
        coeff_path: Option<String>,
    ) -> PyResult<Self> {
        let registry = ctx.inner.bodies();
        registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            payload: PyScenarioEgm2008Payload::Declarative {
                degree,
                order,
                coeff_path,
            },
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
    payload: PyScenarioAtmosphericDragPayload,
}

#[pymethods]
impl PyScenarioAtmosphericDrag {
    #[new]
    #[pyo3(signature = (
        body_name,
        body_radius_km,
        omega,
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
        body_radius_km: f64,
        omega: [f64; 3],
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
            body_name,
            atmosphere,
            payload: PyScenarioAtmosphericDragPayload::Explicit {
                body_radius_km,
                omega,
            },
        })
    }

    #[staticmethod]
    #[pyo3(signature = (
        body_name,
        ctx,
        atmosphere = "exponential",
        rho0 = None,
        h0 = None,
        scale_height = None,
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
    fn for_body(
        body_name: &str,
        ctx: &PyContext,
        atmosphere: &str,
        rho0: Option<f64>,
        h0: Option<f64>,
        scale_height: Option<f64>,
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
        let registry = ctx.inner.bodies();
        let body = registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        let (default_rho0, default_h0, default_sh) = match &body.physical.atmosphere {
            Some(atm) => (atm.rho0, atm.h0_km, atm.scale_h_km),
            None => (1.225, 0.0, 8.5),
        };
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
                    rho0: rho0.unwrap_or(default_rho0),
                    h0: h0.unwrap_or(default_h0),
                    scale_height: scale_height.unwrap_or(default_sh),
                },
            )
            .map_err(|err| PyValueError::new_err(err.to_string()))?
        } else {
            AtmosphereConfig::exponential(
                rho0.unwrap_or(default_rho0),
                h0.unwrap_or(default_h0),
                scale_height.unwrap_or(default_sh),
            )
        };

        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            atmosphere,
            payload: PyScenarioAtmosphericDragPayload::Declarative,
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
    payload: PyScenarioSolarRadiationPressurePayload,
}

#[pymethods]
impl PyScenarioSolarRadiationPressure {
    #[new]
    #[pyo3(signature = (body_name, occulting_body_radius_km, eclipse_model = "conical", sun_radius_km = 695700.0))]
    fn new(
        body_name: String,
        occulting_body_radius_km: f64,
        eclipse_model: &str,
        sun_radius_km: f64,
    ) -> PyResult<Self> {
        let eclipse_model = CoreEclipseModel::parse(eclipse_model).ok_or_else(|| {
            PyValueError::new_err(format!(
                "eclipse_model must be one of {}, got '{eclipse_model}'",
                CoreEclipseModel::supported_ids().join("|")
            ))
        })?;
        Ok(Self {
            body_name,
            eclipse_model,
            payload: PyScenarioSolarRadiationPressurePayload::Explicit {
                occulting_body_radius_km,
                sun_radius_km,
            },
        })
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, ctx, eclipse_model = "conical"))]
    fn for_body(body_name: &str, ctx: &PyContext, eclipse_model: &str) -> PyResult<Self> {
        let registry = ctx.inner.bodies();
        registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        let eclipse_model = CoreEclipseModel::parse(eclipse_model).ok_or_else(|| {
            PyValueError::new_err(format!(
                "eclipse_model must be one of {}, got '{eclipse_model}'",
                CoreEclipseModel::supported_ids().join("|")
            ))
        })?;
        Ok(Self {
            body_name: body_name.to_ascii_lowercase(),
            eclipse_model,
            payload: PyScenarioSolarRadiationPressurePayload::Declarative,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioSolarRadiationPressure(body={})", self.body_name)
    }
}

#[derive(Debug, Clone, PartialEq)]
enum PyDynamicsPayload {
    TwoBody {
        mu: f64,
    },
    Cr3bp {
        system: Option<String>,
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
    #[pyo3(name = "two_body")]
    fn py_two_body(mu: f64) -> Self {
        Self::two_body(mu)
    }

    #[staticmethod]
    #[pyo3(name = "cr3bp")]
    fn py_cr3bp(system: Option<String>, mu: Option<f64>) -> Self {
        Self::cr3bp(system, mu)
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

fn require_dict_item<'py>(dict: &Bound<'py, PyDict>, key: &str) -> PyResult<Bound<'py, PyAny>> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("propulsion is missing key '{key}'")))
}

fn extract_vec3(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<[f64; 3]> {
    let values: Vec<f64> = require_dict_item(dict, key)?.extract()?;
    if values.len() != 3 {
        return Err(PyValueError::new_err(format!(
            "propulsion field '{key}' must have exactly 3 elements"
        )));
    }
    Ok([values[0], values[1], values[2]])
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct PyThrusterTransport {
    name: String,
    position_b: [f64; 3],
    direction_b: [f64; 3],
    max_thrust_n: f64,
    isp_s: f64,
}

impl PyThrusterTransport {
    fn from_dict(dict: &Bound<'_, PyDict>) -> PyResult<Self> {
        Ok(Self {
            name: require_dict_item(dict, "name")?.extract()?,
            position_b: extract_vec3(dict, "position_b")?,
            direction_b: extract_vec3(dict, "direction_b")?,
            max_thrust_n: require_dict_item(dict, "max_thrust_n")?.extract()?,
            isp_s: require_dict_item(dict, "isp_s")?.extract()?,
        })
    }

    fn to_core(&self) -> CoreThrusterSpec {
        CoreThrusterSpec {
            name: self.name.clone(),
            position_b: self.position_b,
            direction_b: self.direction_b,
            max_thrust_n: self.max_thrust_n,
            isp_s: self.isp_s,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct PyFuelTankTransport {
    name: String,
    fuel_mass_kg: f64,
}

impl PyFuelTankTransport {
    fn from_dict(dict: &Bound<'_, PyDict>) -> PyResult<Self> {
        Ok(Self {
            name: require_dict_item(dict, "name")?.extract()?,
            fuel_mass_kg: require_dict_item(dict, "fuel_mass_kg")?.extract()?,
        })
    }

    fn to_core(&self) -> CoreFuelTank {
        CoreFuelTank {
            name: self.name.clone(),
            fuel_mass_kg: self.fuel_mass_kg,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct PyPropulsionTransport {
    thrusters: Vec<PyThrusterTransport>,
    tanks: Vec<PyFuelTankTransport>,
    thruster_tank_map: Vec<usize>,
}

impl PyPropulsionTransport {
    fn from_py(py: Python<'_>, raw: Py<PyAny>) -> PyResult<Self> {
        let dict = raw.bind(py).cast::<PyDict>()?;
        let thruster_payloads: Vec<Py<PyAny>> = require_dict_item(dict, "thrusters")?.extract()?;
        let tank_payloads: Vec<Py<PyAny>> = require_dict_item(dict, "tanks")?.extract()?;
        let thruster_tank_map = require_dict_item(dict, "thruster_tank_map")?.extract()?;

        let thrusters = thruster_payloads
            .iter()
            .map(|payload| PyThrusterTransport::from_dict(payload.bind(py).cast::<PyDict>()?))
            .collect::<PyResult<Vec<_>>>()?;
        let tanks = tank_payloads
            .iter()
            .map(|payload| PyFuelTankTransport::from_dict(payload.bind(py).cast::<PyDict>()?))
            .collect::<PyResult<Vec<_>>>()?;

        Ok(Self {
            thrusters,
            tanks,
            thruster_tank_map,
        })
    }

    fn to_core(&self) -> CorePropulsionSystem {
        CorePropulsionSystem {
            tanks: self
                .tanks
                .iter()
                .map(PyFuelTankTransport::to_core)
                .collect(),
            thrusters: self
                .thrusters
                .iter()
                .map(PyThrusterTransport::to_core)
                .collect(),
            thruster_tank_map: self.thruster_tank_map.clone(),
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PySpacecraftSpec {
    pub(crate) name: String,
    pub(crate) mass_kg: f64,
    pub(crate) area_m2: f64,
    pub(crate) cd: f64,
    pub(crate) cr: f64,
    /// Optional raw state vector used for custom-dynamics requests.
    pub(crate) y0: Option<Vec<f64>>,
    pub(crate) propulsion: Option<PyPropulsionTransport>,
}

#[pymethods]
impl PySpacecraftSpec {
    #[new]
    #[pyo3(signature = (name, mass_kg, area_m2, cd, cr, y0 = None, propulsion = None))]
    fn new(
        py: Python<'_>,
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        y0: Option<Vec<f64>>,
        propulsion: Option<Py<PyAny>>,
    ) -> PyResult<Self> {
        Self::from_parts(
            name,
            mass_kg,
            area_m2,
            cd,
            cr,
            y0,
            propulsion
                .map(|payload| PyPropulsionTransport::from_py(py, payload))
                .transpose()?,
        )
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftSpec(name={}, has_y0={}, has_propulsion={})",
            self.name,
            self.y0.is_some(),
            self.propulsion.is_some()
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PySpacecraftState {
    pub(crate) position: [f64; 3],
    pub(crate) velocity: [f64; 3],
    pub(crate) mass_kg: Option<f64>,
    pub(crate) additional_state: Vec<f64>,
    pub(crate) frame: String,
    pub(crate) epoch: Option<f64>,
    pub(crate) state_layout: String,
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

    #[getter]
    fn position(&self) -> Vec<f64> {
        self.position.to_vec()
    }

    #[getter]
    fn velocity(&self) -> Vec<f64> {
        self.velocity.to_vec()
    }

    #[getter]
    fn mass_kg(&self) -> Option<f64> {
        self.mass_kg
    }

    #[getter]
    fn additional_state(&self) -> Vec<f64> {
        self.additional_state.clone()
    }

    #[getter]
    fn frame(&self) -> String {
        self.frame.clone()
    }

    #[getter]
    fn epoch(&self) -> Option<f64> {
        self.epoch
    }

    #[getter]
    fn state_layout(&self) -> String {
        self.state_layout.clone()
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
            self.dynamics.to_core()?,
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
            payload: PyDynamicsPayload::TwoBody { mu },
        }
    }

    pub(crate) fn cr3bp(system: Option<String>, mu: Option<f64>) -> Self {
        Self {
            payload: PyDynamicsPayload::Cr3bp { system, mu },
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

    pub(crate) fn is_custom(&self) -> bool {
        matches!(self.payload, PyDynamicsPayload::Custom { .. })
    }

    pub(crate) fn is_nbody(&self) -> bool {
        matches!(self.payload, PyDynamicsPayload::NBody)
    }

    pub(crate) fn to_core(&self) -> PyResult<CoreDynamicsSpec> {
        Ok(match &self.payload {
            PyDynamicsPayload::TwoBody { mu } => CoreDynamicsSpec::TwoBody {
                mu: GravParam::new(*mu),
            },
            PyDynamicsPayload::Cr3bp { system, mu } => CoreDynamicsSpec::Cr3bp {
                system: system.clone(),
                mu: mu.map(GravParam::new),
            },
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

impl PySpacecraftSpec {
    pub(crate) fn from_parts(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        y0: Option<Vec<f64>>,
        propulsion: Option<PyPropulsionTransport>,
    ) -> PyResult<Self> {
        if let Some(state_vector) = y0.as_ref() {
            if state_vector.is_empty() {
                return Err(PyValueError::new_err(
                    "y0 must contain at least one state value",
                ));
            }
            if state_vector.iter().any(|value| !value.is_finite()) {
                return Err(PyValueError::new_err("y0 must contain only finite values"));
            }
        }

        Ok(Self {
            name,
            mass_kg,
            area_m2,
            cd,
            cr,
            y0,
            propulsion,
        })
    }

    pub(crate) fn to_core_propulsion(&self) -> PyResult<Option<CorePropulsionSystem>> {
        match &self.propulsion {
            Some(propulsion) => {
                let core = propulsion.to_core();
                core.validate()
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                Ok(Some(core))
            }
            None => Ok(None),
        }
    }

    pub(crate) fn to_core_spacecraft(&self) -> PyResult<CoreSpacecraft> {
        let physical = CorePhysicalProperties::new(self.mass_kg, self.area_m2, self.cd, self.cr)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let mut spacecraft =
            CoreSpacecraft::new(physical).map_err(|err| PyValueError::new_err(err.to_string()))?;
        if let Some(propulsion) = self.to_core_propulsion()? {
            spacecraft = spacecraft.with_propulsion(propulsion);
        }
        spacecraft
            .validate()
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        Ok(spacecraft)
    }

    pub(crate) fn legacy_y0(&self) -> PyResult<&[f64]> {
        self.y0.as_deref().ok_or_else(|| {
            PyValueError::new_err(
                "spacecraft y0 is required when the typed request omits a typed spacecraft state",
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
        if state_vector.len() != 6 && state_vector.len() != 7 {
            return Err(PyValueError::new_err(
                "state_vector must have exactly 6 or 7 elements (position + velocity [+ mass])",
            ));
        }
        Ok(Self {
            position: [state_vector[0], state_vector[1], state_vector[2]],
            velocity: [state_vector[3], state_vector[4], state_vector[5]],
            mass_kg: state_vector.get(6).copied(),
            additional_state: Vec::new(),
            frame,
            epoch,
            state_layout: match state_vector.len() {
                6 => "translational6".to_string(),
                7 => "translational_mass7".to_string(),
                _ => unreachable!("state_vector length already validated"),
            },
        })
    }

    pub(crate) fn from_core_state(state: CoreSpacecraftState) -> Self {
        let epoch = match state.time {
            TimeTag::EphemerisTime(value)
            | TimeTag::RelativeSeconds(value)
            | TimeTag::Nondimensional(value) => Some(value),
        };
        Self {
            position: state.position,
            velocity: state.velocity,
            mass_kg: state.mass_kg,
            additional_state: state.additional_state,
            frame: state.frame.name,
            epoch,
            state_layout: state_layout_name(state.state_layout).to_string(),
        }
    }

    pub(crate) fn state_vector(&self) -> Vec<f64> {
        match self.state_layout.as_str() {
            "translational6" => {
                let mut state = Vec::with_capacity(6);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            "translational_mass7" => {
                let mut state = Vec::with_capacity(7);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                if let Some(mass_kg) = self.mass_kg {
                    state.push(mass_kg);
                }
                state
            }
            "variational42" => {
                let mut state = Vec::with_capacity(42);
                state.extend_from_slice(&self.additional_state);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            _ => {
                let mut state = Vec::with_capacity(
                    6 + usize::from(self.mass_kg.is_some()) + self.additional_state.len(),
                );
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                if let Some(mass_kg) = self.mass_kg {
                    state.push(mass_kg);
                }
                state.extend_from_slice(&self.additional_state);
                state
            }
        }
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

fn state_layout_name(state_layout: StateLayout) -> &'static str {
    match state_layout {
        StateLayout::Translational6 => "translational6",
        StateLayout::TranslationalMass7 => "translational_mass7",
        StateLayout::Variational42 => "variational42",
        StateLayout::Arbitrary => "arbitrary",
    }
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
            let decl = match spec.payload {
                PyScenarioZonalHarmonicsPayload::Declarative { degree } => {
                    CoreGravityPerturbationDecl {
                        body,
                        degree,
                        overrides: None,
                    }
                }
                PyScenarioZonalHarmonicsPayload::Explicit {
                    body_mu,
                    body_radius,
                    j_coeffs,
                    pole_ra,
                    pole_dec,
                } => CoreGravityPerturbationDecl {
                    body,
                    degree: j_coeffs.len() + 1,
                    overrides: Some(CoreZonalGravityOverrides {
                        body_mu: GravParam::new(body_mu),
                        body_radius: BodyRadiusKm::new(body_radius),
                        j_coeffs,
                        pole_ra: AngleDeg::new(pole_ra),
                        pole_dec: AngleDeg::new(pole_dec),
                    }),
                },
            };
            specs.push(CorePerturbationSpec::ZonalGravity(decl));
        } else if let Ok(spec) = payload.extract::<PyScenarioEgm2008>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = match spec.payload {
                PyScenarioEgm2008Payload::Declarative {
                    degree,
                    order,
                    coeff_path,
                } => CoreEgm2008PerturbationDecl {
                    body,
                    degree,
                    order,
                    coeff_path,
                    body_overrides: None,
                },
                PyScenarioEgm2008Payload::Explicit {
                    body_mu,
                    body_radius,
                    coeff_path,
                    degree,
                    order,
                } => CoreEgm2008PerturbationDecl {
                    body,
                    degree,
                    order,
                    coeff_path: Some(coeff_path),
                    body_overrides: Some(CoreGravityBodyOverrides {
                        body_mu: GravParam::new(body_mu),
                        body_radius: BodyRadiusKm::new(body_radius),
                    }),
                },
            };
            specs.push(CorePerturbationSpec::Egm2008(decl));
        } else if let Ok(spec) = payload.extract::<PyScenarioAtmosphericDrag>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = match spec.payload {
                PyScenarioAtmosphericDragPayload::Declarative => CoreDragPerturbationDecl {
                    body,
                    atmosphere: spec.atmosphere,
                    overrides: None,
                },
                PyScenarioAtmosphericDragPayload::Explicit {
                    body_radius_km,
                    omega,
                } => CoreDragPerturbationDecl {
                    body,
                    atmosphere: spec.atmosphere,
                    overrides: Some(CoreDragResolutionOverrides {
                        body_radius_km: BodyRadiusKm::new(body_radius_km),
                        omega,
                    }),
                },
            };
            specs.push(CorePerturbationSpec::Drag(decl));
        } else if let Ok(spec) = payload.extract::<PyScenarioSolarRadiationPressure>() {
            let body = CoreBodyId::new(spec.body_name)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let decl = match spec.payload {
                PyScenarioSolarRadiationPressurePayload::Declarative => CoreSrpPerturbationDecl {
                    body,
                    eclipse_model: spec.eclipse_model,
                    overrides: None,
                },
                PyScenarioSolarRadiationPressurePayload::Explicit {
                    occulting_body_radius_km,
                    sun_radius_km,
                } => CoreSrpPerturbationDecl {
                    body,
                    eclipse_model: spec.eclipse_model,
                    overrides: Some(CoreSrpResolutionOverrides {
                        occulting_body_radius_km: BodyRadiusKm::new(occulting_body_radius_km),
                        sun_radius_km: BodyRadiusKm::new(sun_radius_km),
                    }),
                },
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
        bodies::BodyRegistry,
        context::Context,
        errors::LeibnizResult,
        spacecraft::{
            FuelTank as CoreFuelTank, PropulsionSystem as CorePropulsionSystem,
            ThrusterSpec as CoreThrusterSpec,
        },
        spice::SpiceBackend,
    };

    use super::*;

    #[derive(Clone, Copy)]
    struct StubSpice;

    impl SpiceBackend for StubSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn test_context() -> PyContext {
        let spice: &'static StubSpice = Box::leak(Box::new(StubSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        PyContext {
            inner: Context::new(spice, bodies),
        }
    }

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
    fn zonal_for_body_extracts_declarative_core_spec() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let payload = PyScenarioZonalHarmonics::for_body("earth", 4, &ctx)
                .expect("for_body should validate and build");
            let payload = Py::new(py, payload)
                .expect("payload should allocate")
                .into_any();

            let specs = extract_scenario_perturbations(py, &[payload])
                .expect("payload should convert to core perturbation spec");

            match &specs[0] {
                CorePerturbationSpec::ZonalGravity(decl) => {
                    assert_eq!(decl.body.as_str(), "earth");
                    assert_eq!(decl.degree, 4);
                    assert!(decl.overrides.is_none());
                }
                other => panic!("expected declarative zonal gravity spec, got {other:?}"),
            }
        });
    }

    #[test]
    fn explicit_zonal_constructor_extracts_override_core_spec() {
        Python::initialize();
        Python::attach(|py| {
            let payload = PyScenarioZonalHarmonics::new(
                "earth".into(),
                398600.0,
                6378.0,
                vec![1.08263e-3, -2.54e-6],
                0.0,
                90.0,
            );
            let payload = Py::new(py, payload)
                .expect("payload should allocate")
                .into_any();

            let specs = extract_scenario_perturbations(py, &[payload])
                .expect("payload should convert to core perturbation spec");

            match &specs[0] {
                CorePerturbationSpec::ZonalGravity(decl) => {
                    assert_eq!(decl.degree, 3);
                    let overrides = decl
                        .overrides
                        .as_ref()
                        .expect("explicit constructor should create overrides");
                    assert!((overrides.body_mu.raw() - 398600.0).abs() < 1.0e-12);
                    assert!((overrides.body_radius.raw() - 6378.0).abs() < 1.0e-12);
                    assert_eq!(overrides.j_coeffs, vec![1.08263e-3, -2.54e-6]);
                    assert!((overrides.pole_ra.raw() - 0.0).abs() < 1.0e-12);
                    assert!((overrides.pole_dec.raw() - 90.0).abs() < 1.0e-12);
                }
                other => panic!("expected zonal gravity overrides, got {other:?}"),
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
            None,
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
            None,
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
            None,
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
            .to_core_state(
                TimeTag::EphemerisTime(0.0),
                CoreFrameSpec::physical("J2000"),
            )
            .expect("7-element state should convert to core");

        assert_eq!(state.state_vector().len(), 7);
        assert_eq!(core.mass_kg, Some(450.0));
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
        assert_eq!(state.additional_state.len(), 36);
        assert_eq!(state.additional_state[0], 1.0);
        assert_eq!(state.additional_state[35], 36.0);
    }
}
