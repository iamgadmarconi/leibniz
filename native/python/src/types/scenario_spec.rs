use std::{path::PathBuf, sync::Arc};

use native_core::{
    atmosphere::{
        AtmosphereConfig, ExponentialAtmosphereConfig, WEATHER_AP_STRIDE, normalize_atmosphere_name,
    },
    context::Context,
    dynamics::{
        build_nbody_ephemeris_from_registry, perturbations::srp::EclipseModel as CoreEclipseModel,
    },
    scenario::{
        BodyId as CoreBodyId, DragPerturbationSpec as CoreDragPerturbationSpec,
        DynamicsSpec as CoreDynamicsSpec, GravityModel as CoreGravityModel,
        GravityPerturbationSpec as CoreGravityPerturbationSpec,
        PerturbationSpec as CorePerturbationSpec, ScenarioSpec as CoreScenarioSpec,
        SrpPerturbationSpec as CoreSrpPerturbationSpec,
    },
    spacecraft::{
        FrameSpec as CoreFrameSpec, PhysicalProperties as CorePhysicalProperties,
        Spacecraft as CoreSpacecraft, SpacecraftState as CoreSpacecraftState, TimeTag,
    },
    units::{AngleDeg, BodyRadiusKm, GravParam},
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::{
    bindings::py_errors::to_py_err,
    types::{burn::ImpulsiveBurn, context::PyContext},
};

#[pyclass(name = "ScenarioZonalHarmonics", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioZonalHarmonics {
    pub(crate) body_name: String,
    pub(crate) body_mu: f64,
    pub(crate) body_radius: f64,
    pub(crate) j_coeffs: Vec<f64>,
    pub(crate) pole_ra: f64,
    pub(crate) pole_dec: f64,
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
            body_mu,
            body_radius,
            j_coeffs,
            pole_ra,
            pole_dec,
        }
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree, ctx))]
    fn for_body(body_name: &str, degree: usize, ctx: &PyContext) -> PyResult<Self> {
        let registry = ctx.inner.bodies();
        let body = registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        if degree > 4 {
            return Err(PyValueError::new_err(format!(
                "degree {degree} exceeds available registry data (max 4 for J2/J3/J4)"
            )));
        }
        let all_j = [body.physical.j2, body.physical.j3, body.physical.j4];
        let n = degree.max(2) - 1;
        Ok(Self::new(
            body_name.to_ascii_lowercase(),
            body.mu_km3_s2,
            body.radius_km,
            all_j[..n].to_vec(),
            body.physical.pole_ra_deg,
            body.physical.pole_dec_deg,
        ))
    }

    fn __repr__(&self) -> String {
        format!("ScenarioZonalHarmonics(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioEgm2008", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioEgm2008 {
    pub(crate) body_name: String,
    pub(crate) body_mu: f64,
    pub(crate) body_radius: f64,
    pub(crate) coeff_path: String,
    pub(crate) degree: usize,
    pub(crate) order: usize,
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
            body_mu,
            body_radius,
            coeff_path,
            degree,
            order: order.unwrap_or(degree),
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
        let body = registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        Ok(Self::new(
            body_name.to_ascii_lowercase(),
            body.mu_km3_s2,
            body.radius_km,
            coeff_path.unwrap_or(resolve_egm_coeff_path(body_name)?),
            degree,
            order,
        ))
    }

    fn __repr__(&self) -> String {
        format!("ScenarioEgm2008(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioAtmosphericDrag", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioAtmosphericDrag {
    pub(crate) body_name: String,
    pub(crate) body_radius_km: f64,
    pub(crate) omega: [f64; 3],
    pub(crate) atmosphere: AtmosphereConfig,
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
                native_core::dynamics::providers::MAX_PROVIDER_SAMPLE_POINTS,
            )
            .map_err(|err| PyValueError::new_err(err.to_string()))?
        } else {
            AtmosphereConfig::exponential(rho0, h0, scale_height)
        };

        Ok(Self {
            body_name,
            body_radius_km,
            omega,
            atmosphere,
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
        let omega = native_core::dynamics::perturbations::drag::omega_from_pole(
            body.physical.pole_ra_deg,
            body.physical.pole_dec_deg,
            body.physical.rotation_rate_rad_s,
        );
        Self::new(
            body_name.to_ascii_lowercase(),
            body.radius_km,
            omega,
            atmosphere,
            rho0.unwrap_or(default_rho0),
            h0.unwrap_or(default_h0),
            scale_height.unwrap_or(default_sh),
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

    fn __repr__(&self) -> String {
        format!("ScenarioAtmosphericDrag(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioSolarRadiationPressure", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioSolarRadiationPressure {
    pub(crate) body_name: String,
    pub(crate) occulting_body_radius_km: f64,
    pub(crate) sun_radius_km: f64,
    pub(crate) eclipse_model: CoreEclipseModel,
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
            occulting_body_radius_km,
            sun_radius_km,
            eclipse_model,
        })
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, ctx, eclipse_model = "conical"))]
    fn for_body(body_name: &str, ctx: &PyContext, eclipse_model: &str) -> PyResult<Self> {
        let registry = ctx.inner.bodies();
        let body = registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        let sun_radius = registry
            .get("sun")
            .map(|sun| sun.radius_km)
            .unwrap_or(695700.0);
        Self::new(
            body_name.to_ascii_lowercase(),
            body.radius_km,
            eclipse_model,
            sun_radius,
        )
    }

    fn __repr__(&self) -> String {
        format!("ScenarioSolarRadiationPressure(body={})", self.body_name)
    }
}

#[pyclass]
#[derive(Debug)]
pub struct PyScenarioSpec {
    /// "two_body" | "cr3bp" | "nbody"
    pub(crate) dynamics_type: String,
    pub(crate) mu: Option<f64>,
    pub(crate) cr3bp_system: Option<String>,
    pub(crate) cr3bp_mu: Option<f64>,
    pub(crate) body_names: Vec<String>,
    pub(crate) nbody_epoch: Option<f64>,
    pub(crate) epoch_et: Option<f64>,
    pub(crate) central_body: Option<String>,
    pub(crate) frame: String,
    pub(crate) typed_perturbations: Vec<Py<PyAny>>,
    /// Legacy compatibility field for `propagate_scenario_batch`.
    pub(crate) raw_compat_perturbations: Option<Py<PyDict>>,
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
        frame = "J2000",
        perturbations = None,
        raw_compat_perturbations = None,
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
        frame: &str,
        perturbations: Option<Vec<Py<PyAny>>>,
        raw_compat_perturbations: Option<Py<PyDict>>,
    ) -> PyResult<Self> {
        Self::from_parts(
            dynamics_type,
            mu,
            cr3bp_system,
            cr3bp_mu,
            body_names,
            nbody_epoch,
            epoch_et,
            central_body,
            frame.to_string(),
            perturbations,
            raw_compat_perturbations,
        )
    }

    fn __repr__(&self) -> String {
        format!(
            "PyScenarioSpec(dynamics={}, central_body={:?}, frame={})",
            self.dynamics_type, self.central_body, self.frame
        )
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

impl PyScenarioSpec {
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn from_parts(
        dynamics_type: &str,
        mu: Option<f64>,
        cr3bp_system: Option<String>,
        cr3bp_mu: Option<f64>,
        body_names: Option<Vec<String>>,
        nbody_epoch: Option<f64>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        frame: String,
        perturbations: Option<Vec<Py<PyAny>>>,
        raw_compat_perturbations: Option<Py<PyDict>>,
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
                if body_names.as_ref().is_none_or(|names| names.is_empty()) {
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

        if frame.trim().is_empty() {
            return Err(PyValueError::new_err("scenario frame must be non-empty"));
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
            frame,
            typed_perturbations: perturbations.unwrap_or_default(),
            raw_compat_perturbations,
        })
    }

    pub(crate) fn perturbations_dict<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyDict>> {
        self.raw_compat_perturbations
            .as_ref()
            .map(|p| p.bind(py).clone())
    }

    pub(crate) fn clone_ref(&self, py: Python<'_>) -> Self {
        Self {
            dynamics_type: self.dynamics_type.clone(),
            mu: self.mu,
            cr3bp_system: self.cr3bp_system.clone(),
            cr3bp_mu: self.cr3bp_mu,
            body_names: self.body_names.clone(),
            nbody_epoch: self.nbody_epoch,
            epoch_et: self.epoch_et,
            central_body: self.central_body.clone(),
            frame: self.frame.clone(),
            typed_perturbations: self
                .typed_perturbations
                .iter()
                .map(|payload| payload.clone_ref(py))
                .collect(),
            raw_compat_perturbations: self
                .raw_compat_perturbations
                .as_ref()
                .map(|payload| payload.clone_ref(py)),
        }
    }

    pub(crate) fn to_core_scenario(
        &self,
        py: Python<'_>,
        ctx: &Context<'_>,
        t_eval: &[f64],
    ) -> PyResult<CoreScenarioSpec> {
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

        let dynamics = match self.dynamics_type.as_str() {
            "two_body" => CoreDynamicsSpec::TwoBody {
                mu: GravParam::new(
                    self.mu
                        .ok_or_else(|| PyValueError::new_err("two_body dynamics requires mu"))?,
                ),
            },
            "cr3bp" => CoreDynamicsSpec::Cr3bp {
                system: self.cr3bp_system.clone(),
                mu: self.cr3bp_mu.map(GravParam::new),
            },
            "nbody" => {
                if t_eval.len() < 2 {
                    return Err(PyValueError::new_err(
                        "nbody typed requests require at least two t_eval points",
                    ));
                }
                let central_body_name = self
                    .central_body
                    .as_deref()
                    .ok_or_else(|| PyValueError::new_err("nbody dynamics requires central_body"))?;
                let epoch = self
                    .nbody_epoch
                    .or(self.epoch_et)
                    .ok_or_else(|| PyValueError::new_err("nbody dynamics requires an epoch"))?;
                let name_refs: Vec<&str> = self.body_names.iter().map(String::as_str).collect();
                let data = build_nbody_ephemeris_from_registry(
                    &name_refs,
                    central_body_name,
                    epoch,
                    t_eval[0],
                    *t_eval.last().expect("t_eval length already checked"),
                    256,
                    8192,
                    1.0,
                    ctx,
                )
                .map_err(to_py_err)?;
                CoreDynamicsSpec::NBody {
                    central_mu: data.central_mu,
                    mus: data.third_body_mus,
                    positions: Arc::<[f64]>::from(data.third_body_positions_flat),
                    sample_times: Arc::<[f64]>::from(data.sample_times_rel),
                    all_positions: Some(Arc::<[f64]>::from(data.all_positions_flat)),
                    all_n_bodies: Some(data.all_n_bodies),
                    sun_body_index: data.sun_body_index,
                    central_body_index: data.central_body_index,
                }
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unsupported dynamics_type '{other}'"
                )));
            }
        };

        CoreScenarioSpec::new(
            dynamics,
            self.frame.clone(),
            self.epoch_et,
            central_body,
            body_ids,
            perturbations,
        )
        .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

impl PySpacecraftSpec {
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
        let physical = CorePhysicalProperties::new(self.mass_kg, self.area_m2, self.cd, self.cr)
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

fn extract_scenario_perturbations(
    py: Python<'_>,
    perturbations: &[Py<PyAny>],
) -> PyResult<Vec<CorePerturbationSpec>> {
    let mut specs = Vec::with_capacity(perturbations.len());
    for payload in perturbations {
        let payload = payload.bind(py);
        if let Ok(spec) = payload.extract::<PyScenarioZonalHarmonics>() {
            specs.push(CorePerturbationSpec::Gravity(CoreGravityPerturbationSpec {
                body: CoreBodyId::new(spec.body_name)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?,
                body_mu: GravParam::new(spec.body_mu),
                body_radius: BodyRadiusKm::new(spec.body_radius),
                model: CoreGravityModel::Zonal {
                    j_coeffs: spec.j_coeffs,
                    pole_ra: AngleDeg::new(spec.pole_ra),
                    pole_dec: AngleDeg::new(spec.pole_dec),
                },
            }));
        } else if let Ok(spec) = payload.extract::<PyScenarioEgm2008>() {
            specs.push(CorePerturbationSpec::Gravity(CoreGravityPerturbationSpec {
                body: CoreBodyId::new(spec.body_name)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?,
                body_mu: GravParam::new(spec.body_mu),
                body_radius: BodyRadiusKm::new(spec.body_radius),
                model: CoreGravityModel::Egm2008 {
                    coeff_path: spec.coeff_path,
                    degree: spec.degree,
                    order: spec.order,
                },
            }));
        } else if let Ok(spec) = payload.extract::<PyScenarioAtmosphericDrag>() {
            specs.push(CorePerturbationSpec::Drag(CoreDragPerturbationSpec {
                body: CoreBodyId::new(spec.body_name)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?,
                body_radius_km: BodyRadiusKm::new(spec.body_radius_km),
                omega: spec.omega,
                atmosphere: spec.atmosphere,
            }));
        } else if let Ok(spec) = payload.extract::<PyScenarioSolarRadiationPressure>() {
            specs.push(CorePerturbationSpec::Srp(CoreSrpPerturbationSpec {
                body: CoreBodyId::new(spec.body_name)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?,
                occulting_body_radius_km: BodyRadiusKm::new(spec.occulting_body_radius_km),
                sun_radius_km: BodyRadiusKm::new(spec.sun_radius_km),
                eclipse_model: spec.eclipse_model,
            }));
        } else {
            return Err(PyValueError::new_err(
                "scenario perturbation must be one of: ScenarioZonalHarmonics, ScenarioEgm2008, ScenarioAtmosphericDrag, ScenarioSolarRadiationPressure",
            ));
        }
    }
    Ok(specs)
}

const EGM_COEFF_FILES: &[(&str, &str)] = &[(
    "earth",
    "EGM2008_Spherical_Harmonics/EGM2008_to2190_TideFree",
)];

fn resolve_egm_coeff_path(body_name: &str) -> PyResult<String> {
    let key = body_name.to_ascii_lowercase();
    let rel = EGM_COEFF_FILES
        .iter()
        .find(|(candidate, _)| *candidate == key)
        .map(|(_, value)| *value)
        .ok_or_else(|| {
            PyValueError::new_err(format!(
                "No default EGM coefficient file for body '{body_name}'. Pass coeff_path explicitly."
            ))
        })?;
    let data_dir = std::env::var("LEIBNIZ_DATA").map_err(|_| {
        PyValueError::new_err(
            "LEIBNIZ_DATA environment variable not set. Set it or pass coeff_path explicitly.",
        )
    })?;
    let path = PathBuf::from(&data_dir).join("gravity").join(rel);
    if !path.exists() {
        return Err(PyValueError::new_err(format!(
            "EGM coefficient file not found: {}",
            path.display()
        )));
    }
    Ok(path.to_string_lossy().into_owned())
}
