use std::sync::Arc;

use native_core::{
    atmosphere::{
        AtmosphereConfig, ExponentialAtmosphereConfig, WEATHER_AP_STRIDE, normalize_atmosphere_name,
    },
    dynamics::{
        perturbations::{DragConfig, PerturbationConfig, srp::EclipseModel as CoreEclipseModel},
        providers::MAX_PROVIDER_SAMPLE_POINTS,
    },
    units::{AngleDeg, AreaM2, BodyRadiusKm, GravParam, MassKg},
};
use pyo3::{exceptions::PyValueError, prelude::*};

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EclipseModel {
    Cylindrical = 0,
    Conical = 1,
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ZonalHarmonics {
    pub(crate) config: PerturbationConfig,
}

#[pymethods]
impl ZonalHarmonics {
    #[new]
    #[pyo3(signature = (body_mu, body_radius, j_coeffs, pole_ra=0.0, pole_dec=90.0))]
    fn new(
        body_mu: f64,
        body_radius: f64,
        j_coeffs: Vec<f64>,
        pole_ra: f64,
        pole_dec: f64,
    ) -> Self {
        Self {
            config: PerturbationConfig::ZonalHarmonics {
                body_mu: GravParam::new(body_mu),
                body_radius: BodyRadiusKm::new(body_radius),
                j_coeffs,
                pole_ra: AngleDeg::new(pole_ra),
                pole_dec: AngleDeg::new(pole_dec),
            },
        }
    }
    fn __repr__(&self) -> String {
        "ZonalHarmonics(...)".to_string()
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Egm2008 {
    pub(crate) config: PerturbationConfig,
}

#[pymethods]
impl Egm2008 {
    #[new]
    #[pyo3(signature = (body_mu, body_radius, coeff_path, degree, order=None))]
    fn new(
        body_mu: f64,
        body_radius: f64,
        coeff_path: String,
        degree: usize,
        order: Option<usize>,
    ) -> Self {
        Self {
            config: PerturbationConfig::Egm2008 {
                body_mu: GravParam::new(body_mu),
                body_radius: BodyRadiusKm::new(body_radius),
                coeff_path,
                degree,
                order: order.unwrap_or(degree),
            },
        }
    }
    fn __repr__(&self) -> String {
        "Egm2008(...)".to_string()
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct AtmosphericDrag {
    pub(crate) config: PerturbationConfig,
}

#[pymethods]
impl AtmosphericDrag {
    #[new]
    #[pyo3(signature = (
        cd, area_m2, mass_kg, body_radius_km, omega,
        atmosphere="exponential",
        rho0=1.225, h0=0.0, scale_height=8.5,
        f107=150.0, f107a=None, ap=4.0, ap_history=None,
        epoch_day=1.0, epoch_utsec=0.0,
        weather_sample_times=None, f107_series=None, f107a_series=None, ap_series_flat=None,
        allow_fallback=false
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        cd: f64,
        area_m2: f64,
        mass_kg: f64,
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
        let drag = DragConfig {
            cd,
            area_m2: AreaM2::new(area_m2),
            mass_kg: MassKg::new(mass_kg),
            body_radius_km: BodyRadiusKm::new(body_radius_km),
            omega,
        };
        let atm_name = normalize_atmosphere_name(atmosphere);
        let atm = if atm_name == "nrlmsis21" {
            let ap_hist = if let Some(values) = ap_history {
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
                ap_hist,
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
                MAX_PROVIDER_SAMPLE_POINTS,
            )
            .map_err(|e| PyValueError::new_err(e.to_string()))?
        } else {
            AtmosphereConfig::exponential(rho0, h0, scale_height)
        };
        Ok(Self {
            config: PerturbationConfig::Drag {
                drag,
                atmosphere: atm,
            },
        })
    }
    /// Construct from pole orientation angles instead of a pre-computed omega vector.
    ///
    /// Computes ``omega = rotation_rate * [cos(dec)*cos(ra), cos(dec)*sin(ra), sin(dec)]``
    /// internally (angles in degrees, rate in rad/s).
    #[staticmethod]
    #[pyo3(signature = (
        cd, area_m2, mass_kg, body_radius_km,
        pole_ra_deg, pole_dec_deg, rotation_rate,
        atmosphere="exponential",
        rho0=1.225, h0=0.0, scale_height=8.5,
        f107=150.0, f107a=None, ap=4.0, ap_history=None,
        epoch_day=1.0, epoch_utsec=0.0,
        weather_sample_times=None, f107_series=None, f107a_series=None,
        ap_series_flat=None, allow_fallback=false
    ))]
    #[expect(clippy::too_many_arguments)]
    fn from_pole(
        cd: f64,
        area_m2: f64,
        mass_kg: f64,
        body_radius_km: f64,
        pole_ra_deg: f64,
        pole_dec_deg: f64,
        rotation_rate: f64,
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
        let omega = native_core::dynamics::perturbations::drag::omega_from_pole(
            pole_ra_deg,
            pole_dec_deg,
            rotation_rate,
        );
        Self::new(
            cd,
            area_m2,
            mass_kg,
            body_radius_km,
            omega,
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

    fn __repr__(&self) -> String {
        "AtmosphericDrag(...)".to_string()
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct SolarRadiationPressure {
    pub(crate) config: PerturbationConfig,
}

#[pymethods]
impl SolarRadiationPressure {
    #[new]
    #[pyo3(signature = (cr, area_m2, mass_kg, occulting_body_radius_km, eclipse_model="conical", sun_radius_km=695700.0))]
    fn new(
        cr: f64,
        area_m2: f64,
        mass_kg: f64,
        occulting_body_radius_km: f64,
        eclipse_model: &str,
        sun_radius_km: f64,
    ) -> PyResult<Self> {
        let model = CoreEclipseModel::parse(eclipse_model).ok_or_else(|| {
            PyValueError::new_err(format!(
                "eclipse_model must be one of {}, got '{eclipse_model}'",
                CoreEclipseModel::supported_ids().join("|")
            ))
        })?;
        Ok(Self {
            config: PerturbationConfig::Srp {
                cr,
                area_m2: AreaM2::new(area_m2),
                mass_kg: MassKg::new(mass_kg),
                occulting_body_radius_km: BodyRadiusKm::new(occulting_body_radius_km),
                sun_radius_km: BodyRadiusKm::new(sun_radius_km),
                eclipse_model: model,
            },
        })
    }
    fn __repr__(&self) -> String {
        "SolarRadiationPressure(...)".to_string()
    }
}

/// Try to downcast a Python object to any of the perturbation pyclass types
/// and extract the inner PerturbationConfig.
pub fn extract_perturbation_configs(
    py: Python<'_>,
    objects: Vec<Bound<'_, PyAny>>,
) -> PyResult<Vec<PerturbationConfig>> {
    let mut configs = Vec::with_capacity(objects.len());
    for obj in &objects {
        if let Ok(zh) = obj.extract::<ZonalHarmonics>() {
            configs.push(zh.config);
        } else if let Ok(eg) = obj.extract::<Egm2008>() {
            configs.push(eg.config);
        } else if let Ok(drag) = obj.extract::<AtmosphericDrag>() {
            configs.push(drag.config);
        } else if let Ok(srp) = obj.extract::<SolarRadiationPressure>() {
            configs.push(srp.config);
        } else {
            return Err(PyValueError::new_err(
                "perturbation must be one of: ZonalHarmonics, Egm2008, AtmosphericDrag, SolarRadiationPressure",
            ));
        }
    }
    let _ = py;
    Ok(configs)
}
