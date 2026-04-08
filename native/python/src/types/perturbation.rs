use std::{path::PathBuf, sync::Arc};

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
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::types::context::PyContext;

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
    /// Construct from a body name by looking up physical data in the global registry.
    ///
    /// `degree` controls how many J-coefficients are used (2 → J2 only;
    /// 3 → J2+J3; 4 → J2+J3+J4).  Minimum degree is 2; maximum is 4
    /// (the registry only stores J2/J3/J4).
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
        let j_coeffs = all_j[..n].to_vec();
        Ok(Self::new(
            body.mu_km3_s2,
            body.radius_km,
            j_coeffs,
            body.physical.pole_ra_deg,
            body.physical.pole_dec_deg,
        ))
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

    /// Construct from a body name, resolving physical data from the registry
    /// and the coefficient file from `$LEIBNIZ_DATA/gravity/`.
    ///
    /// Pass `coeff_path` to override automatic file resolution.
    #[staticmethod]
    #[pyo3(signature = (body_name, degree, ctx, order=None, coeff_path=None))]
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
        let resolved_path = match coeff_path {
            Some(p) => p,
            None => resolve_egm_coeff_path(body_name)?,
        };
        Ok(Self::new(
            body.mu_km3_s2,
            body.radius_km,
            resolved_path,
            degree,
            order,
        ))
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

    /// Construct from a body name by looking up physical data in the global registry.
    ///
    /// Resolves body radius, pole orientation, rotation rate, and default atmosphere
    /// parameters. All optional atmosphere/weather arguments are forwarded to the
    /// standard constructor with the same defaults.
    #[staticmethod]
    #[pyo3(signature = (
        body_name, cd, area_m2, mass_kg, ctx,
        atmosphere="exponential",
        rho0=None, h0=None, scale_height=None,
        f107=150.0, f107a=None, ap=4.0, ap_history=None,
        epoch_day=1.0, epoch_utsec=0.0,
        weather_sample_times=None, f107_series=None, f107a_series=None,
        ap_series_flat=None, allow_fallback=false,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn for_body(
        body_name: &str,
        cd: f64,
        area_m2: f64,
        mass_kg: f64,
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
            cd,
            area_m2,
            mass_kg,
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
    /// Construct from a body name by looking up the occulting body radius and sun radius.
    #[staticmethod]
    #[pyo3(signature = (body_name, cr, area_m2, mass_kg, ctx, eclipse_model="conical"))]
    fn for_body(
        body_name: &str,
        cr: f64,
        area_m2: f64,
        mass_kg: f64,
        ctx: &PyContext,
        eclipse_model: &str,
    ) -> PyResult<Self> {
        let registry = ctx.inner.bodies();
        let body = registry.get(body_name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "Unknown body '{body_name}'. Check body name or use manual constructor."
            ))
        })?;
        let sun_radius = registry.get("sun").map(|s| s.radius_km).unwrap_or(695700.0);
        Self::new(
            cr,
            area_m2,
            mass_kg,
            body.radius_km,
            eclipse_model,
            sun_radius,
        )
    }

    fn __repr__(&self) -> String {
        "SolarRadiationPressure(...)".to_string()
    }
}

/// Body → default EGM coefficient file, relative to `$LEIBNIZ_DATA/gravity/`.
const EGM_COEFF_FILES: &[(&str, &str)] = &[(
    "earth",
    "EGM2008_Spherical_Harmonics/EGM2008_to2190_TideFree",
)];

fn resolve_egm_coeff_path(body_name: &str) -> PyResult<String> {
    let key = body_name.to_ascii_lowercase();
    let rel = EGM_COEFF_FILES
        .iter()
        .find(|(k, _)| *k == key)
        .map(|(_, v)| *v)
        .ok_or_else(|| {
            PyValueError::new_err(format!(
                "No default EGM coefficient file for body '{body_name}'. \
                 Pass coeff_path explicitly."
            ))
        })?;
    let data_dir = std::env::var("LEIBNIZ_DATA").map_err(|_| {
        PyValueError::new_err(
            "LEIBNIZ_DATA environment variable not set. \
             Set it or pass coeff_path explicitly.",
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

/// Build perturbation configs from the Scenario perturbations dict.
///
/// Accepts the raw `dict[str, dict[str, Any]]` from Python's `Scenario.perturbations`
/// and resolves each perturbation from the body registry, exactly as the old Python
/// `_build_perturbations` did but without crossing the FFI boundary per perturbation.
pub fn build_perturbations_from_dict(
    perturbations: &Bound<'_, PyDict>,
    cd: f64,
    area_m2: f64,
    mass_kg: f64,
    cr: f64,
    ctx: &PyContext,
) -> PyResult<Vec<PerturbationConfig>> {
    let mut configs = Vec::new();

    for (key, value) in perturbations.iter() {
        let body_name: String = key.extract()?;
        let body_config: &Bound<'_, PyDict> = value.cast()?;

        if let Some(gravity) = body_config.get_item("gravity")? {
            let g: &Bound<'_, PyDict> = gravity.cast()?;
            let degree: usize = extract_required(g, "degree")?;
            let model: String = extract_or_default(g, "model", "zonal".to_owned())?;

            if model == "egm2008" {
                let order: Option<usize> = extract_optional(g, "order")?;
                let coeff_path: Option<String> = extract_optional(g, "coeff_path")?;
                configs
                    .push(Egm2008::for_body(&body_name, degree, ctx, order, coeff_path)?.config);
            } else {
                configs.push(ZonalHarmonics::for_body(&body_name, degree, ctx)?.config);
            }
        }

        if let Some(drag) = body_config.get_item("drag")? {
            let d: &Bound<'_, PyDict> = drag.cast()?;
            let atmosphere: String = extract_or_default(d, "atmosphere", "exponential".to_owned())?;
            let f107: f64 = extract_or_default(d, "f107", 150.0)?;
            let f107a: Option<f64> = extract_optional(d, "f107a")?;
            let ap: f64 = extract_or_default(d, "ap", 4.0)?;
            let ap_history: Option<Vec<f64>> = extract_optional(d, "ap_history")?;
            let weather_sample_times: Option<Vec<f64>> =
                extract_optional(d, "weather_sample_times")?;
            let f107_series: Option<Vec<f64>> = extract_optional(d, "f107_series")?;
            let f107a_series: Option<Vec<f64>> = extract_optional(d, "f107a_series")?;
            let ap_series_flat: Option<Vec<f64>> = extract_optional(d, "ap_series_flat")?;

            configs.push(
                AtmosphericDrag::for_body(
                    &body_name,
                    cd,
                    area_m2,
                    mass_kg,
                    ctx,
                    &atmosphere,
                    None,
                    None,
                    None,
                    f107,
                    f107a,
                    ap,
                    ap_history,
                    1.0,
                    0.0,
                    weather_sample_times,
                    f107_series,
                    f107a_series,
                    ap_series_flat,
                    false,
                )?
                .config,
            );
        }

        if let Some(srp) = body_config.get_item("srp")? {
            let s: &Bound<'_, PyDict> = srp.cast()?;
            let eclipse: String = extract_or_default(s, "eclipse", "cylindrical".to_owned())?;
            configs.push(
                SolarRadiationPressure::for_body(&body_name, cr, area_m2, mass_kg, ctx, &eclipse)?
                    .config,
            );
        }
    }

    Ok(configs)
}

/// Extract a required value from a Python dict.
fn extract_required<'py, T: for<'a> FromPyObject<'a, 'py, Error = PyErr>>(
    dict: &Bound<'py, PyDict>,
    key: &str,
) -> PyResult<T> {
    let item = dict
        .get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("missing required key '{key}'")))?;
    item.extract()
}

/// Extract an optional value from a Python dict (returns None if absent or None).
fn extract_optional<'py, T: for<'a> FromPyObject<'a, 'py, Error = PyErr>>(
    dict: &Bound<'py, PyDict>,
    key: &str,
) -> PyResult<Option<T>> {
    match dict.get_item(key)? {
        Some(v) if !v.is_none() => Ok(Some(v.extract()?)),
        _ => Ok(None),
    }
}

/// Extract a value with a default fallback.
fn extract_or_default<'py, T: for<'a> FromPyObject<'a, 'py, Error = PyErr>>(
    dict: &Bound<'py, PyDict>,
    key: &str,
    default: T,
) -> PyResult<T> {
    match dict.get_item(key)? {
        Some(v) if !v.is_none() => Ok(v.extract()?),
        _ => Ok(default),
    }
}
