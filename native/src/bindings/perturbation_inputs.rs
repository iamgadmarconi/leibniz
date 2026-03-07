use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::dynamics::perturbations::factory::{
    AtmosphereConfig, DragConfig, ExponentialAtmosphereConfig, Nrlmsis21Config, PerturbationConfig,
};

fn extract_f64(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<f64> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<f64>()
}

fn extract_f64_default(dict: &Bound<'_, PyDict>, key: &str, default: f64) -> PyResult<f64> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<f64>(),
        None => Ok(default),
    }
}

fn extract_f64_list(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Vec<f64>> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<Vec<f64>>()
}

fn extract_string_default(dict: &Bound<'_, PyDict>, key: &str, default: &str) -> PyResult<String> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<String>(),
        None => Ok(default.to_string()),
    }
}

fn extract_usize(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<usize> {
    dict.get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<usize>()
}

fn extract_usize_default(dict: &Bound<'_, PyDict>, key: &str, default: usize) -> PyResult<usize> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<usize>(),
        None => Ok(default),
    }
}

fn extract_bool_default(dict: &Bound<'_, PyDict>, key: &str, default: bool) -> PyResult<bool> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<bool>(),
        None => Ok(default),
    }
}

fn extract_opt_f64_list(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<Vec<f64>>> {
    match dict.get_item(key)? {
        Some(v) => v.extract::<Vec<f64>>().map(Some),
        None => Ok(None),
    }
}

fn normalize_atmosphere_name(name: &str) -> String {
    let normalized = name.trim().to_ascii_lowercase();
    if normalized == "nrlmsis2.1" {
        "nrlmsis21".to_string()
    } else {
        normalized
    }
}

pub(crate) fn parse_perturbations(
    pert_list: &Bound<'_, PyList>,
) -> PyResult<Vec<PerturbationConfig>> {
    use crate::dynamics::perturbations::srp;

    let mut result = Vec::new();
    for i in 0..pert_list.len() {
        let item = pert_list.get_item(i)?;
        let dict: Bound<'_, PyDict> = item.extract()?;
        let pert_type: String = dict
            .get_item("type")?
            .ok_or_else(|| PyValueError::new_err("perturbation dict missing 'type'"))?
            .extract()?;

        let config = match pert_type.as_str() {
            "zonal_harmonics" => PerturbationConfig::ZonalHarmonics {
                body_mu: extract_f64(&dict, "body_mu")?,
                body_radius: extract_f64(&dict, "body_radius")?,
                j_coeffs: extract_f64_list(&dict, "j_coeffs")?,
                pole_ra: extract_f64_default(&dict, "pole_ra", 0.0)?,
                pole_dec: extract_f64_default(&dict, "pole_dec", 90.0)?,
            },
            "egm2008" => PerturbationConfig::Egm2008 {
                body_mu: extract_f64(&dict, "body_mu")?,
                body_radius: extract_f64(&dict, "body_radius")?,
                coeff_path: extract_string_default(&dict, "coeff_path", "")?,
                degree: extract_usize(&dict, "degree")?,
                order: extract_usize_default(&dict, "order", extract_usize(&dict, "degree")?)?,
            },
            "drag" => {
                let omega = extract_f64_list(&dict, "omega")?;
                if omega.len() != 3 {
                    return Err(PyValueError::new_err("drag 'omega' must have 3 elements"));
                }
                let drag = DragConfig {
                    cd: extract_f64(&dict, "cd")?,
                    area_m2: extract_f64(&dict, "area_m2")?,
                    mass_kg: extract_f64(&dict, "mass_kg")?,
                    body_radius_km: extract_f64(&dict, "body_radius_km")?,
                    omega: [omega[0], omega[1], omega[2]],
                };
                let atmosphere = normalize_atmosphere_name(&extract_string_default(
                    &dict,
                    "atmosphere",
                    "exponential",
                )?);
                let atmosphere = if atmosphere == "nrlmsis21" {
                    let f107 = extract_f64_default(&dict, "f107", 150.0)?;
                    let ap_history_vec = extract_opt_f64_list(&dict, "ap_history")?;
                    let ap_history = if let Some(values) = ap_history_vec {
                        if values.len() != 7 {
                            return Err(PyValueError::new_err(
                                "drag 'ap_history' must have 7 elements when provided",
                            ));
                        }
                        Some([
                            values[0], values[1], values[2], values[3], values[4], values[5], values[6],
                        ])
                    } else {
                        None
                    };
                    AtmosphereConfig::Nrlmsis21(Nrlmsis21Config {
                        f107,
                        f107a: extract_f64_default(&dict, "f107a", f107)?,
                        ap: extract_f64_default(&dict, "ap", 4.0)?,
                        ap_history,
                        epoch_day: extract_f64_default(&dict, "epoch_day", 1.0)?,
                        epoch_utsec: extract_f64_default(&dict, "epoch_utsec", 0.0)?,
                        weather_sample_times: extract_opt_f64_list(&dict, "weather_sample_times")?,
                        f107_series: extract_opt_f64_list(&dict, "f107_series")?,
                        f107a_series: extract_opt_f64_list(&dict, "f107a_series")?,
                        ap_series_flat: extract_opt_f64_list(&dict, "ap_series_flat")?,
                        allow_fallback: extract_bool_default(&dict, "allow_fallback", false)?,
                        fallback: ExponentialAtmosphereConfig {
                            rho0: extract_f64(&dict, "rho0")?,
                            h0: extract_f64_default(&dict, "h0", 0.0)?,
                            scale_height: extract_f64(&dict, "scale_height")?,
                        },
                    })
                } else {
                    AtmosphereConfig::Exponential(ExponentialAtmosphereConfig {
                        rho0: extract_f64(&dict, "rho0")?,
                        h0: extract_f64_default(&dict, "h0", 0.0)?,
                        scale_height: extract_f64(&dict, "scale_height")?,
                    })
                };
                PerturbationConfig::Drag { drag, atmosphere }
            }
            "srp" => {
                let shadow_body_radius = extract_f64_default(&dict, "shadow_body_radius", 0.0)?;
                let eclipse_model = match extract_string_default(&dict, "eclipse_model", "conical")?
                    .to_ascii_lowercase()
                    .as_str()
                {
                    "conical" => srp::EclipseModel::Conical,
                    "cylindrical" => srp::EclipseModel::Cylindrical,
                    other => {
                        return Err(PyValueError::new_err(format!(
                            "srp 'eclipse_model' must be 'conical' or 'cylindrical', got '{other}'"
                        )));
                    }
                };
                PerturbationConfig::Srp {
                    cr: extract_f64(&dict, "cr")?,
                    area_m2: extract_f64(&dict, "area_m2")?,
                    mass_kg: extract_f64(&dict, "mass_kg")?,
                    occulting_body_radius_km: extract_f64_default(
                        &dict,
                        "occulting_body_radius_km",
                        shadow_body_radius,
                    )?,
                    sun_radius_km: extract_f64_default(&dict, "sun_radius_km", 695700.0)?,
                    eclipse_model,
                }
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown perturbation type: '{other}'"
                )));
            }
        };
        result.push(config);
    }
    Ok(result)
}
