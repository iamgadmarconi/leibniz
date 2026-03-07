use std::sync::Arc;

use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::bindings::py_arrays::validate_finite_slice;
use crate::bindings::py_errors::to_py_err;
use native_core::atmosphere::{
    AtmosphereConfig, ExponentialAtmosphereConfig, WEATHER_AP_STRIDE, normalize_atmosphere_name,
};
use native_core::dynamics::perturbations::{DragConfig, PerturbationConfig, PerturbationKind};
use native_core::dynamics::providers::MAX_PROVIDER_SAMPLE_POINTS;

type PerturbationParseFn = fn(&Bound<'_, PyDict>) -> PyResult<PerturbationConfig>;

struct PerturbationInputDescriptor {
    kind: PerturbationKind,
    parse: PerturbationParseFn,
}

const PERTURBATION_INPUT_DESCRIPTORS: [PerturbationInputDescriptor; 4] = [
    PerturbationInputDescriptor {
        kind: PerturbationKind::ZonalHarmonics,
        parse: parse_zonal_harmonics,
    },
    PerturbationInputDescriptor {
        kind: PerturbationKind::Egm2008,
        parse: parse_egm2008,
    },
    PerturbationInputDescriptor {
        kind: PerturbationKind::Drag,
        parse: parse_drag,
    },
    PerturbationInputDescriptor {
        kind: PerturbationKind::Srp,
        parse: parse_srp,
    },
];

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
    let values = dict
        .get_item(key)?
        .ok_or_else(|| PyValueError::new_err(format!("perturbation missing key '{key}'")))?
        .extract::<Vec<f64>>()?;
    validate_finite_slice(key, &values)?;
    Ok(values)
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
        Some(v) => {
            let values = v.extract::<Vec<f64>>()?;
            validate_finite_slice(key, &values)?;
            Ok(Some(values))
        }
        None => Ok(None),
    }
}

fn parse_zonal_harmonics(dict: &Bound<'_, PyDict>) -> PyResult<PerturbationConfig> {
    Ok(PerturbationConfig::ZonalHarmonics {
        body_mu: extract_f64(dict, "body_mu")?,
        body_radius: extract_f64(dict, "body_radius")?,
        j_coeffs: extract_f64_list(dict, "j_coeffs")?,
        pole_ra: extract_f64_default(dict, "pole_ra", 0.0)?,
        pole_dec: extract_f64_default(dict, "pole_dec", 90.0)?,
    })
}

fn parse_egm2008(dict: &Bound<'_, PyDict>) -> PyResult<PerturbationConfig> {
    Ok(PerturbationConfig::Egm2008 {
        body_mu: extract_f64(dict, "body_mu")?,
        body_radius: extract_f64(dict, "body_radius")?,
        coeff_path: extract_string_default(dict, "coeff_path", "")?,
        degree: extract_usize(dict, "degree")?,
        order: extract_usize_default(dict, "order", extract_usize(dict, "degree")?)?,
    })
}

fn parse_drag_atmosphere(dict: &Bound<'_, PyDict>) -> PyResult<AtmosphereConfig> {
    let atmosphere =
        normalize_atmosphere_name(&extract_string_default(dict, "atmosphere", "exponential")?);
    if atmosphere == "nrlmsis21" {
        let f107 = extract_f64_default(dict, "f107", 150.0)?;
        let ap_history_vec = extract_opt_f64_list(dict, "ap_history")?;
        let ap_history = if let Some(values) = ap_history_vec {
            if values.len() != WEATHER_AP_STRIDE {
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
        let weather_sample_times = extract_opt_f64_list(dict, "weather_sample_times")?;
        let f107_series = extract_opt_f64_list(dict, "f107_series")?;
        let f107a_series = extract_opt_f64_list(dict, "f107a_series")?;
        let ap_series_flat = extract_opt_f64_list(dict, "ap_series_flat")?;
        AtmosphereConfig::nrlmsis21_from_inputs(
            f107,
            extract_f64_default(dict, "f107a", f107)?,
            extract_f64_default(dict, "ap", 4.0)?,
            ap_history,
            extract_f64_default(dict, "epoch_day", 1.0)?,
            extract_f64_default(dict, "epoch_utsec", 0.0)?,
            weather_sample_times.map(Arc::<[f64]>::from),
            f107_series.map(Arc::<[f64]>::from),
            f107a_series.map(Arc::<[f64]>::from),
            ap_series_flat.map(Arc::<[f64]>::from),
            extract_bool_default(dict, "allow_fallback", false)?,
            ExponentialAtmosphereConfig {
                rho0: extract_f64(dict, "rho0")?,
                h0: extract_f64_default(dict, "h0", 0.0)?,
                scale_height: extract_f64(dict, "scale_height")?,
            },
            MAX_PROVIDER_SAMPLE_POINTS,
        )
        .map_err(to_py_err)
    } else {
        Ok(AtmosphereConfig::exponential(
            extract_f64(dict, "rho0")?,
            extract_f64_default(dict, "h0", 0.0)?,
            extract_f64(dict, "scale_height")?,
        ))
    }
}

fn parse_drag(dict: &Bound<'_, PyDict>) -> PyResult<PerturbationConfig> {
    let omega = extract_f64_list(dict, "omega")?;
    if omega.len() != 3 {
        return Err(PyValueError::new_err("drag 'omega' must have 3 elements"));
    }
    let drag = DragConfig {
        cd: extract_f64(dict, "cd")?,
        area_m2: extract_f64(dict, "area_m2")?,
        mass_kg: extract_f64(dict, "mass_kg")?,
        body_radius_km: extract_f64(dict, "body_radius_km")?,
        omega: [omega[0], omega[1], omega[2]],
    };
    Ok(PerturbationConfig::Drag {
        drag,
        atmosphere: parse_drag_atmosphere(dict)?,
    })
}

fn parse_srp(dict: &Bound<'_, PyDict>) -> PyResult<PerturbationConfig> {
    let legacy_shadow_body_radius = extract_f64_default(dict, "shadow_body_radius", 0.0)?;
    let eclipse_model_name = extract_string_default(dict, "eclipse_model", "conical")?;
    let eclipse_model =
        native_core::dynamics::perturbations::srp::EclipseModel::parse(&eclipse_model_name)
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "srp 'eclipse_model' must be one of {}, got '{}'",
                    native_core::dynamics::perturbations::srp::EclipseModel::supported_ids()
                        .join("|"),
                    eclipse_model_name
                ))
            })?;
    Ok(PerturbationConfig::Srp {
        cr: extract_f64(dict, "cr")?,
        area_m2: extract_f64(dict, "area_m2")?,
        mass_kg: extract_f64(dict, "mass_kg")?,
        occulting_body_radius_km: extract_f64_default(
            dict,
            "occulting_body_radius_km",
            legacy_shadow_body_radius,
        )?,
        sun_radius_km: extract_f64_default(dict, "sun_radius_km", 695700.0)?,
        eclipse_model,
    })
}

fn descriptor(kind: PerturbationKind) -> &'static PerturbationInputDescriptor {
    PERTURBATION_INPUT_DESCRIPTORS
        .iter()
        .find(|descriptor| descriptor.kind == kind)
        .expect("python perturbation parser descriptor must exist for every kind")
}

pub(crate) fn parse_perturbations(
    pert_list: &Bound<'_, PyList>,
) -> PyResult<Vec<PerturbationConfig>> {
    let mut result = Vec::new();
    for i in 0..pert_list.len() {
        let item = pert_list.get_item(i)?;
        let dict: Bound<'_, PyDict> = item.extract()?;
        let pert_type: String = dict
            .get_item("type")?
            .ok_or_else(|| PyValueError::new_err("perturbation dict missing 'type'"))?
            .extract()?;

        let kind = PerturbationKind::parse(&pert_type).ok_or_else(|| {
            PyValueError::new_err(format!(
                "unknown perturbation type: '{}'; expected {}",
                pert_type,
                PerturbationKind::supported_ids().join("|")
            ))
        })?;
        let config = (descriptor(kind).parse)(&dict)?;
        result.push(config);
    }
    Ok(result)
}
