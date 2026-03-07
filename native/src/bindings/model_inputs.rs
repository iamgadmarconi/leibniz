use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::bindings::common::{extract_params, read_vec1};
use crate::dynamics::perturbations::factory::{
    AtmosphereConfig, DragConfig, ExponentialAtmosphereConfig, Nrlmsis21Config, PerturbationConfig,
};
use crate::dynamics::{self, ModelSpec};
use crate::integrators::{IntegratorConfig, IntegratorMethod};
use crate::jit;
use crate::propagation::{
    DiagnosticsOptions, EventOptions, PropagationRequest, PropagationRequestBuilder, ProviderBundleSpec,
    SampledRotationProviderSpec, SampledVectorProviderSpec, VectorProviderRole,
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

fn make_optional_provider_spec(
    positions: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<SampledVectorProviderSpec>> {
    match (positions, times) {
        (Some(p), Some(t)) => {
            let pv: Vec<f64> = p.as_array().iter().copied().collect();
            let tv: Vec<f64> = t.as_array().iter().copied().collect();
            Ok(Some(SampledVectorProviderSpec {
                positions: Arc::<[f64]>::from(pv),
                times: Arc::<[f64]>::from(tv),
            }))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: positions and times must both be provided or both omitted"
        ))),
    }
}

fn make_optional_rotation_provider_spec(
    matrices: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<SampledRotationProviderSpec>> {
    match (matrices, times) {
        (Some(m), Some(t)) => {
            let mv: Vec<f64> = m.as_array().iter().copied().collect();
            let tv: Vec<f64> = t.as_array().iter().copied().collect();
            Ok(Some(SampledRotationProviderSpec {
                matrices: Arc::<[f64]>::from(mv),
                times: Arc::<[f64]>::from(tv),
            }))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: matrices and times must both be provided or both omitted"
        ))),
    }
}

pub(crate) fn parse_perturbations(pert_list: &Bound<'_, PyList>) -> PyResult<Vec<PerturbationConfig>> {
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
                let atmosphere = extract_string_default(&dict, "atmosphere", "exponential")?;
                let atmosphere = if atmosphere.eq_ignore_ascii_case("nrlmsis2.1")
                    || atmosphere.eq_ignore_ascii_case("nrlmsis21")
                {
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

pub(crate) fn make_integrator_config(
    method: &str,
    order: u8,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
) -> PyResult<IntegratorConfig> {
    Ok(IntegratorConfig {
        method: IntegratorMethod::parse(method)
            .ok_or_else(|| PyValueError::new_err(format!("unknown method: '{method}'")))?,
        order,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
    })
}

fn make_nbody_provider_spec(
    positions: &[f64],
    times: &[f64],
    n_samples: usize,
    n_bodies: usize,
    body_index: Option<usize>,
    role: VectorProviderRole,
) -> PyResult<Option<SampledVectorProviderSpec>> {
    let Some(body_index) = body_index else {
        return Ok(None);
    };
    if body_index >= n_bodies {
        return Err(PyValueError::new_err(format!(
            "{} index out of range",
            role.as_str()
        )));
    }
    let start = body_index * n_samples * 3;
    let end = start + n_samples * 3;
    Ok(Some(SampledVectorProviderSpec {
        positions: Arc::<[f64]>::from(positions[start..end].to_vec()),
        times: Arc::<[f64]>::from(times.to_vec()),
    }))
}

#[allow(clippy::too_many_arguments)]
fn finalize_request(
    builder: PropagationRequestBuilder,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
    diagnostics: DiagnosticsOptions,
) -> PyResult<PropagationRequest> {
    builder
        .with_native_event_config(
            event_type,
            event_component,
            event_value,
            EventOptions {
                direction,
                terminal,
                xtol,
                gtol,
            },
        )?
        .with_diagnostics(diagnostics)
        .build()
        .map_err(PyErr::from)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_native_request<'py>(
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    perturbations: Option<&Bound<'py, PyList>>,
    sun_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    cb_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    cb_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
    diagnostics: DiagnosticsOptions,
) -> PyResult<PropagationRequest> {
    let params_map = extract_params(params)?;
    let model_spec = dynamics::ModelFactory::from_id_and_params(model_id, &params_map)?;
    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    let perturbation_configs = if let Some(pert_list) = perturbations {
        parse_perturbations(pert_list)?
    } else {
        Vec::new()
    };

    let mut providers = ProviderBundleSpec::default();
    if let Some(spec) = make_optional_provider_spec(sun_positions_flat, sun_sample_times, "sun")? {
        providers.insert_vector(VectorProviderRole::Sun, spec);
    }
    if let Some(spec) = make_optional_provider_spec(cb_positions_flat, cb_sample_times, "cb")? {
        providers.insert_vector(VectorProviderRole::CentralBody, spec);
    }
    providers.rotation =
        make_optional_rotation_provider_spec(rot_matrices_flat, rot_sample_times, "rotation")?;

    finalize_request(
        PropagationRequestBuilder::from_model_spec(
            model_spec,
            y0_vec,
            t_vec,
            make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        )
        .with_perturbations(perturbation_configs)
        .with_providers(providers),
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
        diagnostics,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_jit_request<'py>(
    equations: Vec<String>,
    constants: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> PyResult<PropagationRequest> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map)?;
    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_eval", t_eval, true)?;

    finalize_request(
        PropagationRequestBuilder::from_custom_model(
            Box::new(system),
            y0_vec,
            t_vec,
            make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        ),
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
        DiagnosticsOptions::default(),
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_nbody_request<'py>(
    body_mus: PyReadonlyArray1<'py, f64>,
    body_positions_flat: PyReadonlyArray1<'py, f64>,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_bodies: usize,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    method: &str,
    rtol: f64,
    atol: f64,
    max_step: f64,
    min_step: f64,
    max_steps: usize,
    order: u8,
    perturbations: Option<&Bound<'py, PyList>>,
    sun_body_index: Option<usize>,
    central_body_index: Option<usize>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
    diagnostics: DiagnosticsOptions,
) -> PyResult<PropagationRequest> {
    let mus: Vec<f64> = body_mus.as_array().iter().copied().collect();
    let positions: Vec<f64> = body_positions_flat.as_array().iter().copied().collect();
    let sample_times_vec: Vec<f64> = sample_times.as_array().iter().copied().collect();
    if mus.len() != n_bodies {
        return Err(PyValueError::new_err(format!(
            "body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }
    let y0_vec = read_vec1("y0", y0, true)?;
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    let perturbation_configs = if let Some(pert_list) = perturbations {
        parse_perturbations(pert_list)?
    } else {
        Vec::new()
    };
    let n_samples = sample_times_vec.len();
    let model_spec = ModelSpec::from_n_body_inputs(
        mus,
        Arc::<[f64]>::from(positions.clone()),
        Arc::<[f64]>::from(sample_times_vec.clone()),
    )?;

    let mut providers = ProviderBundleSpec::default();
    if let Some(spec) = make_nbody_provider_spec(
        &positions,
        &sample_times_vec,
        n_samples,
        n_bodies,
        sun_body_index,
        VectorProviderRole::Sun,
    )? {
        providers.insert_vector(VectorProviderRole::Sun, spec);
    }
    if let Some(spec) = make_nbody_provider_spec(
        &positions,
        &sample_times_vec,
        n_samples,
        n_bodies,
        central_body_index,
        VectorProviderRole::CentralBody,
    )? {
        providers.insert_vector(VectorProviderRole::CentralBody, spec);
    }
    providers.rotation =
        make_optional_rotation_provider_spec(rot_matrices_flat, rot_sample_times, "rotation")?;

    finalize_request(
        PropagationRequestBuilder::from_model_spec(
            model_spec,
            y0_vec,
            t_vec,
            make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        )
        .with_perturbations(perturbation_configs)
        .with_providers(providers),
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
        diagnostics,
    )
}
