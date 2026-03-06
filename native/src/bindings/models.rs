use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::bindings::common::{
    PyIntegrateReturn, PyIntegrateReturnWithDiag, collect_accel_diagnostics, dispatch_integrator,
    extract_params, make_native_rhs, pack_result, pack_result_with_diag, read_vec1,
    validate_time_array,
};
use crate::dynamics::DynamicsModel;
use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::rotation::RotationProvider;
use crate::dynamics::perturbations::{CompositeDynamics, Perturbation};
use crate::{dynamics, jit};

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

fn make_optional_provider(
    positions: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<Arc<EphemerisProvider>>> {
    match (positions, times) {
        (Some(p), Some(t)) => {
            let pv: Vec<f64> = p.as_array().iter().copied().collect();
            let tv: Vec<f64> = t.as_array().iter().copied().collect();
            let prov = EphemerisProvider::new(pv, tv)
                .map_err(|e| PyValueError::new_err(format!("{name}: {e}")))?;
            Ok(Some(Arc::new(prov)))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: positions and times must both be provided or both omitted"
        ))),
    }
}

fn make_optional_rotation_provider(
    matrices: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<Arc<RotationProvider>>> {
    match (matrices, times) {
        (Some(m), Some(t)) => {
            let mv: Vec<f64> = m.as_array().iter().copied().collect();
            let tv: Vec<f64> = t.as_array().iter().copied().collect();
            let provider = RotationProvider::new_sampled(mv, tv)
                .map_err(|e| PyValueError::new_err(format!("{name}: {e}")))?;
            Ok(Some(Arc::new(provider)))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: matrices and times must both be provided or both omitted"
        ))),
    }
}

fn build_perturbations(
    pert_list: &Bound<'_, PyList>,
    sun_provider: Option<Arc<EphemerisProvider>>,
    cb_provider: Option<Arc<EphemerisProvider>>,
    rotation_provider: Option<Arc<RotationProvider>>,
) -> PyResult<Vec<Box<dyn Perturbation>>> {
    use crate::dynamics::perturbations::factory::{
        self, PerturbationConfig, PerturbationProviders,
    };
    use crate::dynamics::perturbations::srp;

    let providers = PerturbationProviders {
        sun: sun_provider,
        central_body: cb_provider,
        rotation: rotation_provider,
    };

    let mut result: Vec<Box<dyn Perturbation>> = Vec::new();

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
                let omega_vec = [omega[0], omega[1], omega[2]];
                let atmosphere = extract_string_default(&dict, "atmosphere", "exponential")?;

                if atmosphere.eq_ignore_ascii_case("nrlmsis2.1")
                    || atmosphere.eq_ignore_ascii_case("nrlmsis21")
                {
                    let f107 = extract_f64_default(&dict, "f107", 150.0)?;
                    let ap_history_vec = extract_opt_f64_list(&dict, "ap_history")?;
                    let ap_history = if let Some(v) = ap_history_vec {
                        if v.len() != 7 {
                            return Err(PyValueError::new_err(
                                "drag 'ap_history' must have 7 elements when provided",
                            ));
                        }
                        Some([v[0], v[1], v[2], v[3], v[4], v[5], v[6]])
                    } else {
                        None
                    };
                    PerturbationConfig::DragNrlmsis21 {
                        cd: extract_f64(&dict, "cd")?,
                        area_m2: extract_f64(&dict, "area_m2")?,
                        mass_kg: extract_f64(&dict, "mass_kg")?,
                        body_radius_km: extract_f64(&dict, "body_radius_km")?,
                        omega: omega_vec,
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
                        fallback_rho0: extract_f64(&dict, "rho0")?,
                        fallback_h0: extract_f64_default(&dict, "h0", 0.0)?,
                        fallback_scale_height: extract_f64(&dict, "scale_height")?,
                    }
                } else {
                    PerturbationConfig::DragExponential {
                        cd: extract_f64(&dict, "cd")?,
                        area_m2: extract_f64(&dict, "area_m2")?,
                        mass_kg: extract_f64(&dict, "mass_kg")?,
                        body_radius_km: extract_f64(&dict, "body_radius_km")?,
                        rho0: extract_f64(&dict, "rho0")?,
                        h0: extract_f64_default(&dict, "h0", 0.0)?,
                        scale_height: extract_f64(&dict, "scale_height")?,
                        omega: omega_vec,
                    }
                }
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

        let pert = factory::build(config, &providers).map_err(PyValueError::new_err)?;
        result.push(pert);
    }

    Ok(result)
}

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = 1_000_000,
    order = 4,
    perturbations = None,
    sun_positions_flat = None,
    sun_sample_times = None,
    cb_positions_flat = None,
    cb_sample_times = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    return_accel_diagnostics = false,
    diag_max_points = 4000,
))]
fn integrate_native<'py>(
    py: Python<'py>,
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
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let params_map = extract_params(params)?;
    let model = dynamics::create_model(model_id, &params_map).map_err(PyValueError::new_err)?;
    let dim = model.dim();

    let y0_vec = read_vec1("y0", y0, true)?;
    if y0_vec.len() != dim {
        return Err(PyValueError::new_err(format!(
            "y0 length ({}) does not match model dimension ({dim})",
            y0_vec.len()
        )));
    }
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let final_model: Box<dyn DynamicsModel> = if let Some(pert_list) = perturbations {
        if !pert_list.is_empty() {
            let sun_prov = make_optional_provider(sun_positions_flat, sun_sample_times, "sun")?;
            let cb_prov = make_optional_provider(cb_positions_flat, cb_sample_times, "cb")?;
            let rot_prov =
                make_optional_rotation_provider(rot_matrices_flat, rot_sample_times, "rotation")?;
            let perts = build_perturbations(pert_list, sun_prov, cb_prov, rot_prov)?;
            Box::new(CompositeDynamics::new(model, perts, None))
        } else {
            model
        }
    } else {
        model
    };

    let mut rhs_cb = make_native_rhs(final_model.as_ref());

    let result = dispatch_integrator(
        method,
        order,
        &mut rhs_cb,
        &y0_vec,
        &t_vec,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        None,
        0,
        true,
        1e-12,
        1e-12,
    )?;

    drop(rhs_cb);
    let accel_diag = if return_accel_diagnostics {
        let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
        let sample_states = result
            .internal_states_flat
            .as_ref()
            .unwrap_or(&result.states_flat);
        Some(collect_accel_diagnostics(
            final_model.as_ref(),
            sample_times,
            sample_states,
            result.dim,
            diag_max_points.max(1),
        ))
    } else {
        None
    };

    pack_result_with_diag(py, result, accel_diag)
}

#[pyfunction]
#[pyo3(signature = (
    equations,
    constants,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = 1_000_000,
    order = 4,
))]
fn integrate_jit<'py>(
    py: Python<'py>,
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
) -> PyResult<PyIntegrateReturn<'py>> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map).map_err(PyValueError::new_err)?;
    system.validate_indices().map_err(PyValueError::new_err)?;

    let dim = system.dim();
    let y0_vec = read_vec1("y0", y0, true)?;
    if y0_vec.len() != dim {
        return Err(PyValueError::new_err(format!(
            "y0 length ({}) does not match number of equations ({dim})",
            y0_vec.len()
        )));
    }
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let model: Box<dyn DynamicsModel> = Box::new(system);
    let mut rhs_cb = make_native_rhs(model.as_ref());

    let result = dispatch_integrator(
        method,
        order,
        &mut rhs_cb,
        &y0_vec,
        &t_vec,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        None,
        0,
        true,
        1e-12,
        1e-12,
    )?;

    pack_result(py, result)
}

#[pyfunction]
#[pyo3(signature = (
    body_mus,
    body_positions_flat,
    sample_times,
    n_bodies,
    y0,
    t_eval,
    method = "dop853",
    rtol = 1e-9,
    atol = 1e-9,
    max_step = 1e300,
    min_step = 1e-12,
    max_steps = 1_000_000,
    order = 4,
    perturbations = None,
    central_body_index = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    return_accel_diagnostics = false,
    diag_max_points = 4000,
))]
fn integrate_nbody<'py>(
    py: Python<'py>,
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
    central_body_index: Option<usize>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PyIntegrateReturnWithDiag<'py>> {
    let mus: Vec<f64> = body_mus.as_array().iter().copied().collect();
    let positions: Vec<f64> = body_positions_flat.as_array().iter().copied().collect();
    let stimes: Vec<f64> = sample_times.as_array().iter().copied().collect();

    if mus.len() != n_bodies {
        return Err(PyValueError::new_err(format!(
            "body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }
    let n_samp = stimes.len();
    let expected_pos_len = n_bodies * n_samp * 3;
    if positions.len() != expected_pos_len {
        return Err(PyValueError::new_err(format!(
            "body_positions_flat length ({}) != n_bodies * n_samples * 3 ({expected_pos_len})",
            positions.len()
        )));
    }
    let (sun_prov, cb_prov) = if perturbations.as_ref().is_some_and(|l| !l.is_empty()) {
        let sun_pos: Vec<f64> = positions[..n_samp * 3].to_vec();
        let sp = Arc::new(
            EphemerisProvider::new(sun_pos, stimes.clone())
                .map_err(|e| PyValueError::new_err(format!("sun ephemeris: {e}")))?,
        );

        let cp = if let Some(cb_idx) = central_body_index {
            if cb_idx >= n_bodies {
                return Err(PyValueError::new_err("central_body_index out of range"));
            }
            let start = cb_idx * n_samp * 3;
            let end = start + n_samp * 3;
            let cb_pos: Vec<f64> = positions[start..end].to_vec();
            Some(Arc::new(
                EphemerisProvider::new(cb_pos, stimes.clone())
                    .map_err(|e| PyValueError::new_err(format!("cb ephemeris: {e}")))?,
            ))
        } else {
            None
        };

        (Some(sp), cp)
    } else {
        (None, None)
    };

    let model =
        dynamics::n_body::NBody::new(mus, positions, stimes).map_err(PyValueError::new_err)?;

    let y0_vec = read_vec1("y0", y0, true)?;
    if y0_vec.len() != 6 {
        return Err(PyValueError::new_err("y0 must have 6 elements for n-body"));
    }
    let t_vec = read_vec1("t_eval", t_eval, true)?;
    validate_time_array(&t_vec, "t_eval")?;

    let final_model: Box<dyn DynamicsModel> = if let Some(pert_list) = perturbations {
        if !pert_list.is_empty() {
            let rot_prov =
                make_optional_rotation_provider(rot_matrices_flat, rot_sample_times, "rotation")?;
            let perts = build_perturbations(pert_list, sun_prov, cb_prov, rot_prov)?;
            Box::new(CompositeDynamics::new(Box::new(model), perts, None))
        } else {
            Box::new(model)
        }
    } else {
        Box::new(model)
    };

    let mut rhs_cb = make_native_rhs(final_model.as_ref());

    let result = dispatch_integrator(
        method,
        order,
        &mut rhs_cb,
        &y0_vec,
        &t_vec,
        rtol,
        atol,
        max_step,
        min_step,
        max_steps,
        None,
        0,
        true,
        1e-12,
        1e-12,
    )?;

    drop(rhs_cb);
    let accel_diag = if return_accel_diagnostics {
        let sample_times = result.internal_times.as_ref().unwrap_or(&result.times);
        let sample_states = result
            .internal_states_flat
            .as_ref()
            .unwrap_or(&result.states_flat);
        Some(collect_accel_diagnostics(
            final_model.as_ref(),
            sample_times,
            sample_states,
            result.dim,
            diag_max_points.max(1),
        ))
    } else {
        None
    };

    pack_result_with_diag(py, result, accel_diag)
}

#[pyfunction]
#[pyo3(signature = ())]
fn list_models<'py>(py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
    let models = dynamics::list_models();
    let list = PyList::empty(py);
    for m in &models {
        let dict = PyDict::new(py);
        dict.set_item("id", m.id)?;
        dict.set_item("name", m.display_name)?;
        dict.set_item("dim", m.dim)?;
        dict.set_item("params", PyList::new(py, m.param_names)?)?;
        dict.set_item("states", PyList::new(py, m.state_names)?)?;
        dict.set_item("description", m.description)?;
        list.append(dict)?;
    }
    Ok(list)
}

#[pyfunction]
#[pyo3(signature = (equations, constants))]
fn validate_equations(equations: Vec<String>, constants: &Bound<'_, PyDict>) -> PyResult<bool> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map).map_err(PyValueError::new_err)?;
    system.validate_indices().map_err(PyValueError::new_err)?;
    Ok(true)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(integrate_native, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_jit, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    m.add_function(wrap_pyfunction!(validate_equations, m)?)?;
    Ok(())
}
