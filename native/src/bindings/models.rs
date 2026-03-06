use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use crate::bindings::common::{
    collect_accel_diagnostics, extract_params, make_native_rhs, pack_result, pack_result_with_diag,
    read_vec1, validate_steps, validate_time_array, validate_tol, PyIntegrateReturn,
    PyIntegrateReturnWithDiag,
};
use crate::dynamics::perturbations::ephemeris::EphemerisProvider;
use crate::dynamics::perturbations::rotation::RotationProvider;
use crate::dynamics::perturbations::{CompositeDynamics, Perturbation};
use crate::dynamics::DynamicsModel;
use crate::{dynamics, integrators, jit};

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
    use crate::dynamics::perturbations::{drag, gravity, gravity_egm2008, srp};

    let mut result: Vec<Box<dyn Perturbation>> = Vec::new();

    for i in 0..pert_list.len() {
        let item = pert_list.get_item(i)?;
        let dict: Bound<'_, PyDict> = item.extract()?;
        let pert_type: String = dict
            .get_item("type")?
            .ok_or_else(|| PyValueError::new_err("perturbation dict missing 'type'"))?
            .extract()?;

        match pert_type.as_str() {
            "zonal_harmonics" => {
                let body_mu = extract_f64(&dict, "body_mu")?;
                let body_radius = extract_f64(&dict, "body_radius")?;
                let j_coeffs = extract_f64_list(&dict, "j_coeffs")?;
                let pole_ra = extract_f64_default(&dict, "pole_ra", 0.0)?;
                let pole_dec = extract_f64_default(&dict, "pole_dec", 90.0)?;
                let field = Box::new(gravity::ZonalFieldModel::new(
                    body_mu,
                    body_radius,
                    j_coeffs,
                ));
                let pole_rotation = Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
                result.push(Box::new(gravity::GravityModelPerturbation::new(
                    field,
                    cb_provider.clone(),
                    Some(pole_rotation),
                    "gravity.zonal",
                )));
            }
            "egm2008" => {
                let body_mu = extract_f64(&dict, "body_mu")?;
                let body_radius = extract_f64(&dict, "body_radius")?;
                let coeff_path = extract_string_default(&dict, "coeff_path", "")?;
                if coeff_path.trim().is_empty() {
                    return Err(PyValueError::new_err(
                        "egm2008 perturbation requires non-empty 'coeff_path'",
                    ));
                }
                let degree = extract_usize(&dict, "degree")?;
                let order = extract_usize_default(&dict, "order", degree)?;
                let field = gravity_egm2008::Egm2008FieldModel::from_file(
                    body_mu,
                    body_radius,
                    &coeff_path,
                    degree,
                    order,
                )
                .map_err(PyValueError::new_err)?;
                let rot = rotation_provider.clone().ok_or_else(|| {
                    PyValueError::new_err(
                        "egm2008 perturbation requires sampled body-fixed rotation matrices",
                    )
                })?;
                result.push(Box::new(gravity::GravityModelPerturbation::new(
                    Box::new(field),
                    cb_provider.clone(),
                    Some(rot),
                    "gravity.egm2008",
                )));
            }
            "drag" => {
                let cd = extract_f64(&dict, "cd")?;
                let area_m2 = extract_f64(&dict, "area_m2")?;
                let mass_kg = extract_f64(&dict, "mass_kg")?;
                let body_radius_km = extract_f64(&dict, "body_radius_km")?;
                let rho0 = extract_f64(&dict, "rho0")?;
                let h0 = extract_f64_default(&dict, "h0", 0.0)?;
                let scale_height = extract_f64(&dict, "scale_height")?;
                let omega = extract_f64_list(&dict, "omega")?;
                if omega.len() != 3 {
                    return Err(PyValueError::new_err("drag 'omega' must have 3 elements"));
                }
                let atmosphere = extract_string_default(&dict, "atmosphere", "exponential")?;
                let omega_vec = [omega[0], omega[1], omega[2]];
                if atmosphere.eq_ignore_ascii_case("nrlmsis2.1")
                    || atmosphere.eq_ignore_ascii_case("nrlmsis21")
                {
                    let f107 = extract_f64_default(&dict, "f107", 150.0)?;
                    let f107a = extract_f64_default(&dict, "f107a", f107)?;
                    let ap = extract_f64_default(&dict, "ap", 4.0)?;
                    let epoch_day = extract_f64_default(&dict, "epoch_day", 1.0)?;
                    let epoch_utsec = extract_f64_default(&dict, "epoch_utsec", 0.0)?;
                    let allow_fallback = extract_bool_default(&dict, "allow_fallback", false)?;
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
                    let weather_sample_times = extract_opt_f64_list(&dict, "weather_sample_times")?;
                    let f107_series = extract_opt_f64_list(&dict, "f107_series")?;
                    let f107a_series = extract_opt_f64_list(&dict, "f107a_series")?;
                    let ap_series_flat = extract_opt_f64_list(&dict, "ap_series_flat")?;
                    result.push(Box::new(drag::DragWithAtmosphereModel::new_nrlmsis21(
                        cd,
                        area_m2,
                        mass_kg,
                        body_radius_km,
                        omega_vec,
                        cb_provider.clone(),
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
                        rho0,
                        h0,
                        scale_height,
                        rotation_provider.clone(),
                    )));
                } else {
                    result.push(Box::new(drag::DragWithAtmosphereModel::new_exponential(
                        cd,
                        area_m2,
                        mass_kg,
                        body_radius_km,
                        rho0,
                        h0,
                        scale_height,
                        omega_vec,
                        cb_provider.clone(),
                        rotation_provider.clone(),
                    )));
                }
            }
            "srp" => {
                let cr = extract_f64(&dict, "cr")?;
                let area_m2 = extract_f64(&dict, "area_m2")?;
                let mass_kg = extract_f64(&dict, "mass_kg")?;
                let shadow_body_radius = extract_f64_default(&dict, "shadow_body_radius", 0.0)?;
                let occulting_body_radius_km =
                    extract_f64_default(&dict, "occulting_body_radius_km", shadow_body_radius)?;
                let sun_radius_km = extract_f64_default(&dict, "sun_radius_km", 695700.0)?;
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
                let sp = sun_provider.clone().ok_or_else(|| {
                    PyValueError::new_err("SRP requires sun ephemeris (sun_positions_flat)")
                })?;
                result.push(Box::new(srp::SolarRadiationPressure::new(
                    cr,
                    area_m2,
                    mass_kg,
                    sp,
                    eclipse_model,
                    sun_radius_km,
                    occulting_body_radius_km,
                    cb_provider.clone(),
                )));
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown perturbation type: '{other}'"
                )));
            }
        }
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
        if pert_list.len() > 0 {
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

    let result = match method {
        "rk4" | "rk6" | "rk8" => {
            let ord: u8 = match method {
                "rk4" => 4,
                "rk6" => 6,
                "rk8" => 8,
                _ => unreachable!(),
            };
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                ord,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "rk45" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::rk45::integrate_rk45(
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
            )?
        }
        "dop853" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::dop853::integrate_dop853(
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
            )?
        }
        "fixed" => {
            if !matches!(order, 4 | 6 | 8) {
                return Err(PyValueError::new_err("order must be 4, 6, or 8"));
            }
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        _ => {
            return Err(PyValueError::new_err(format!("unknown method: '{method}'")));
        }
    };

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

    let result = match method {
        "rk4" | "rk6" | "rk8" => {
            let ord: u8 = match method {
                "rk4" => 4,
                "rk6" => 6,
                "rk8" => 8,
                _ => unreachable!(),
            };
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                ord,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        "rk45" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::rk45::integrate_rk45(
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
            )?
        }
        "dop853" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::dop853::integrate_dop853(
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
            )?
        }
        "fixed" => {
            if !matches!(order, 4 | 6 | 8) {
                return Err(PyValueError::new_err("order must be 4, 6, or 8"));
            }
            integrators::fixed::integrate_fixed(
                &mut rhs_cb,
                &y0_vec,
                &t_vec,
                order,
                None,
                0,
                true,
                1e-12,
                1e-12,
            )?
        }
        _ => {
            return Err(PyValueError::new_err(format!("unknown method: '{method}'")));
        }
    };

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
    let (sun_prov, cb_prov) = if perturbations.as_ref().is_some_and(|l| l.len() > 0) {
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
        if pert_list.len() > 0 {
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

    let result = match method {
        "rk45" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::rk45::integrate_rk45(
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
            )?
        }
        "dop853" => {
            validate_tol(rtol, atol)?;
            validate_steps(max_step, min_step, max_steps)?;
            integrators::dop853::integrate_dop853(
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
            )?
        }
        _ => {
            return Err(PyValueError::new_err(format!(
                "n-body only supports rk45/dop853, got '{method}'"
            )));
        }
    };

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
