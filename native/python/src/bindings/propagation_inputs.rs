use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::bindings::common::{extract_params, to_py_err};
use crate::bindings::perturbation_inputs::parse_perturbations;
use crate::bindings::provider_inputs::{
    build_nbody_provider_bundle, build_provider_bundle, build_provider_bundle_from_spice,
};
use crate::bindings::py_arrays::read_vec1_bounded;
use native_core::dynamics;
use native_core::integrators::IntegratorConfig;
use native_core::jit;
use native_core::dynamics::providers::ProviderBundleSpec;
use native_core::propagation::{
    DiagnosticsOptions, EventOptions, MAX_NBODY_BODIES, MAX_NBODY_POSITION_SCALARS,
    MAX_NBODY_SAMPLE_POINTS, MAX_T_EVAL_POINTS, NativeEventConfig, PropagationRequest,
};

const MAX_STATE_VECTOR_LEN: usize = 4096;

fn read_state_and_times<'py>(
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
) -> PyResult<(Vec<f64>, Vec<f64>)> {
    Ok((
        read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?,
        read_vec1_bounded("t_eval", t_eval, true, MAX_T_EVAL_POINTS)?,
    ))
}

fn parse_optional_perturbations(
    perturbations: Option<&Bound<'_, PyList>>,
) -> PyResult<Vec<native_core::dynamics::perturbations::PerturbationConfig>> {
    perturbations
        .map(parse_perturbations)
        .transpose()
        .map(|result| result.unwrap_or_default())
}

fn make_native_event_config(
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> NativeEventConfig {
    NativeEventConfig::from_parts(
        event_type,
        event_component,
        event_value,
        EventOptions {
            direction,
            terminal,
            xtol,
            gtol,
        },
    )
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
    IntegratorConfig::from_method_str(method, order, rtol, atol, max_step, min_step, max_steps)
        .map_err(to_py_err)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_native_request<'py>(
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
    central_body_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    central_body_sample_times: Option<PyReadonlyArray1<'py, f64>>,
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
    central_body_spice_id: Option<&str>,
    epoch: Option<f64>,
) -> PyResult<PropagationRequest> {
    let params_map = extract_params(params)?;
    let model_spec = dynamics::parse_model_spec(model_id, &params_map).map_err(to_py_err)?;
    let (y0_vec, t_vec) = read_state_and_times(y0, t_eval)?;
    let perturbation_configs = parse_optional_perturbations(perturbations)?;

    // If explicit provider arrays are given, use them.
    // Otherwise, if a central body SPICE ID is provided and perturbations
    // are active, auto-build providers from SPICE.
    let has_explicit = sun_positions_flat.is_some() || central_body_positions_flat.is_some();
    let providers = if has_explicit {
        build_provider_bundle(
            sun_positions_flat,
            sun_sample_times,
            central_body_positions_flat,
            central_body_sample_times,
            rot_matrices_flat,
            rot_sample_times,
        )?
    } else if let (Some(cb_id), Some(et)) = (central_body_spice_id, epoch) {
        if !perturbation_configs.is_empty() && !t_vec.is_empty() {
            build_provider_bundle_from_spice(cb_id, et, t_vec[0], *t_vec.last().unwrap())?
        } else {
            ProviderBundleSpec::default()
        }
    } else {
        ProviderBundleSpec::default()
    };

    PropagationRequest::from_model_spec_unvalidated(
        model_spec,
        y0_vec,
        t_vec,
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        perturbation_configs,
        providers,
        make_native_event_config(
            event_type,
            event_component,
            event_value,
            direction,
            terminal,
            xtol,
            gtol,
        ),
        diagnostics,
    )
    .map_err(to_py_err)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_jit_request<'py>(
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
    let system = jit::JitSystem::compile(&expr_refs, &const_map).map_err(to_py_err)?;
    let (y0_vec, t_vec) = read_state_and_times(y0, t_eval)?;

    PropagationRequest::from_custom_model_unvalidated(
        Box::new(system),
        y0_vec,
        t_vec,
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        make_native_event_config(
            event_type,
            event_component,
            event_value,
            direction,
            terminal,
            xtol,
            gtol,
        ),
    )
    .map_err(to_py_err)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_nbody_request<'py>(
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
    let mus = read_vec1_bounded("body_mus", body_mus, true, MAX_NBODY_BODIES)?;
    let positions = read_vec1_bounded(
        "body_positions_flat",
        body_positions_flat,
        true,
        MAX_NBODY_POSITION_SCALARS,
    )?;
    let sample_times_vec =
        read_vec1_bounded("sample_times", sample_times, true, MAX_NBODY_SAMPLE_POINTS)?;
    if mus.len() != n_bodies {
        return Err(PyValueError::new_err(format!(
            "body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }
    let (y0_vec, t_vec) = read_state_and_times(y0, t_eval)?;
    let perturbation_configs = parse_optional_perturbations(perturbations)?;
    let n_samples = sample_times_vec.len();
    let positions_arc = Arc::<[f64]>::from(positions);
    let sample_times_arc = Arc::<[f64]>::from(sample_times_vec);

    let providers = build_nbody_provider_bundle(
        positions_arc.clone(),
        sample_times_arc.clone(),
        n_samples,
        n_bodies,
        sun_body_index,
        central_body_index,
        rot_matrices_flat,
        rot_sample_times,
    )?;

    PropagationRequest::from_nbody_inputs_unvalidated(
        mus,
        positions_arc,
        sample_times_arc,
        y0_vec,
        t_vec,
        make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        perturbation_configs,
        providers,
        make_native_event_config(
            event_type,
            event_component,
            event_value,
            direction,
            terminal,
            xtol,
            gtol,
        ),
        diagnostics,
    )
    .map_err(to_py_err)
}
