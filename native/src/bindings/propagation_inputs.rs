use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

use crate::bindings::common::extract_params;
use crate::bindings::py_arrays::read_vec1_bounded;
use crate::bindings::perturbation_inputs::parse_perturbations;
use crate::bindings::provider_inputs::{
    build_provider_bundle, make_nbody_provider_spec, make_optional_rotation_provider_spec,
};
use crate::dynamics;
use crate::integrators::{IntegratorConfig, IntegratorMethod};
use crate::jit;
use crate::propagation::{
    DiagnosticsOptions, EventOptions, MAX_NBODY_BODIES, MAX_NBODY_POSITION_SCALARS,
    MAX_NBODY_SAMPLE_POINTS, MAX_T_EVAL_POINTS, NBodyPropagationCommand, NativeEventConfig,
    NativePropagationCommand, ProviderBundleSpec, VectorProviderRole, JitPropagationCommand,
};

const MAX_STATE_VECTOR_LEN: usize = 4096;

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

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_native_command<'py>(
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
    legacy_cb_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    legacy_cb_sample_times: Option<PyReadonlyArray1<'py, f64>>,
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
) -> PyResult<NativePropagationCommand> {
    let params_map = extract_params(params)?;
    let model_spec = dynamics::ModelFactory::from_id_and_params(model_id, &params_map)?;
    let y0_vec = read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, MAX_T_EVAL_POINTS)?;
    let perturbation_configs = perturbations
        .map(parse_perturbations)
        .transpose()?
        .unwrap_or_default();

    if central_body_positions_flat.is_some() && legacy_cb_positions_flat.is_some() {
        return Err(PyValueError::new_err(
            "provide either 'central_body_positions_flat' or legacy 'cb_positions_flat', not both",
        ));
    }
    if central_body_sample_times.is_some() && legacy_cb_sample_times.is_some() {
        return Err(PyValueError::new_err(
            "provide either 'central_body_sample_times' or legacy 'cb_sample_times', not both",
        ));
    }

    let providers = build_provider_bundle(
        sun_positions_flat,
        sun_sample_times,
        central_body_positions_flat.or(legacy_cb_positions_flat),
        central_body_sample_times.or(legacy_cb_sample_times),
        rot_matrices_flat,
        rot_sample_times,
    )?;

    Ok(NativePropagationCommand {
        model_spec,
        y0: y0_vec,
        t_eval: t_vec,
        integrator: make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        perturbations: perturbation_configs,
        providers,
        event: NativeEventConfig::from_parts(
            event_type,
            event_component,
            event_value,
            EventOptions {
                direction,
                terminal,
                xtol,
                gtol,
            },
        ),
        diagnostics,
    })
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_jit_command<'py>(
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
) -> PyResult<JitPropagationCommand> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map)?;
    let y0_vec = read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, MAX_T_EVAL_POINTS)?;

    Ok(JitPropagationCommand {
        model: Box::new(system),
        y0: y0_vec,
        t_eval: t_vec,
        integrator: make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        event: NativeEventConfig::from_parts(
            event_type,
            event_component,
            event_value,
            EventOptions {
                direction,
                terminal,
                xtol,
                gtol,
            },
        ),
    })
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn parse_nbody_command<'py>(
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
) -> PyResult<NBodyPropagationCommand> {
    let mus = read_vec1_bounded("body_mus", body_mus, true, MAX_NBODY_BODIES)?;
    let positions = read_vec1_bounded(
        "body_positions_flat",
        body_positions_flat,
        true,
        MAX_NBODY_POSITION_SCALARS,
    )?;
    let sample_times_vec = read_vec1_bounded(
        "sample_times",
        sample_times,
        true,
        MAX_NBODY_SAMPLE_POINTS,
    )?;
    if mus.len() != n_bodies {
        return Err(PyValueError::new_err(format!(
            "body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }
    let y0_vec = read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?;
    let t_vec = read_vec1_bounded("t_eval", t_eval, true, MAX_T_EVAL_POINTS)?;
    let perturbation_configs = perturbations
        .map(parse_perturbations)
        .transpose()?
        .unwrap_or_default();
    let n_samples = sample_times_vec.len();
    let positions_arc = Arc::<[f64]>::from(positions);
    let sample_times_arc = Arc::<[f64]>::from(sample_times_vec);

    let mut providers = ProviderBundleSpec::default();
    if let Some(spec) = make_nbody_provider_spec(
        positions_arc.clone(),
        sample_times_arc.clone(),
        n_samples,
        n_bodies,
        sun_body_index,
        VectorProviderRole::Sun,
    )? {
        providers.insert_vector(VectorProviderRole::Sun, spec);
    }
    if let Some(spec) = make_nbody_provider_spec(
        positions_arc.clone(),
        sample_times_arc.clone(),
        n_samples,
        n_bodies,
        central_body_index,
        VectorProviderRole::CentralBody,
    )? {
        providers.insert_vector(VectorProviderRole::CentralBody, spec);
    }
    providers.rotation =
        make_optional_rotation_provider_spec(rot_matrices_flat, rot_sample_times, "rotation")?;

    Ok(NBodyPropagationCommand {
        mus,
        positions: positions_arc,
        sample_times: sample_times_arc,
        y0: y0_vec,
        t_eval: t_vec,
        integrator: make_integrator_config(method, order, rtol, atol, max_step, min_step, max_steps)?,
        perturbations: perturbation_configs,
        providers,
        event: NativeEventConfig::from_parts(
            event_type,
            event_component,
            event_value,
            EventOptions {
                direction,
                terminal,
                xtol,
                gtol,
            },
        ),
        diagnostics,
    })
}
