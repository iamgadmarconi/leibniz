use std::sync::Arc;

use native_core::{
    context::Context,
    dynamics,
    dynamics::providers::{ProviderBundleSpec, ResolvedEnvironment},
    integrators::IntegratorConfig,
    jit,
    maneuvers::{
        event_conditions::EventContext,
        sequence::{propagate_with_maneuvers, propagate_with_maneuvers_ctx},
        types::{
            BurnFrame, BurnTrigger, CrossingDirection, EventCondition, EventTrigger,
            ImpulsiveBurnSpec,
        },
    },
    numerics::interpolation::resample_matrix,
    propagation::{
        BatchItemResult, BatchPropagationService, DiagnosticsOptions, EventOptions, NBodyInputs,
        NativeEventConfig, PropagationParams, PropagationRequest, PropagationService,
    },
};
use numpy::{PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::{
    bindings::{
        common::{extract_params, to_py_err},
        provider_inputs::{
            build_nbody_provider_bundle, build_provider_bundle as build_explicit_provider_bundle,
            build_provider_bundle_from_spice,
        },
        py_arrays::{flat_to_pyarray2, read_vec1_bounded},
    },
    types::{
        context::PyContext,
        integrator::Integrator,
        perturbation::extract_perturbation_configs,
        result::{
            BatchPropagationResult, ManeuverResult, ModelInfo, PropagationResult,
            TrajectoryQuantities,
        },
    },
};

const DEFAULT_MAX_STEPS: usize = native_core::propagation::MAX_INTEGRATOR_STEPS;
const DEFAULT_DIAG_MAX_POINTS: usize = native_core::propagation::DEFAULT_ACCEL_DIAGNOSTIC_POINTS;
const MAX_STATE_VECTOR_LEN: usize = 4096;

// ---------------------------------------------------------------------------
// Internal parameter structs -- group related Python kwargs for cleaner
// threading through the function body. NOT exposed to Python.
// ---------------------------------------------------------------------------

/// Ephemeris provider arrays passed from Python for single-body propagation.
struct ProviderArrays<'py> {
    sun_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    central_body_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    central_body_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
}

/// SPICE fallback parameters (used when explicit arrays are not provided).
struct SpiceParams<'a> {
    central_body_spice_id: Option<&'a str>,
    epoch: Option<f64>,
}

/// Event detection parameters.
struct EventParams<'a> {
    event_type: Option<&'a str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
}

impl EventParams<'_> {
    fn into_native_config(self) -> NativeEventConfig {
        make_native_event_config(
            self.event_type,
            self.event_component,
            self.event_value,
            self.direction,
            self.terminal,
            self.xtol,
            self.gtol,
        )
    }
}

/// Acceleration-diagnostic parameters.
struct DiagParams {
    return_accel_diagnostics: bool,
    diag_max_points: usize,
}

impl DiagParams {
    fn into_options(self) -> DiagnosticsOptions {
        DiagnosticsOptions {
            return_accel_diagnostics: self.return_accel_diagnostics,
            max_points: self.diag_max_points,
        }
    }
}

// ---------------------------------------------------------------------------
// Helpers inlined from the deleted propagation_inputs.rs
// ---------------------------------------------------------------------------

fn read_state_and_times<'py>(
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
) -> PyResult<(Vec<f64>, Vec<f64>)> {
    Ok((
        read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?,
        read_vec1_bounded(
            "t_eval",
            t_eval,
            true,
            native_core::propagation::MAX_T_EVAL_POINTS,
        )?,
    ))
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

fn extract_perturbation_configs_opt<'py>(
    py: Python<'py>,
    perturbations: Option<Vec<Bound<'py, PyAny>>>,
) -> PyResult<Vec<native_core::dynamics::perturbations::PerturbationConfig>> {
    match perturbations {
        Some(list) => extract_perturbation_configs(py, list),
        None => Ok(Vec::new()),
    }
}

// ---------------------------------------------------------------------------
// integrate_native — returns PropagationResult
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0,
    t_eval,
    integrator,
    ctx,
    perturbations = None,
    sun_positions_flat = None,
    sun_sample_times = None,
    central_body_positions_flat = None,
    central_body_sample_times = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
    return_accel_diagnostics = false,
    diag_max_points = DEFAULT_DIAG_MAX_POINTS,
    central_body_spice_id = None,
    epoch = None,
))]
#[expect(clippy::too_many_arguments)]
fn integrate_native<'py>(
    py: Python<'py>,
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    integrator: &Integrator,
    ctx: &PyContext,
    perturbations: Option<Vec<Bound<'py, PyAny>>>,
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
    return_accel_diagnostics: bool,
    diag_max_points: usize,
    central_body_spice_id: Option<&str>,
    epoch: Option<f64>,
) -> PyResult<PropagationResult> {
    // Group kwargs into internal structs
    let provider_arrays = ProviderArrays {
        sun_positions_flat,
        sun_sample_times,
        central_body_positions_flat,
        central_body_sample_times,
        rot_matrices_flat,
        rot_sample_times,
    };
    let spice = SpiceParams {
        central_body_spice_id,
        epoch,
    };
    let event = EventParams {
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
    };
    let diag = DiagParams {
        return_accel_diagnostics,
        diag_max_points,
    };

    let params_map = extract_params(params)?;
    let model_spec = dynamics::parse_model_spec(model_id, &params_map).map_err(to_py_err)?;
    let (y0_vec, t_vec) = read_state_and_times(y0, t_eval)?;
    let perturbation_configs = extract_perturbation_configs_opt(py, perturbations)?;

    let providers = resolve_providers(
        provider_arrays,
        &spice,
        &perturbation_configs,
        &t_vec,
        &ctx.inner,
    )?;
    let environment = ResolvedEnvironment::from_legacy_bundle(&providers).map_err(to_py_err)?;

    let request = PropagationRequest::from_model_spec_unvalidated(
        model_spec,
        PropagationParams {
            y0: y0_vec,
            t_eval: t_vec,
            integrator: integrator.config,
            perturbations: perturbation_configs,
            event: event.into_native_config(),
            diagnostics: diag.into_options(),
            burns: Vec::new(),
            event_context: EventContext::default(),
        },
    )
    .map_err(to_py_err)?
    .with_legacy_environment(environment);
    let result = py
        .detach(move || PropagationService::propagate(request, ctx.inner))
        .map_err(to_py_err)?;
    Ok(PropagationResult::from_response(result))
}

/// Resolve ephemeris providers from explicit arrays or SPICE fallback.
fn resolve_providers(
    arrays: ProviderArrays<'_>,
    spice: &SpiceParams<'_>,
    perturbation_configs: &[native_core::dynamics::perturbations::PerturbationConfig],
    t_vec: &[f64],
    ctx: &Context<'_>,
) -> PyResult<ProviderBundleSpec> {
    let has_explicit =
        arrays.sun_positions_flat.is_some() || arrays.central_body_positions_flat.is_some();
    if has_explicit {
        build_explicit_provider_bundle(
            arrays.sun_positions_flat,
            arrays.sun_sample_times,
            arrays.central_body_positions_flat,
            arrays.central_body_sample_times,
            arrays.rot_matrices_flat,
            arrays.rot_sample_times,
        )
    } else if let (Some(cb_id), Some(et)) = (spice.central_body_spice_id, spice.epoch) {
        if !perturbation_configs.is_empty() && !t_vec.is_empty() {
            build_provider_bundle_from_spice(
                cb_id,
                et,
                t_vec[0],
                *t_vec.last().unwrap(),
                ctx.spice(),
            )
        } else {
            Ok(ProviderBundleSpec::default())
        }
    } else {
        Ok(ProviderBundleSpec::default())
    }
}

// ---------------------------------------------------------------------------
// integrate_jit — returns PropagationResult
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (
    equations,
    constants,
    y0,
    t_eval,
    integrator,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
    epoch_et = None,
    central_body = None,
))]
fn integrate_jit<'py>(
    py: Python<'py>,
    equations: Vec<String>,
    constants: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    integrator: &Integrator,
    event_type: Option<&str>,
    event_component: usize,
    event_value: f64,
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
    epoch_et: Option<f64>,
    central_body: Option<&str>,
) -> PyResult<PropagationResult> {
    let event = EventParams {
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
    };

    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    let system = jit::JitSystem::compile(&expr_refs, &const_map).map_err(to_py_err)?;
    let (y0_vec, t_vec) = read_state_and_times(y0, t_eval)?;

    let mut request = PropagationRequest::from_custom_model_unvalidated(
        Box::new(system),
        y0_vec,
        t_vec,
        integrator.config,
        event.into_native_config(),
    )
    .map_err(to_py_err)?;
    request.epoch_et = epoch_et;
    request.central_body = central_body.map(String::from);
    let result = py
        .detach(move || PropagationService::prepare(request).and_then(PropagationService::run))
        .map_err(to_py_err)?;
    Ok(PropagationResult::from_response(result))
}

// ---------------------------------------------------------------------------
// integrate_nbody — returns PropagationResult
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (
    central_mu,
    third_body_mus,
    third_body_positions_flat,
    sample_times,
    n_bodies,
    y0,
    t_eval,
    integrator,
    perturbations = None,
    sun_body_index = None,
    central_body_index = None,
    rot_matrices_flat = None,
    rot_sample_times = None,
    event_type = None,
    event_component = 0,
    event_value = 0.0,
    direction = 0,
    terminal = true,
    xtol = 1e-12,
    gtol = 1e-12,
    return_accel_diagnostics = false,
    diag_max_points = DEFAULT_DIAG_MAX_POINTS,
))]
#[expect(clippy::too_many_arguments)]
fn integrate_nbody<'py>(
    py: Python<'py>,
    central_mu: f64,
    third_body_mus: PyReadonlyArray1<'py, f64>,
    third_body_positions_flat: PyReadonlyArray1<'py, f64>,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_bodies: usize,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    integrator: &Integrator,
    perturbations: Option<Vec<Bound<'py, PyAny>>>,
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
    return_accel_diagnostics: bool,
    diag_max_points: usize,
) -> PyResult<PropagationResult> {
    let event = EventParams {
        event_type,
        event_component,
        event_value,
        direction,
        terminal,
        xtol,
        gtol,
    };
    let diag = DiagParams {
        return_accel_diagnostics,
        diag_max_points,
    };

    let mus = read_vec1_bounded(
        "third_body_mus",
        third_body_mus,
        false,
        native_core::propagation::MAX_NBODY_BODIES,
    )?;
    let positions = read_vec1_bounded(
        "third_body_positions_flat",
        third_body_positions_flat,
        false,
        native_core::propagation::MAX_NBODY_POSITION_SCALARS,
    )?;
    let sample_times_vec = read_vec1_bounded(
        "sample_times",
        sample_times,
        true,
        native_core::propagation::MAX_NBODY_SAMPLE_POINTS,
    )?;
    if mus.len() != n_bodies {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "third_body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }
    let (y0_vec, t_vec) = read_state_and_times(y0, t_eval)?;
    let perturbation_configs = extract_perturbation_configs_opt(py, perturbations)?;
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
    let environment = ResolvedEnvironment::from_legacy_bundle(&providers).map_err(to_py_err)?;

    let request = PropagationRequest::from_nbody_inputs_unvalidated(
        NBodyInputs {
            central_mu,
            mus,
            positions: positions_arc,
            sample_times: sample_times_arc,
        },
        PropagationParams {
            y0: y0_vec,
            t_eval: t_vec,
            integrator: integrator.config,
            perturbations: perturbation_configs,
            event: event.into_native_config(),
            diagnostics: diag.into_options(),
            burns: Vec::new(),
            event_context: EventContext::default(),
        },
    )
    .map_err(to_py_err)?
    .with_legacy_environment(environment);
    let result = py
        .detach(move || PropagationService::prepare(request).and_then(PropagationService::run))
        .map_err(to_py_err)?;
    Ok(PropagationResult::from_response(result))
}

// ---------------------------------------------------------------------------
// list_models / validate_equations -- unchanged
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = ())]
fn list_models() -> PyResult<Vec<ModelInfo>> {
    let models = dynamics::list_models();
    Ok(models
        .iter()
        .map(|m| ModelInfo {
            id: m.id.as_str().to_string(),
            name: m.display_name.to_string(),
            dim: m.dim,
            params: m.param_names.iter().map(|s| s.to_string()).collect(),
            states: m.state_names.iter().map(|s| s.to_string()).collect(),
            description: m.description.to_string(),
            input_kind: m.input_kind.as_str().to_string(),
        })
        .collect())
}

#[pyfunction]
#[pyo3(signature = (equations, constants))]
fn validate_equations(equations: Vec<String>, constants: &Bound<'_, PyDict>) -> PyResult<bool> {
    let const_map = extract_params(constants)?;
    let expr_refs: Vec<&str> = equations.iter().map(|s| s.as_str()).collect();
    jit::JitSystem::compile(&expr_refs, &const_map).map_err(to_py_err)?;
    Ok(true)
}

// ---------------------------------------------------------------------------
// Burn parsing from dicts (kept for now — will be migrated in a later phase)
// ---------------------------------------------------------------------------

fn parse_burns(burns: &Bound<'_, PyList>) -> PyResult<(Vec<ImpulsiveBurnSpec>, bool)> {
    let mut out = Vec::with_capacity(burns.len());
    let mut has_event_triggers = false;
    for item in burns.iter() {
        let dict = item.cast::<PyDict>().map_err(|_| {
            pyo3::exceptions::PyValueError::new_err(
                "each burn must be a dict with 'epoch' or 'trigger', and 'delta_v'",
            )
        })?;

        // Parse delta_v (required for all burns)
        let dv_any = dict.get_item("delta_v")?.ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("burn missing 'delta_v' (list of 3 floats)")
        })?;
        let dv_list = dv_any.cast::<PyList>().map_err(|_| {
            pyo3::exceptions::PyValueError::new_err("delta_v must be a list of 3 floats")
        })?;
        if dv_list.len() != 3 {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "delta_v must have exactly 3 elements [vx, vy, vz]",
            ));
        }
        let vx: f64 = dv_list.get_item(0)?.extract().unwrap_or(0.0);
        let vy: f64 = dv_list.get_item(1)?.extract().unwrap_or(0.0);
        let vz: f64 = dv_list.get_item(2)?.extract().unwrap_or(0.0);

        // Parse frame
        let frame_str: String = dict
            .get_item("frame")?
            .and_then(|v| v.extract().ok())
            .unwrap_or_else(|| "inertial".to_string());
        let frame = match frame_str.to_ascii_lowercase().as_str() {
            "inertial" => BurnFrame::Inertial,
            "lvlh" | "rsw" => BurnFrame::Lvlh,
            "vnb" => BurnFrame::Vnb,
            other => {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "unknown burn frame '{other}', expected 'inertial', 'lvlh', or 'vnb'"
                )));
            }
        };

        // Parse optional frame_origin
        let mut frame_origin = [0.0f64; 6];
        if let Some(origin_any) = dict.get_item("frame_origin")? {
            if let Ok(origin_list) = origin_any.cast::<PyList>() {
                let n = origin_list.len().min(6);
                for j in 0..n {
                    frame_origin[j] = origin_list.get_item(j)?.extract().unwrap_or(0.0);
                }
            }
        }

        // Determine trigger: epoch-based or event-based
        let trigger_dict = dict.get_item("trigger")?;
        let epoch_val: Option<f64> = dict.get_item("epoch")?.and_then(|v| v.extract().ok());

        let spec = if let Some(trigger_any) = trigger_dict {
            // Event-triggered burn
            has_event_triggers = true;
            let trigger = trigger_any
                .cast::<PyDict>()
                .map_err(|_| pyo3::exceptions::PyValueError::new_err("trigger must be a dict"))?;
            let event_trigger = parse_event_trigger(trigger)?;
            let mut s = ImpulsiveBurnSpec::event_triggered(event_trigger, [vx, vy, vz], frame);
            s.frame_origin = frame_origin;
            s
        } else if let Some(epoch) = epoch_val {
            // Epoch-triggered burn (backwards compatible)
            let mut s = ImpulsiveBurnSpec::with_frame(epoch, [vx, vy, vz], frame);
            s.frame_origin = frame_origin;
            s
        } else {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "burn must have either 'epoch' (float) or 'trigger' (dict)",
            ));
        };

        out.push(spec);
    }
    Ok((out, has_event_triggers))
}

fn parse_event_trigger(dict: &Bound<'_, PyDict>) -> PyResult<EventTrigger> {
    let condition_str: String = dict
        .get_item("condition")?
        .and_then(|v| v.extract().ok())
        .ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("trigger missing 'condition' (string)")
        })?;

    let occurrence: u32 = dict
        .get_item("occurrence")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(1);

    let offset: f64 = dict
        .get_item("offset")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(0.0);

    let threshold: Option<f64> = dict.get_item("threshold")?.and_then(|v| v.extract().ok());

    let direction_str: String = dict
        .get_item("direction")?
        .and_then(|v| v.extract().ok())
        .unwrap_or_else(|| "either".to_string());
    let direction = match direction_str.to_ascii_lowercase().as_str() {
        "ascending" => CrossingDirection::Ascending,
        "descending" => CrossingDirection::Descending,
        _ => CrossingDirection::Either,
    };

    let body_index: Option<usize> = dict.get_item("body_index")?.and_then(|v| v.extract().ok());

    let soi_radius_km: Option<f64> = dict
        .get_item("soi_radius_km")?
        .and_then(|v| v.extract().ok());

    let sun_index: Option<usize> = dict.get_item("sun_index")?.and_then(|v| v.extract().ok());

    // Parse optional window [t_min, t_max]
    let window: Option<[f64; 2]> = dict.get_item("window")?.and_then(|v| {
        let list = v.cast::<PyList>().ok()?;
        if list.len() == 2 {
            let a: f64 = list.get_item(0).ok()?.extract().ok()?;
            let b: f64 = list.get_item(1).ok()?.extract().ok()?;
            Some([a, b])
        } else {
            None
        }
    });

    let condition = match condition_str.to_ascii_lowercase().as_str() {
        "periapsis" => EventCondition::Periapsis,
        "apoapsis" => EventCondition::Apoapsis,
        "ascending_node" => EventCondition::AscendingNode,
        "descending_node" => EventCondition::DescendingNode,
        "true_anomaly" => EventCondition::TrueAnomaly {
            angle_deg: threshold.unwrap_or(0.0),
        },
        "radius" => EventCondition::Radius {
            radius_km: threshold.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err(
                    "radius event requires 'threshold' (radius_km)",
                )
            })?,
            direction,
        },
        "closest_approach" => EventCondition::ClosestApproach {
            body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err(
                    "closest_approach event requires 'body_index'",
                )
            })?,
        },
        "soi_entry" => EventCondition::SoiEntry {
            body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_entry event requires 'body_index'")
            })?,
            soi_radius_km: soi_radius_km.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_entry event requires 'soi_radius_km'")
            })?,
        },
        "soi_exit" => EventCondition::SoiExit {
            body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_exit event requires 'body_index'")
            })?,
            soi_radius_km: soi_radius_km.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("soi_exit event requires 'soi_radius_km'")
            })?,
        },
        "eclipse_entry" => EventCondition::EclipseEntry {
            occulting_body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("eclipse_entry event requires 'body_index'")
            })?,
            sun_index: sun_index.unwrap_or(0),
        },
        "eclipse_exit" => EventCondition::EclipseExit {
            occulting_body_index: body_index.ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err("eclipse_exit event requires 'body_index'")
            })?,
            sun_index: sun_index.unwrap_or(0),
        },
        other => {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "unknown event condition '{other}'"
            )));
        }
    };

    Ok(EventTrigger {
        condition,
        occurrence,
        window,
        offset,
    })
}

// ---------------------------------------------------------------------------
// integrate_native_with_maneuvers — returns ManeuverResult
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0,
    t_eval,
    burns,
    integrator,
    steps_per_segment = 100,
    body_radii = None,
))]
fn integrate_native_with_maneuvers<'py>(
    py: Python<'py>,
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    burns: &Bound<'py, PyList>,
    integrator: &Integrator,
    steps_per_segment: usize,
    body_radii: Option<Vec<f64>>,
) -> PyResult<ManeuverResult> {
    let params_map = extract_params(params)?;
    let model_spec = dynamics::parse_model_spec(model_id, &params_map).map_err(to_py_err)?;

    use native_core::dynamics::catalog::{ModelFactory, ModelId};
    let model_id_parsed = ModelId::parse(model_id);
    let supported = model_id_parsed
        .map(|id| matches!(id, ModelId::TwoBody | ModelId::Cr3bp))
        .unwrap_or(false);
    if !supported {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "maneuver propagation supports only 'two_body' and 'cr3bp' models",
        ));
    }

    let model = ModelFactory::build(&model_spec).map_err(to_py_err)?;
    let y0_vec = read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?;
    let t_vec = read_vec1_bounded(
        "t_eval",
        t_eval,
        true,
        native_core::propagation::MAX_T_EVAL_POINTS,
    )?;

    if t_vec.len() < 2 {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must have at least 2 points",
        ));
    }
    let t_start = t_vec[0];
    let t_end = t_vec[t_vec.len() - 1];
    if t_end <= t_start {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must be strictly increasing",
        ));
    }

    let (burn_specs, has_events) = parse_burns(burns)?;

    // Build EventContext with mu from the model params
    let mu: f64 = params
        .get_item("mu")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(398_600.4418);
    let event_ctx = EventContext {
        mu,
        body_radii,
        ..EventContext::default()
    };

    let integrator_config = integrator.config;
    let (result, resolved_epochs) = py
        .detach(move || {
            let traj = if has_events {
                propagate_with_maneuvers_ctx(
                    model.as_ref(),
                    &y0_vec,
                    &burn_specs,
                    [t_start, t_end],
                    integrator_config,
                    steps_per_segment.max(2),
                    None,
                    EventOptions::default(),
                    &event_ctx,
                )
            } else {
                propagate_with_maneuvers(
                    model.as_ref(),
                    &y0_vec,
                    &burn_specs,
                    [t_start, t_end],
                    integrator_config,
                    steps_per_segment.max(2),
                    None,
                    EventOptions::default(),
                )
            }?;

            // Build resolved epochs in original input order.
            let resolved_epochs: Vec<f64> = burn_specs
                .iter()
                .map(|orig| {
                    if let BurnTrigger::Epoch(ep) = &orig.trigger {
                        return *ep;
                    }
                    traj.burns
                        .iter()
                        .find(|ab| {
                            ab.delta_v == orig.delta_v
                                && ab.frame == orig.frame
                                && ab.is_event_trigger()
                        })
                        .and_then(|ab| ab.resolved_epoch)
                        .unwrap_or(f64::NAN)
                })
                .collect();

            let result = traj.to_integration_result(model.as_ref());
            Ok((result, resolved_epochs))
        })
        .map_err(to_py_err)?;

    Ok(ManeuverResult {
        propagation: PropagationResult::from_integration_result(result, None),
        resolved_maneuver_epochs: resolved_epochs,
    })
}

// ---------------------------------------------------------------------------
// integrate_nbody_with_maneuvers — returns ManeuverResult
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (
    central_mu,
    third_body_mus,
    third_body_positions_flat,
    sample_times,
    n_bodies,
    y0,
    t_eval,
    burns,
    integrator,
    steps_per_segment = 100,
    central_body_index = None,
    soi_radii = None,
    body_radii = None,
))]
#[expect(clippy::too_many_arguments)]
fn integrate_nbody_with_maneuvers<'py>(
    py: Python<'py>,
    central_mu: f64,
    third_body_mus: PyReadonlyArray1<'py, f64>,
    third_body_positions_flat: PyReadonlyArray1<'py, f64>,
    sample_times: PyReadonlyArray1<'py, f64>,
    n_bodies: usize,
    y0: PyReadonlyArray1<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    burns: &Bound<'py, PyList>,
    integrator: &Integrator,
    steps_per_segment: usize,
    central_body_index: Option<usize>,
    soi_radii: Option<Vec<f64>>,
    body_radii: Option<Vec<f64>>,
) -> PyResult<ManeuverResult> {
    let mus = read_vec1_bounded(
        "third_body_mus",
        third_body_mus,
        false,
        native_core::propagation::MAX_NBODY_BODIES,
    )?;
    let positions = read_vec1_bounded(
        "third_body_positions_flat",
        third_body_positions_flat,
        false,
        native_core::propagation::MAX_NBODY_POSITION_SCALARS,
    )?;
    let sample_times_vec = read_vec1_bounded(
        "sample_times",
        sample_times,
        true,
        native_core::propagation::MAX_NBODY_SAMPLE_POINTS,
    )?;
    if mus.len() != n_bodies {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "third_body_mus length ({}) != n_bodies ({n_bodies})",
            mus.len()
        )));
    }

    let y0_vec = read_vec1_bounded("y0", y0, true, MAX_STATE_VECTOR_LEN)?;
    let t_vec = read_vec1_bounded(
        "t_eval",
        t_eval,
        true,
        native_core::propagation::MAX_T_EVAL_POINTS,
    )?;

    if t_vec.len() < 2 {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must have at least 2 points",
        ));
    }
    let t_start = t_vec[0];
    let t_end = t_vec[t_vec.len() - 1];
    if t_end <= t_start {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "t_eval must be strictly increasing",
        ));
    }

    let (burn_specs, has_events) = parse_burns(burns)?;

    // Build EventContext *before* consuming Vecs into Arcs so we only clone
    // when events are actually present. When there are no events the original
    // Vecs are moved straight into Arcs at zero extra cost.
    let (positions_arc, sample_times_arc, event_ctx) = if has_events {
        let positions_arc = Arc::<[f64]>::from(positions.clone());
        let sample_times_arc = Arc::<[f64]>::from(sample_times_vec.clone());
        let ctx = EventContext::for_nbody(
            &mus,
            sample_times_vec,
            positions,
            n_bodies,
            central_body_index,
            soi_radii,
            body_radii,
        );
        (positions_arc, sample_times_arc, ctx)
    } else {
        (
            Arc::<[f64]>::from(positions),
            Arc::<[f64]>::from(sample_times_vec),
            EventContext::default(),
        )
    };

    let model_spec =
        dynamics::build_n_body_model_spec(central_mu, mus, positions_arc, sample_times_arc)
            .map_err(to_py_err)?;

    let model = dynamics::catalog::ModelFactory::build(&model_spec).map_err(to_py_err)?;

    let integrator_config = integrator.config;
    let (result, resolved_epochs) = py
        .detach(move || {
            let traj = if has_events {
                propagate_with_maneuvers_ctx(
                    model.as_ref(),
                    &y0_vec,
                    &burn_specs,
                    [t_start, t_end],
                    integrator_config,
                    steps_per_segment.max(2),
                    None,
                    EventOptions::default(),
                    &event_ctx,
                )
            } else {
                propagate_with_maneuvers(
                    model.as_ref(),
                    &y0_vec,
                    &burn_specs,
                    [t_start, t_end],
                    integrator_config,
                    steps_per_segment.max(2),
                    None,
                    EventOptions::default(),
                )
            }?;

            // Extract resolved burn epochs
            let resolved_epochs: Vec<f64> = traj
                .burns
                .iter()
                .map(|b| b.resolved_epoch.unwrap_or(f64::NAN))
                .collect();

            let result = traj.to_integration_result(model.as_ref());
            Ok((result, resolved_epochs))
        })
        .map_err(to_py_err)?;

    Ok(ManeuverResult {
        propagation: PropagationResult::from_integration_result(result, None),
        resolved_maneuver_epochs: resolved_epochs,
    })
}

// ---------------------------------------------------------------------------
// resample_trajectory — unchanged
// ---------------------------------------------------------------------------

#[pyfunction]
fn resample_trajectory<'py>(
    py: Python<'py>,
    source_times: PyReadonlyArray1<'py, f64>,
    source_states: PyReadonlyArray2<'py, f64>,
    target_times: PyReadonlyArray1<'py, f64>,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    use pyo3::exceptions::PyValueError;

    let src_t = source_times.as_slice()?;
    let tgt_t = target_times.as_slice()?;
    let arr = source_states.as_array();
    let shape = arr.shape();
    if shape.len() != 2 {
        return Err(PyValueError::new_err("source_states must be 2D"));
    }
    let n_src = shape[0];
    let dim = shape[1];
    if src_t.len() != n_src {
        return Err(PyValueError::new_err(
            "source_times length must match source_states rows",
        ));
    }
    let src_flat = arr
        .as_slice()
        .ok_or_else(|| PyValueError::new_err("source_states must be C-contiguous"))?;
    let flat = resample_matrix(src_t, src_flat, dim, tgt_t);
    flat_to_pyarray2(py, flat, tgt_t.len(), dim)
}

// ---------------------------------------------------------------------------
// integrate_batch — uses Integrator, keeps dict return
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (
    model_id,
    params,
    y0_batch,
    t_eval,
    integrator,
    max_threads = None,
))]
fn integrate_batch<'py>(
    py: Python<'py>,
    model_id: &str,
    params: &Bound<'py, PyDict>,
    y0_batch: PyReadonlyArray2<'py, f64>,
    t_eval: PyReadonlyArray1<'py, f64>,
    integrator: &Integrator,
    max_threads: Option<usize>,
) -> PyResult<BatchPropagationResult> {
    let params_map = extract_params(params)?;
    let model_spec = dynamics::parse_model_spec(model_id, &params_map).map_err(to_py_err)?;

    let t_vec = read_vec1_bounded(
        "t_eval",
        t_eval,
        true,
        native_core::propagation::MAX_T_EVAL_POINTS,
    )?;

    // Read y0_batch as (N, dim) array
    let arr = y0_batch.as_array();
    let shape = arr.shape();
    if shape.len() != 2 {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "y0_batch must be a 2D array of shape (N, state_dim)",
        ));
    }
    let n_items = shape[0];
    let _dim = shape[1];

    if n_items == 0 {
        return Err(pyo3::exceptions::PyValueError::new_err(
            "y0_batch must contain at least one initial condition",
        ));
    }
    if n_items > native_core::propagation::MAX_BATCH_SIZE {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "batch size ({n_items}) exceeds the supported limit of {}",
            native_core::propagation::MAX_BATCH_SIZE,
        )));
    }

    // Build one PropagationRequest per row
    let requests: Vec<PropagationRequest> = (0..n_items)
        .map(|i| {
            let y0: Vec<f64> = arr.row(i).iter().copied().collect();
            PropagationRequest::from_model_spec_unvalidated(
                model_spec.clone(),
                PropagationParams {
                    y0,
                    t_eval: t_vec.clone(),
                    integrator: integrator.config,
                    perturbations: Vec::new(),
                    event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                    diagnostics: DiagnosticsOptions::default(),
                    burns: Vec::new(),
                    event_context: EventContext::default(),
                },
            )
            .expect("batch request should build")
        })
        .collect();

    let batch_response = py
        .detach(move || {
            BatchPropagationService::run_without_context_with_parallelism(requests, max_threads)
        })
        .map_err(to_py_err)?;

    // Capture counts before consuming results
    let wall_time_ms = batch_response.wall_time_ms;
    let success_count = batch_response.success_count();
    let failure_count = batch_response.failure_count();

    // Pack results into typed batch result
    let mut results = Vec::with_capacity(batch_response.results.len());
    let mut errors = Vec::with_capacity(batch_response.results.len());

    for item in batch_response.results {
        match item {
            BatchItemResult::Ok(resp) => {
                results.push(Some(PropagationResult::from_response(resp)));
                errors.push(None);
            }
            BatchItemResult::Err(e) => {
                results.push(None);
                errors.push(Some(e.to_string()));
            }
        }
    }

    Ok(BatchPropagationResult {
        results,
        errors,
        wall_time_ms: wall_time_ms as f64,
        success_count,
        failure_count,
    })
}

// ---------------------------------------------------------------------------
// integrate_batch_heterogeneous — unchanged (takes request dicts)
// ---------------------------------------------------------------------------

/// Parse a single batch request dict into a [`PropagationRequest`].
///
/// Supports two model paths:
///   - **spec-based**: requires `model_id` (str) + `params` (dict).
///   - **n-body**: requires `nbody_mus` (array), `nbody_positions_flat` (array),
///     `nbody_sample_times` (array), `nbody_n_bodies` (int).
///
/// Common optional keys: `perturbations`, `central_body_spice_id`, `epoch`,
/// `sun_body_index`, `central_body_index`, `return_accel_diagnostics`,
/// `diag_max_points`, integrator settings (`method`, `rtol`, `atol`, etc.).
fn parse_batch_request<'py>(
    py: Python<'py>,
    dict: &Bound<'py, PyDict>,
    ctx: &Context<'_>,
) -> PyResult<PropagationRequest> {
    // -- State & time (common) -----------------------------------------------
    let y0_any = dict
        .get_item("y0")?
        .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 'y0'"))?;
    let y0_arr: PyReadonlyArray1<'py, f64> = y0_any.extract()?;
    let y0_vec = read_vec1_bounded("y0", y0_arr, true, MAX_STATE_VECTOR_LEN)?;

    let t_any = dict
        .get_item("t_eval")?
        .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 't_eval'"))?;
    let t_arr: PyReadonlyArray1<'py, f64> = t_any.extract()?;
    let t_vec = read_vec1_bounded(
        "t_eval",
        t_arr,
        true,
        native_core::propagation::MAX_T_EVAL_POINTS,
    )?;

    // -- Integrator (common) -------------------------------------------------
    let method: String = dict
        .get_item("method")?
        .and_then(|v| v.extract().ok())
        .unwrap_or_else(|| "dop853".to_string());
    let rtol: f64 = dict
        .get_item("rtol")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(1e-9);
    let atol: f64 = dict
        .get_item("atol")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(1e-9);
    let max_step: f64 = dict
        .get_item("max_step")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(1e300);
    let min_step: f64 = dict
        .get_item("min_step")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(1e-12);
    let max_steps: usize = dict
        .get_item("max_steps")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(DEFAULT_MAX_STEPS);
    let order: u8 = dict
        .get_item("order")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(4);
    let integrator_config =
        make_integrator_config(&method, order, rtol, atol, max_step, min_step, max_steps)?;

    // -- Perturbations (common) ----------------------------------------------
    let perturbation_configs = match dict.get_item("perturbations")? {
        Some(v) => {
            let list: Vec<Bound<'py, PyAny>> = v.extract()?;
            extract_perturbation_configs(py, list)?
        }
        None => Vec::new(),
    };

    // -- Diagnostics (common) ------------------------------------------------
    let return_accel_diagnostics: bool = dict
        .get_item("return_accel_diagnostics")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(false);
    let diag_max_points: usize = dict
        .get_item("diag_max_points")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(DEFAULT_DIAG_MAX_POINTS);

    // -- Burns (common) ------------------------------------------------------
    let (burn_specs, _has_event_burns) = match dict.get_item("burns")? {
        Some(v) => {
            let list = v
                .cast::<PyList>()
                .map_err(|_| pyo3::exceptions::PyValueError::new_err("'burns' must be a list"))?;
            parse_burns(list)?
        }
        None => (Vec::new(), false),
    };

    // -- Event context for event-triggered burns -----------------------------
    let mu_for_events: f64 = dict
        .get_item("event_context_mu")?
        .and_then(|v| v.extract().ok())
        .unwrap_or(398_600.4418);
    let burn_event_context = EventContext {
        mu: mu_for_events,
        ..EventContext::default()
    };

    // -- Epoch & central body (common, threaded to PropagationRequest) -------
    let req_epoch_et: Option<f64> = dict
        .get_item("epoch_et")?
        .and_then(|v| v.extract().ok())
        .or_else(|| {
            dict.get_item("epoch")
                .ok()
                .flatten()
                .and_then(|v| v.extract().ok())
        });
    let req_central_body: Option<String> = dict
        .get_item("central_body")?
        .and_then(|v| v.extract().ok())
        .or_else(|| {
            dict.get_item("central_body_spice_id")
                .ok()
                .flatten()
                .and_then(|v| v.extract().ok())
        });

    // -- Model + providers (dispatch) ----------------------------------------
    let is_nbody = dict.get_item("nbody_mus")?.is_some();

    let mut request = if is_nbody {
        // ---- N-body path ----
        let central_mu: f64 = dict
            .get_item("nbody_central_mu")?
            .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 'nbody_central_mu'"))?
            .extract()?;

        let mus_any = dict
            .get_item("nbody_mus")?
            .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 'nbody_mus'"))?;
        let mus_arr: PyReadonlyArray1<'py, f64> = mus_any.extract()?;
        let mus = read_vec1_bounded(
            "nbody_mus",
            mus_arr,
            false, // 0 third bodies is valid (pure Keplerian)
            native_core::propagation::MAX_NBODY_BODIES,
        )?;

        let pos_any = dict.get_item("nbody_positions_flat")?.ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("missing 'nbody_positions_flat'")
        })?;
        let pos_arr: PyReadonlyArray1<'py, f64> = pos_any.extract()?;
        let positions = read_vec1_bounded(
            "nbody_positions_flat",
            pos_arr,
            false, // empty when 0 third bodies
            native_core::propagation::MAX_NBODY_POSITION_SCALARS,
        )?;

        let st_any = dict.get_item("nbody_sample_times")?.ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("missing 'nbody_sample_times'")
        })?;
        let st_arr: PyReadonlyArray1<'py, f64> = st_any.extract()?;
        let sample_times_vec = read_vec1_bounded(
            "nbody_sample_times",
            st_arr,
            true,
            native_core::propagation::MAX_NBODY_SAMPLE_POINTS,
        )?;

        let n_bodies: usize = dict
            .get_item("nbody_n_bodies")?
            .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 'nbody_n_bodies'"))?
            .extract()?;

        if mus.len() != n_bodies {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "nbody_mus length ({}) != nbody_n_bodies ({n_bodies})",
                mus.len()
            )));
        }

        let n_samples = sample_times_vec.len();
        let positions_arc = Arc::<[f64]>::from(positions);
        let sample_times_arc = Arc::<[f64]>::from(sample_times_vec);

        // Provider bundle uses the full positions array (all bodies
        // including central) so Sun/central-body providers can be
        // extracted by index.  This is separate from the third-body-only
        // positions passed to the NBody dynamics model.
        let sun_body_index: Option<usize> = dict
            .get_item("sun_body_index")?
            .and_then(|v| v.extract().ok());
        let central_body_index: Option<usize> = dict
            .get_item("central_body_index")?
            .and_then(|v| v.extract().ok());

        let provider_positions_arc =
            if let Some(prov_pos_any) = dict.get_item("nbody_provider_positions_flat")? {
                let prov_pos_arr: PyReadonlyArray1<'py, f64> = prov_pos_any.extract()?;
                let prov_pos = read_vec1_bounded(
                    "nbody_provider_positions_flat",
                    prov_pos_arr,
                    true,
                    native_core::propagation::MAX_NBODY_POSITION_SCALARS,
                )?;
                Arc::<[f64]>::from(prov_pos)
            } else {
                positions_arc.clone()
            };
        let provider_n_bodies: usize = dict
            .get_item("nbody_provider_n_bodies")?
            .and_then(|v| v.extract().ok())
            .unwrap_or(n_bodies);

        let providers = build_nbody_provider_bundle(
            provider_positions_arc,
            sample_times_arc.clone(),
            n_samples,
            provider_n_bodies,
            sun_body_index,
            central_body_index,
            None,
            None, // rotation matrices not yet supported in batch
        )?;
        let environment = ResolvedEnvironment::from_legacy_bundle(&providers).map_err(to_py_err)?;

        PropagationRequest::from_nbody_inputs_unvalidated(
            NBodyInputs {
                central_mu,
                mus,
                positions: positions_arc,
                sample_times: sample_times_arc,
            },
            PropagationParams {
                y0: y0_vec,
                t_eval: t_vec,
                integrator: integrator_config,
                perturbations: perturbation_configs,
                event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                diagnostics: DiagnosticsOptions {
                    return_accel_diagnostics,
                    max_points: diag_max_points,
                },
                burns: burn_specs,
                event_context: burn_event_context,
            },
        )
        .map_err(to_py_err)?
        .with_legacy_environment(environment)
    } else {
        // ---- Spec-based path (two_body, cr3bp, etc.) ----
        let model_id: String = dict
            .get_item("model_id")?
            .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 'model_id'"))?
            .extract()?;
        let params = dict
            .get_item("params")?
            .ok_or_else(|| pyo3::exceptions::PyValueError::new_err("missing 'params'"))?;
        let params = params
            .cast::<PyDict>()
            .map_err(|_| pyo3::exceptions::PyValueError::new_err("'params' must be a dict"))?;
        let params_map = extract_params(params)?;
        let model_spec = dynamics::parse_model_spec(&model_id, &params_map).map_err(to_py_err)?;

        // Providers via SPICE fallback
        let cb_spice_id: Option<String> = dict
            .get_item("central_body_spice_id")?
            .and_then(|v| v.extract().ok());
        let epoch: Option<f64> = dict.get_item("epoch")?.and_then(|v| v.extract().ok());

        let providers = if let (Some(cb_id), Some(et)) = (cb_spice_id.as_deref(), epoch) {
            if !perturbation_configs.is_empty() && !t_vec.is_empty() {
                build_provider_bundle_from_spice(
                    cb_id,
                    et,
                    t_vec[0],
                    *t_vec.last().unwrap(),
                    ctx.spice(),
                )?
            } else {
                ProviderBundleSpec::default()
            }
        } else {
            ProviderBundleSpec::default()
        };
        let environment = ResolvedEnvironment::from_legacy_bundle(&providers).map_err(to_py_err)?;

        PropagationRequest::from_model_spec_unvalidated(
            model_spec,
            PropagationParams {
                y0: y0_vec,
                t_eval: t_vec,
                integrator: integrator_config,
                perturbations: perturbation_configs,
                event: NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
                diagnostics: DiagnosticsOptions {
                    return_accel_diagnostics,
                    max_points: diag_max_points,
                },
                burns: burn_specs,
                event_context: burn_event_context,
            },
        )
        .map_err(to_py_err)?
        .with_legacy_environment(environment)
    };

    // Thread epoch and central body into the request
    request.epoch_et = req_epoch_et;
    request.central_body = req_central_body;
    Ok(request)
}

#[pyfunction]
#[pyo3(signature = (requests, ctx, max_threads = None))]
fn integrate_batch_heterogeneous<'py>(
    py: Python<'py>,
    requests: &Bound<'py, PyList>,
    ctx: &PyContext,
    max_threads: Option<usize>,
) -> PyResult<BatchPropagationResult> {
    let mut rust_requests: Vec<PropagationRequest> = Vec::with_capacity(requests.len());

    for item in requests.iter() {
        let dict = item
            .cast::<PyDict>()
            .map_err(|_| pyo3::exceptions::PyValueError::new_err("each request must be a dict"))?;
        rust_requests.push(parse_batch_request(py, dict, &ctx.inner)?);
    }

    let batch_response = py
        .detach(move || {
            BatchPropagationService::run_with_parallelism(rust_requests, ctx.inner, max_threads)
        })
        .map_err(to_py_err)?;

    let wall_time_ms = batch_response.wall_time_ms;
    let success_count = batch_response.success_count();
    let failure_count = batch_response.failure_count();

    let mut results = Vec::with_capacity(batch_response.results.len());
    let mut errors = Vec::with_capacity(batch_response.results.len());

    for item in batch_response.results {
        match item {
            BatchItemResult::Ok(resp) => {
                results.push(Some(PropagationResult::from_response(resp)));
                errors.push(None);
            }
            BatchItemResult::Err(e) => {
                results.push(None);
                errors.push(Some(e.to_string()));
            }
        }
    }

    Ok(BatchPropagationResult {
        results,
        errors,
        wall_time_ms: wall_time_ms as f64,
        success_count,
        failure_count,
    })
}

// ---------------------------------------------------------------------------
// trajectory_derived_quantities — batch orbital derived quantities
// ---------------------------------------------------------------------------

/// Compute batch-derived orbital quantities from an (n, 6) state array.
///
/// Returns a dict with keys ``radius``, ``speed``, ``angular_momentum``
/// (n × 3), ``angular_momentum_magnitude``, and (if *mu* given)
/// ``specific_energy``.
#[pyfunction]
#[pyo3(signature = (states, mu = None))]
fn trajectory_derived_quantities<'py>(
    states: PyReadonlyArray2<'py, f64>,
    mu: Option<f64>,
) -> PyResult<TrajectoryQuantities> {
    use pyo3::exceptions::PyValueError;

    let arr = states.as_array();
    let shape = arr.shape();
    let n = shape[0];
    let dim = shape[1];
    if dim < 6 {
        return Err(PyValueError::new_err("states must have >= 6 columns"));
    }
    let flat = arr
        .as_slice()
        .ok_or_else(|| PyValueError::new_err("states must be C-contiguous"))?;

    let result = native_core::trajectory::compute_trajectory_quantities(flat, n, mu);
    Ok(TrajectoryQuantities::from_core(result, n))
}

// ---------------------------------------------------------------------------
// propagate_batch_typed — typed batch propagation (Vec<PyPropagationRequest>)
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (requests, ctx, max_threads = None))]
fn propagate_batch_typed<'py>(
    py: Python<'py>,
    requests: &Bound<'py, PyList>,
    ctx: &PyContext,
    max_threads: Option<usize>,
) -> PyResult<BatchPropagationResult> {
    use crate::types::propagation_request::PyPropagationRequest;

    let mut rust_requests: Vec<PropagationRequest> = Vec::with_capacity(requests.len());
    let mut request_metadata: Vec<(bool, usize, Option<(String, String)>)> =
        Vec::with_capacity(requests.len());

    for item in requests.iter() {
        let req: PyRef<'_, PyPropagationRequest> = item.extract()?;
        let cr3bp_bodies = if req.scenario.dynamics_type == "cr3bp" {
            req.scenario
                .cr3bp_system
                .as_ref()
                .map(|sys| {
                    native_core::cr3bp::systems::named_system(sys)
                        .map(|info| (info.primary.to_string(), info.secondary.to_string()))
                        .map_err(to_py_err)
                })
                .transpose()?
        } else {
            None
        };
        request_metadata.push((
            !req.spacecraft.burns.is_empty(),
            req.options.t_eval.len(),
            cr3bp_bodies,
        ));
        rust_requests.push(req.to_core_request(py)?);
    }

    let batch_response = py
        .detach(move || {
            BatchPropagationService::run_with_parallelism(rust_requests, ctx.inner, max_threads)
        })
        .map_err(to_py_err)?;

    let wall_time_ms = batch_response.wall_time_ms;
    let success_count = batch_response.success_count();
    let failure_count = batch_response.failure_count();

    let mut results = Vec::with_capacity(batch_response.results.len());
    let mut errors = Vec::with_capacity(batch_response.results.len());

    for ((has_burns, requested_points, cr3bp_bodies), item) in
        request_metadata.into_iter().zip(batch_response.results)
    {
        match item {
            BatchItemResult::Ok(resp) => {
                let mut result = PropagationResult::from_response(resp);

                if let Some((primary, secondary)) = cr3bp_bodies {
                    if let Some(ref mut traj) = result.trajectory {
                        let tagged = traj.inner.clone().with_origin(
                            native_core::trajectory::FrameOrigin::SystemBarycenter {
                                primary,
                                secondary,
                            },
                        );
                        traj.inner = tagged;
                    }
                }

                let needs_resample = has_burns && !result.resolved_maneuver_epochs.is_empty();
                if needs_resample {
                    if let Some(ref traj) = result.trajectory {
                        if traj.inner.n_points() != requested_points && requested_points >= 2 {
                            let times = traj.inner.times();
                            let t0 = times[0];
                            let t1 = times[times.len() - 1];
                            let step = (t1 - t0) / (requested_points - 1) as f64;
                            let target_times: Vec<f64> = (0..requested_points)
                                .map(|i| t0 + step * i as f64)
                                .collect();
                            let resampled =
                                traj.inner.sample_at(&target_times).map_err(to_py_err)?;
                            result.trajectory =
                                Some(crate::types::trajectory::Trajectory { inner: resampled });
                        }
                    }
                }

                results.push(Some(result));
                errors.push(None);
            }
            BatchItemResult::Err(e) => {
                results.push(None);
                errors.push(Some(e.to_string()));
            }
        }
    }

    Ok(BatchPropagationResult {
        results,
        errors,
        wall_time_ms: wall_time_ms as f64,
        success_count,
        failure_count,
    })
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(resample_trajectory, m)?)?;
    m.add_function(wrap_pyfunction!(trajectory_derived_quantities, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_native, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_jit, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_native_with_maneuvers, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_nbody_with_maneuvers, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_batch, m)?)?;
    m.add_function(wrap_pyfunction!(integrate_batch_heterogeneous, m)?)?;
    m.add_function(wrap_pyfunction!(propagate_batch_typed, m)?)?;
    m.add_function(wrap_pyfunction!(list_models, m)?)?;
    m.add_function(wrap_pyfunction!(validate_equations, m)?)?;
    Ok(())
}

/// Expected function names that `register` must export.
///
/// Later sessions will delete entries from this list as legacy bindings are
/// removed, so the test acts as a regression gate.
#[cfg(test)]
const EXPECTED_EXPORTS: &[&str] = &[
    "resample_trajectory",
    "trajectory_derived_quantities",
    "integrate_native",
    "integrate_jit",
    "integrate_nbody",
    "integrate_native_with_maneuvers",
    "integrate_nbody_with_maneuvers",
    "integrate_batch",
    "integrate_batch_heterogeneous",
    "propagate_batch_typed",
    "list_models",
    "validate_equations",
];

#[cfg(test)]
mod tests {
    use native_core::{
        bodies::BodyRegistry,
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        spice::SpiceBackend,
    };
    use pyo3::{
        prelude::*,
        types::{PyList, PyModule},
    };

    use super::{EXPECTED_EXPORTS, propagate_batch_typed, register};
    use crate::types::{
        context::PyContext,
        propagation_options::PyPropagationOptions,
        propagation_request::PyPropagationRequest,
        scenario_spec::{PyScenarioSpec, PySpacecraftSpec, PySpacecraftState},
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    fn test_context() -> PyContext {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        PyContext {
            inner: Context::new(spice, bodies),
        }
    }

    fn test_spacecraft(name: &str) -> PySpacecraftSpec {
        PySpacecraftSpec::from_parts(name.into(), 500.0, 10.0, 2.2, 1.2, None, None)
            .expect("spacecraft should build")
    }

    fn test_options(t_eval: Vec<f64>) -> PyPropagationOptions {
        PyPropagationOptions::new(t_eval, None, None, None, 0, 0.0, 0, true, 1.0e-12, 1.0e-12)
            .expect("options should build")
    }

    fn two_body_request() -> PyPropagationRequest {
        PyPropagationRequest::from_parts(
            PyScenarioSpec::from_parts(
                "two_body",
                Some(398600.4418),
                None,
                None,
                Some(vec!["earth".into()]),
                None,
                Some(0.0),
                Some("earth".into()),
                "J2000".into(),
                None,
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("two-body"),
            PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
            )
            .expect("state should build"),
            test_options(vec![0.0, 120.0, 240.0]),
        )
        .expect("request should build")
    }

    fn cr3bp_request() -> PyPropagationRequest {
        PyPropagationRequest::from_parts(
            PyScenarioSpec::from_parts(
                "cr3bp",
                None,
                Some("earth_moon".into()),
                None,
                None,
                None,
                None,
                None,
                "EM_ROT".into(),
                None,
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("cr3bp"),
            PySpacecraftState::from_parts(
                vec![0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
                "EM_ROT".into(),
                None,
            )
            .expect("state should build"),
            test_options(vec![0.0, 0.25, 0.5]),
        )
        .expect("request should build")
    }

    fn nbody_request(body_names: Vec<String>, central_body: &str) -> PyPropagationRequest {
        PyPropagationRequest::from_parts(
            PyScenarioSpec::from_parts(
                "nbody",
                None,
                None,
                None,
                Some(body_names),
                Some(0.0),
                Some(0.0),
                Some(central_body.into()),
                "J2000".into(),
                None,
                None,
            )
            .expect("scenario should build"),
            test_spacecraft("nbody"),
            PySpacecraftState::from_parts(
                vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                "J2000".into(),
                Some(0.0),
            )
            .expect("state should build"),
            test_options(vec![0.0, 60.0, 120.0]),
        )
        .expect("request should build")
    }

    #[test]
    fn register_exports_all_expected_functions() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_propagation").unwrap();
            register(&m.as_borrowed()).unwrap();
            for &name in EXPECTED_EXPORTS {
                assert!(
                    m.getattr(name).is_ok(),
                    "register() did not export expected function '{name}'"
                );
            }
        });
    }

    #[test]
    fn register_does_not_export_unexpected_functions() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_propagation_neg").unwrap();
            register(&m.as_borrowed()).unwrap();
            assert!(
                m.getattr("nonexistent_function_xyz").is_err(),
                "module should not have random attribute"
            );
        });
    }

    #[test]
    fn propagate_batch_typed_export_is_callable() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_batch_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let func = m.getattr("propagate_batch_typed").unwrap();
            assert!(
                func.is_callable(),
                "propagate_batch_typed should be callable"
            );
        });
    }

    #[test]
    fn legacy_scenario_batch_export_is_not_available() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_scenario_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let legacy_name = ["propagate", "scenario", "batch"].join("_");
            assert!(
                m.getattr(&legacy_name).is_err(),
                "legacy scenario-batch export should not be available"
            );
        });
    }

    #[test]
    fn propagate_batch_typed_runs_two_body_cr3bp_and_nbody_requests() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![
                Py::new(py, two_body_request()).unwrap(),
                Py::new(py, cr3bp_request()).unwrap(),
                Py::new(
                    py,
                    nbody_request(vec!["earth".into(), "moon".into(), "sun".into()], "earth"),
                )
                .unwrap(),
            ];
            let list = PyList::new(py, &requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("typed batch should run");

            assert_eq!(result.success_count, 3);
            assert_eq!(result.failure_count, 0);
            assert!(result.results.iter().all(Option::is_some));
            assert!(result.errors.iter().all(Option::is_none));
        });
    }

    #[test]
    fn propagate_batch_typed_preserves_per_item_failures() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let requests = vec![
                Py::new(py, two_body_request()).unwrap(),
                Py::new(
                    py,
                    nbody_request(
                        vec![
                            "earth".into(),
                            "moon".into(),
                            "definitely_not_a_body".into(),
                        ],
                        "earth",
                    ),
                )
                .unwrap(),
            ];
            let list = PyList::new(py, &requests).unwrap();

            let result =
                propagate_batch_typed(py, &list, &ctx, Some(1)).expect("batch call should succeed");

            assert_eq!(result.success_count, 1);
            assert_eq!(result.failure_count, 1);
            assert!(result.results[0].is_some());
            assert!(result.results[1].is_none());
            assert!(
                result.errors[1]
                    .as_ref()
                    .is_some_and(|error| error.contains("definitely_not_a_body"))
            );
        });
    }
}
