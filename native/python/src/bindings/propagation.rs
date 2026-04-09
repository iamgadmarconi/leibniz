use std::sync::Arc;

use native_core::{
    context::Context,
    dynamics,
    dynamics::providers::ProviderBundleSpec,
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
    validation::Validatable,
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
            build_nbody_provider_bundle, build_provider_bundle, build_provider_bundle_from_spice,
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

    let request = PropagationRequest::from_model_spec_unvalidated(
        model_spec,
        PropagationParams {
            y0: y0_vec,
            t_eval: t_vec,
            integrator: integrator.config,
            perturbations: perturbation_configs,
            providers,
            event: event.into_native_config(),
            diagnostics: diag.into_options(),
            burns: Vec::new(),
            event_context: EventContext::default(),
        },
    )
    .map_err(to_py_err)?;
    let validated = Validatable::validate(request).map_err(to_py_err)?;
    let result = py
        .detach(move || PropagationService::run(validated))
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
        build_provider_bundle(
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
    let validated = Validatable::validate(request).map_err(to_py_err)?;
    let result = py
        .detach(move || PropagationService::run(validated))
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
            providers,
            event: event.into_native_config(),
            diagnostics: diag.into_options(),
            burns: Vec::new(),
            event_context: EventContext::default(),
        },
    )
    .map_err(to_py_err)?;
    let validated = Validatable::validate(request).map_err(to_py_err)?;
    let result = py
        .detach(move || PropagationService::run(validated))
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
    use native_core::propagation::request::PropagationModel;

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
            PropagationRequest {
                model: PropagationModel::Spec(model_spec.clone()),
                spacecraft: None,
                initial_state: None,
                y0,
                t_eval: t_vec.clone(),
                integrator: integrator.config,
                perturbations: Vec::new(),
                providers: ProviderBundleSpec::default(),
                event: None,
                event_options: EventOptions::default(),
                diagnostics: DiagnosticsOptions::default(),
                burns: Vec::new(),
                event_context: EventContext::default(),
                epoch_et: None,
                central_body: None,
            }
        })
        .collect();

    let batch_response = py
        .detach(move || BatchPropagationService::run_with_parallelism(requests, max_threads))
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
                providers,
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

        PropagationRequest::from_model_spec_unvalidated(
            model_spec,
            PropagationParams {
                y0: y0_vec,
                t_eval: t_vec,
                integrator: integrator_config,
                perturbations: perturbation_configs,
                providers,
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
        .detach(move || BatchPropagationService::run_with_parallelism(rust_requests, max_threads))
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

    for item in requests.iter() {
        let req: PyRef<'_, PyPropagationRequest> = item.extract()?;
        rust_requests.push(req.to_core_request(py, ctx)?);
    }

    let batch_response = py
        .detach(move || BatchPropagationService::run_with_parallelism(rust_requests, max_threads))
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
// propagate_scenario_batch — high-level scenario-driven batch propagation
// ---------------------------------------------------------------------------

#[pyfunction]
#[pyo3(signature = (scenario, spacecraft_list, time_span, num_points, ctx, integrator = None, diagnostics = None))]
#[expect(clippy::too_many_arguments)]
fn propagate_scenario_batch<'py>(
    py: Python<'py>,
    scenario: &crate::types::scenario_spec::PyScenarioSpec,
    spacecraft_list: Vec<crate::types::scenario_spec::PySpacecraftSpec>,
    time_span: (f64, f64),
    num_points: usize,
    ctx: &crate::types::context::PyContext,
    integrator: Option<crate::types::integrator::Integrator>,
    diagnostics: Option<crate::types::propagation_options::DiagnosticsConfig>,
) -> PyResult<BatchPropagationResult> {
    use crate::types::{
        perturbation::build_perturbations_from_dict,
        propagation_options::DiagnosticsConfig,
        propagation_request::{Cr3bpModel, TwoBodyModel},
    };

    let t_eval: Vec<f64> = if num_points < 2 {
        vec![time_span.0]
    } else {
        let step = (time_span.1 - time_span.0) / (num_points - 1) as f64;
        (0..num_points)
            .map(|i| time_span.0 + step * i as f64)
            .collect()
    };

    let integrator_cfg = integrator.map(|i| i.config).unwrap_or_else(|| {
        IntegratorConfig::from_method_str("dop853", 4, 1e-12, 1e-12, 1e300, 1e-15, 10_000_000)
            .expect("default integrator config should always be valid")
    });

    let diag_opts = diagnostics
        .as_ref()
        .map(DiagnosticsConfig::to_options)
        .unwrap_or_else(|| DiagnosticsOptions {
            return_accel_diagnostics: false,
            max_points: DEFAULT_DIAG_MAX_POINTS,
        });

    // Build model spec (shared across all spacecraft).
    let dynamics_type = scenario.dynamics_type.as_str();

    // For N-body, pre-build ephemeris once.
    let shared_nbody = if dynamics_type == "nbody" {
        let central = scenario.central_body.as_deref().ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("N-body dynamics requires a central body")
        })?;
        let epoch = scenario.nbody_epoch.or(scenario.epoch_et).ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err("N-body dynamics requires an epoch")
        })?;
        let name_refs: Vec<&str> = scenario.body_names.iter().map(|s| s.as_str()).collect();
        let data = dynamics::build_nbody_ephemeris_from_registry(
            &name_refs,
            central,
            epoch,
            time_span.0,
            time_span.1,
            256,
            8192,
            1.0,
            &ctx.inner,
        )
        .map_err(to_py_err)?;
        Some(data)
    } else {
        None
    };

    // For CR3BP, resolve system info for post-processing.
    let cr3bp_info = if dynamics_type == "cr3bp" {
        scenario
            .cr3bp_system
            .as_ref()
            .map(|sys| native_core::cr3bp::systems::named_system(sys).map_err(to_py_err))
            .transpose()?
    } else {
        None
    };

    // Build one PropagationRequest per spacecraft.
    let mut rust_requests: Vec<PropagationRequest> = Vec::with_capacity(spacecraft_list.len());

    for sc in &spacecraft_list {
        let legacy_y0 = sc.legacy_y0()?.to_vec();

        // Build perturbations for this spacecraft.
        let perturbation_configs = if let Some(pdict) = scenario.perturbations_dict(py) {
            build_perturbations_from_dict(&pdict, sc.cd, sc.area_m2, sc.mass_kg, sc.cr, ctx)?
        } else {
            Vec::new()
        };

        // Convert burns.
        let body_names_ref = if dynamics_type == "nbody" {
            Some(scenario.body_names.as_slice())
        } else {
            None
        };
        let burn_specs: Vec<native_core::maneuvers::types::ImpulsiveBurnSpec> = sc
            .burns
            .iter()
            .map(|b| b.to_core_spec(body_names_ref))
            .collect::<PyResult<Vec<_>>>()?;

        let event = NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default());
        let event_context = EventContext::default();

        let request = match dynamics_type {
            "two_body" => {
                let mu = scenario.mu.ok_or_else(|| {
                    pyo3::exceptions::PyValueError::new_err("two_body requires mu")
                })?;
                let model_spec = TwoBodyModel { mu }.to_model_spec();

                // Resolve providers for perturbations if needed.
                let providers = if let (Some(cb_name), Some(et)) =
                    (scenario.central_body.as_deref(), scenario.epoch_et)
                {
                    if !perturbation_configs.is_empty() && !t_eval.is_empty() {
                        let body = ctx.inner.bodies().get(cb_name).ok_or_else(|| {
                            pyo3::exceptions::PyValueError::new_err(format!(
                                "Unknown central body '{cb_name}'"
                            ))
                        })?;
                        let spice_id = body.naif_id.to_string();
                        build_provider_bundle_from_spice(
                            &spice_id,
                            et,
                            t_eval[0],
                            *t_eval.last().unwrap(),
                            ctx.inner.spice(),
                        )?
                    } else {
                        ProviderBundleSpec::default()
                    }
                } else {
                    ProviderBundleSpec::default()
                };

                PropagationRequest::from_model_spec_unvalidated(
                    model_spec,
                    PropagationParams {
                        y0: legacy_y0.clone(),
                        t_eval: t_eval.clone(),
                        integrator: integrator_cfg.clone(),
                        perturbations: perturbation_configs,
                        providers,
                        event: event.clone(),
                        diagnostics: diag_opts.clone(),
                        burns: burn_specs,
                        event_context: event_context.clone(),
                    },
                )
                .map_err(to_py_err)?
            }
            "cr3bp" => {
                let mu = if let Some(mu) = scenario.cr3bp_mu {
                    mu
                } else if let Some(sys) = &scenario.cr3bp_system {
                    native_core::cr3bp::systems::named_system(sys)
                        .map_err(to_py_err)?
                        .mu
                } else {
                    return Err(pyo3::exceptions::PyValueError::new_err(
                        "CR3BP requires system or mu",
                    ));
                };
                let model_spec = Cr3bpModel { mu }.to_model_spec();

                PropagationRequest::from_model_spec_unvalidated(
                    model_spec,
                    PropagationParams {
                        y0: legacy_y0.clone(),
                        t_eval: t_eval.clone(),
                        integrator: integrator_cfg.clone(),
                        perturbations: perturbation_configs,
                        providers: ProviderBundleSpec::default(),
                        event: event.clone(),
                        diagnostics: diag_opts.clone(),
                        burns: burn_specs,
                        event_context: event_context.clone(),
                    },
                )
                .map_err(to_py_err)?
            }
            "nbody" => {
                let data = shared_nbody.as_ref().expect("nbody data was pre-built");
                let n_samples = data.sample_times_rel.len();
                let positions_arc = Arc::<[f64]>::from(data.third_body_positions_flat.as_slice());
                let sample_times_arc = Arc::<[f64]>::from(data.sample_times_rel.as_slice());
                let all_positions_arc = Arc::<[f64]>::from(data.all_positions_flat.as_slice());
                let provider_n_bodies = data.all_n_bodies;

                let providers = build_nbody_provider_bundle(
                    all_positions_arc,
                    sample_times_arc.clone(),
                    n_samples,
                    provider_n_bodies,
                    data.sun_body_index,
                    data.central_body_index,
                    None,
                    None,
                )?;

                PropagationRequest::from_nbody_inputs_unvalidated(
                    NBodyInputs {
                        central_mu: data.central_mu,
                        mus: data.third_body_mus.clone(),
                        positions: positions_arc,
                        sample_times: sample_times_arc,
                    },
                    PropagationParams {
                        y0: legacy_y0.clone(),
                        t_eval: t_eval.clone(),
                        integrator: integrator_cfg.clone(),
                        perturbations: perturbation_configs,
                        providers,
                        event: event.clone(),
                        diagnostics: diag_opts.clone(),
                        burns: burn_specs,
                        event_context: event_context.clone(),
                    },
                )
                .map_err(to_py_err)?
            }
            other => {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "unsupported dynamics_type '{other}'"
                )));
            }
        };

        let mut req = request;
        req.epoch_et = scenario.epoch_et;
        req.central_body = scenario.central_body.clone();
        rust_requests.push(req);
    }

    // Run batch propagation (releases GIL).
    let batch_response = py
        .detach(move || BatchPropagationService::run_with_parallelism(rust_requests, None))
        .map_err(to_py_err)?;

    let wall_time_ms = batch_response.wall_time_ms;
    let success_count = batch_response.success_count();
    let failure_count = batch_response.failure_count();

    // Post-process results.
    let mut results = Vec::with_capacity(batch_response.results.len());
    let mut errors = Vec::with_capacity(batch_response.results.len());

    for (idx, item) in batch_response.results.into_iter().enumerate() {
        match item {
            BatchItemResult::Ok(resp) => {
                let has_burns = spacecraft_list.get(idx).is_some_and(|sc| sc.has_burns());
                let mut result = PropagationResult::from_response(resp);

                // CR3BP body tagging.
                if let Some(ref info) = cr3bp_info {
                    if let Some(ref mut traj) = result.trajectory {
                        let tagged = traj.inner.clone().with_origin(
                            native_core::trajectory::FrameOrigin::SystemBarycenter {
                                primary: info.primary.to_string(),
                                secondary: info.secondary.to_string(),
                            },
                        );
                        traj.inner = tagged;
                    }
                }

                // Resample if burns changed the point count.
                let needs_resample = has_burns && !result.resolved_maneuver_epochs.is_empty();
                if needs_resample {
                    if let Some(ref traj) = result.trajectory {
                        if traj.inner.n_points() != num_points && num_points >= 2 {
                            let times = traj.inner.times();
                            let t0 = times[0];
                            let t1 = times[times.len() - 1];
                            let step = (t1 - t0) / (num_points - 1) as f64;
                            let target_times: Vec<f64> =
                                (0..num_points).map(|i| t0 + step * i as f64).collect();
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
    m.add_function(wrap_pyfunction!(propagate_scenario_batch, m)?)?;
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
    "propagate_scenario_batch",
    "list_models",
    "validate_equations",
];

#[cfg(test)]
mod tests {
    use pyo3::{prelude::*, types::PyModule};

    use super::{EXPECTED_EXPORTS, register};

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
    fn propagate_scenario_batch_export_is_callable() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_scenario_export").unwrap();
            register(&m.as_borrowed()).unwrap();
            let func = m.getattr("propagate_scenario_batch").unwrap();
            assert!(
                func.is_callable(),
                "propagate_scenario_batch should be callable"
            );
        });
    }
}
