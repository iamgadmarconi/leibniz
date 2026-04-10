use std::{cmp::Ordering, collections::HashMap, sync::Arc};

use native_core::{
    errors::{LeibnizError, LeibnizResult},
    numerics::math::norm3,
    optimization::{SqpOptions, de::DeOptions, mbh::MbhOptions},
    transfers::{
        LambertPorkchopRequest, LambertRequest, LambertService, LambertSpec, MultiRevBranch,
        TransferPath,
        flyby::{arrival_delta_v, departure_delta_v, unpowered_flyby},
        kepler::{
            ic2par_ta, par2ic, propagate_keplerian_elements, true_anomaly_to_eccentric_anomaly,
        },
        mga::{
            BodyEphemerisTable, EnumerationConfig, MgaAlgorithmKind, MgaAlgorithmOptions,
            MgaConstraintDefinition, MgaCustomTargetSpec, MgaFamilySearchOptions, MgaMissionMode,
            MgaOptimizeOptions, MgaProblemDefinition, MgaResult, MgaStateProvider,
            MgaTrajectoryModel, MgaVariableBounds, SequenceSpec, SharedStateProvider,
            advanced::MgaKernelProblem, enumerate_sequences, optimize_problem_with_provider,
            propagation::sample_two_body_segment,
        },
        tisserand::{TisserandBodySpec, compute_multi_body_grids},
    },
    units::AltitudeKm,
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use crate::{
    bindings::{
        body_ephemeris::py_dict_to_body_ephemeris_table, common::to_py_err,
        py_arrays::flat_to_pyarray2,
    },
    types::{
        context::PyContext,
        transfer::{
            DeltaVResult, FlybyResult, KeplerArcSample, LambertSolution, LambertTransferSolution,
            MgaDecisionVector, MgaGlobalResult, MgaLeg, MgaOptimizeResult, MgaPropagationResult,
            MgaSequenceEnumResult, MgaSolution, MgaSolutionFlyby, PorkchopResult,
            TisserandBodyGrid, TisserandContour,
        },
    },
};

fn read_vec3(label: &str, values: PyReadonlyArray1<'_, f64>) -> PyResult<[f64; 3]> {
    let slice = values.as_slice()?;
    if slice.len() != 3 {
        return Err(PyValueError::new_err(format!(
            "{label} must have exactly 3 elements"
        )));
    }
    Ok([slice[0], slice[1], slice[2]])
}

fn read_state_samples(label: &str, values: PyReadonlyArray2<'_, f64>) -> PyResult<Vec<[f64; 6]>> {
    let arr = values.as_array();
    let shape = arr.shape();
    if shape.len() != 2 || shape[1] != 6 {
        return Err(PyValueError::new_err(format!(
            "{label} must have shape (n, 6)"
        )));
    }
    if shape[0] == 0 {
        return Err(PyValueError::new_err(format!(
            "{label} must contain at least one row"
        )));
    }
    let mut out = Vec::with_capacity(shape[0]);
    for row in arr.outer_iter() {
        let mut sample = [0.0_f64; 6];
        for (idx, value) in row.iter().copied().enumerate() {
            if !value.is_finite() {
                return Err(PyValueError::new_err(format!(
                    "{label} must contain only finite values"
                )));
            }
            sample[idx] = value;
        }
        out.push(sample);
    }
    Ok(out)
}

fn read_state_vec6(label: &str, values: &[f64]) -> PyResult<[f64; 6]> {
    if values.len() != 6 {
        return Err(PyValueError::new_err(format!(
            "{label} must have exactly 6 elements"
        )));
    }
    let mut out = [0.0_f64; 6];
    for (idx, value) in values.iter().copied().enumerate() {
        if !value.is_finite() {
            return Err(PyValueError::new_err(format!(
                "{label} must contain only finite values"
            )));
        }
        out[idx] = value;
    }
    Ok(out)
}

fn normalize_body_id(value: &str) -> String {
    value.trim().to_ascii_lowercase()
}

fn extract_optional_f64(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<f64>> {
    match dict.get_item(key)? {
        Some(value) if value.is_none() => Ok(None),
        Some(value) => Ok(Some(value.extract()?)),
        None => Ok(None),
    }
}

fn extract_optional_vec_f64(dict: &Bound<'_, PyDict>, key: &str) -> PyResult<Option<Vec<f64>>> {
    match dict.get_item(key)? {
        Some(value) if value.is_none() => Ok(None),
        Some(value) => Ok(Some(value.extract()?)),
        None => Ok(None),
    }
}

fn sequence_from_names(
    sequence: Vec<String>,
    ephemeris: &[BodyEphemerisTable],
    custom_target: Option<&PyCustomTargetState>,
) -> PyResult<(SequenceSpec, Vec<String>)> {
    let normalized: Vec<String> = sequence
        .into_iter()
        .map(|body| normalize_body_id(&body))
        .collect();
    if normalized.len() < 2 {
        return Err(PyValueError::new_err(
            "sequence must have at least 2 bodies",
        ));
    }

    let mut index_by_body = HashMap::with_capacity(ephemeris.len());
    for (idx, table) in ephemeris.iter().enumerate() {
        index_by_body.insert(normalize_body_id(&table.body_id), idx);
    }
    if let Some(custom_target) = custom_target {
        index_by_body.insert(custom_target.spec.body_id.clone(), custom_target.body_index);
        index_by_body.insert("custom_target".to_string(), custom_target.body_index);
    }

    let mut body_indices = Vec::with_capacity(normalized.len());
    for body in &normalized {
        let idx = index_by_body.get(body).copied().ok_or_else(|| {
            PyValueError::new_err(format!(
                "sequence body '{body}' missing from ephemeris tables"
            ))
        })?;
        body_indices.push(idx);
    }

    Ok((SequenceSpec { body_indices }, normalized))
}

fn sequence_from_indices(
    body_indices: Vec<usize>,
    ephemeris: &[BodyEphemerisTable],
    custom_target: Option<&PyCustomTargetState>,
) -> PyResult<(SequenceSpec, Vec<String>)> {
    if body_indices.len() < 2 {
        return Err(PyValueError::new_err(
            "sequence must have at least 2 bodies",
        ));
    }

    let mut body_ids = Vec::with_capacity(body_indices.len());
    for &idx in &body_indices {
        if let Some(table) = ephemeris.get(idx) {
            body_ids.push(normalize_body_id(&table.body_id));
            continue;
        }
        if let Some(custom_target) = custom_target
            && idx == custom_target.body_index
        {
            body_ids.push(custom_target.spec.body_id.clone());
            continue;
        }
        return Err(PyValueError::new_err(format!(
            "sequence body index {idx} is out of range"
        )));
    }

    Ok((SequenceSpec { body_indices }, body_ids))
}

#[derive(Debug, Clone)]
struct PyExactStateProvider {
    bodies: Vec<BodyEphemerisTable>,
    custom_target: Option<PyCustomTargetState>,
}

#[derive(Debug, Clone)]
struct CustomTargetOrbit {
    epoch: f64,
    keplerian: [f64; 6],
}

impl CustomTargetOrbit {
    fn state_at(&self, et: f64) -> [f64; 6] {
        const AU_KM: f64 = 149_597_870.66;
        const MU_SUN: f64 = 1.327_124_28e11;
        const DEG2RAD: f64 = std::f64::consts::PI / 180.0;

        let a_km = self.keplerian[0] * AU_KM;
        let e = self.keplerian[1];
        let i = self.keplerian[2] * DEG2RAD;
        let raan = self.keplerian[3] * DEG2RAD;
        let aop = self.keplerian[4] * DEG2RAD;
        let mean_anomaly_0 = self.keplerian[5] * DEG2RAD;
        let dt = et - self.epoch;

        let (r, v) =
            propagate_keplerian_elements(a_km, e, i, raan, aop, mean_anomaly_0, dt, MU_SUN);
        [r[0], r[1], r[2], v[0], v[1], v[2]]
    }
}

#[derive(Debug, Clone)]
struct PyCustomTargetState {
    spec: MgaCustomTargetSpec,
    orbit: CustomTargetOrbit,
    body_index: usize,
}

impl PyExactStateProvider {
    fn new(bodies: Vec<BodyEphemerisTable>, custom_target: Option<PyCustomTargetState>) -> Self {
        Self {
            bodies,
            custom_target,
        }
    }

    fn has_tabulated_state(body: &BodyEphemerisTable) -> bool {
        let n = body.times.len();
        n > 0 && body.positions.len() == n * 3 && body.velocities.len() == n * 3
    }
}

impl MgaStateProvider for PyExactStateProvider {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        self.bodies
            .get(idx)
            .ok_or_else(|| LeibnizError::validation(format!("body index {idx} is out of range")))
    }

    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]> {
        if let Some(custom_target) = &self.custom_target
            && idx == custom_target.body_index
        {
            return Ok(custom_target.orbit.state_at(et));
        }

        let body = self.body(idx)?;
        if Self::has_tabulated_state(body) {
            return Ok(body.state_at(et));
        }

        let body_id = body.body_id.clone();
        Python::attach(|py| -> LeibnizResult<[f64; 6]> {
            let astro = PyModule::import(py, "leibniz.astro")
                .map_err(|e| LeibnizError::External(Box::new(e)))?;
            let raw = astro
                .getattr("get_body_state")
                .map_err(|e| LeibnizError::External(Box::new(e)))?
                .call1((body_id.as_str(), et))
                .map_err(|e| LeibnizError::External(Box::new(e)))?;
            let values = raw
                .extract::<Vec<f64>>()
                .map_err(|e| LeibnizError::External(Box::new(e)))?;
            if values.len() != 6 || values.iter().any(|value| !value.is_finite()) {
                return Err(LeibnizError::validation(
                    "get_body_state() must return 6 finite values",
                ));
            }
            Ok([
                values[0], values[1], values[2], values[3], values[4], values[5],
            ])
        })
    }
}

fn seconds_bounds_from_days(bounds_days: [f64; 2]) -> [f64; 2] {
    [bounds_days[0] * 86_400.0, bounds_days[1] * 86_400.0]
}

fn build_mga_solution(
    result: &MgaResult,
    sequence_body_ids: &[String],
    ephemeris: &[BodyEphemerisTable],
    feasible: bool,
) -> MgaSolution {
    let is_mgadsm = matches!(result.trajectory_model, MgaTrajectoryModel::Mgadsm);

    let tof_days: Vec<f64> = result
        .decision
        .tof
        .iter()
        .map(|tof| tof.raw() / 86_400.0)
        .collect();
    let total_tof_days = tof_days.iter().sum::<f64>();

    let decision = if is_mgadsm {
        MgaDecisionVector {
            t0: Some(result.decision.t0.raw()),
            launch_vinf: Some(result.decision.launch_vinf.raw()),
            launch_dir_u: Some(result.decision.launch_dir_u),
            launch_dir_v: Some(result.decision.launch_dir_v),
            tof_days: tof_days.clone(),
            alpha: Some(result.decision.alpha.clone()),
            periapsis_radius_km: Some(result.decision.rp.iter().map(|v| v.raw()).collect()),
            gamma_rad: Some(result.decision.gamma.clone()),
        }
    } else {
        MgaDecisionVector {
            t0: Some(result.decision.t0.raw()),
            launch_vinf: None,
            launch_dir_u: None,
            launch_dir_v: None,
            tof_days: tof_days.clone(),
            alpha: None,
            periapsis_radius_km: None,
            gamma_rad: None,
        }
    };

    let legs: Vec<MgaLeg> = result
        .legs
        .iter()
        .enumerate()
        .map(|(idx, leg)| {
            let (dsm_epoch, alpha, dsm_state_pre, dsm_state_post, dsm_delta_v) = if is_mgadsm {
                (
                    Some(leg.dsm_epoch),
                    Some(leg.alpha),
                    Some(leg.dsm_state_pre.to_vec()),
                    Some(leg.dsm_state_post.to_vec()),
                    Some(leg.dsm_delta_v.to_vec()),
                )
            } else {
                (None, None, None, None, None)
            };
            MgaLeg {
                departure_body: sequence_body_ids.get(idx).cloned().unwrap_or_default(),
                arrival_body: sequence_body_ids.get(idx + 1).cloned().unwrap_or_default(),
                departure_epoch: leg.departure_epoch,
                arrival_epoch: leg.arrival_epoch,
                dsm_epoch,
                alpha,
                dsm_state_pre,
                dsm_state_post,
                dsm_delta_v,
                tof_days: leg.tof_seconds / 86_400.0,
                revolutions: leg.family.revolutions,
                path: leg.family.path.as_str().to_owned(),
                branch: leg.family.branch.as_str().to_owned(),
                departure_state: leg.departure_state.to_vec(),
                arrival_state: leg.arrival_state.to_vec(),
                v_inf_dep: leg.v_inf_dep.to_vec(),
                v_inf_arr: leg.v_inf_arr.to_vec(),
                v_inf_dep_mag: norm3(leg.v_inf_dep),
                v_inf_arr_mag: norm3(leg.v_inf_arr),
                dsm_dv: leg.dsm_dv_mag,
                feasible: leg.feasible,
            }
        })
        .collect();

    let flybys: Vec<MgaSolutionFlyby> = result
        .flybys
        .iter()
        .enumerate()
        .map(|(idx, flyby)| {
            let fallback_body = ephemeris
                .get(flyby.body_index)
                .map(|body| normalize_body_id(&body.body_id))
                .unwrap_or_default();
            let body_id = sequence_body_ids
                .get(idx + 1)
                .cloned()
                .unwrap_or(fallback_body);
            let periapsis_altitude = ephemeris
                .get(flyby.body_index)
                .map(|body| flyby.periapsis_radius - body.radius_km);
            let gamma_rad = if is_mgadsm { Some(flyby.gamma) } else { None };
            MgaSolutionFlyby {
                body: body_id,
                body_index: flyby.body_index,
                epoch: flyby.epoch,
                body_state: flyby.body_state.to_vec(),
                v_inf_in: flyby.v_inf_in.to_vec(),
                v_inf_out: flyby.v_inf_out.to_vec(),
                v_inf_in_mag: norm3(flyby.v_inf_in),
                v_inf_out_mag: norm3(flyby.v_inf_out),
                periapsis_radius_km: flyby.periapsis_radius,
                periapsis_altitude_km: periapsis_altitude,
                gamma_rad,
                delta_v: flyby.delta_v,
                turning_angle_rad: flyby.turning_angle,
                turning_angle_deg: flyby.turning_angle.to_degrees(),
                eccentricity: flyby.eccentricity,
                semi_major_axis_km: flyby.semi_major_axis,
                impact_parameter_km: flyby.impact_parameter,
                feasible: flyby.feasible,
            }
        })
        .collect();

    MgaSolution {
        trajectory_model: result.trajectory_model.as_str().to_owned(),
        mission_mode: result.mission_mode.as_str().to_owned(),
        feasible,
        total_dv: result.total_dv,
        onboard_dv: result.onboard_dv,
        departure_dv: result.departure_dv,
        arrival_dv: result.arrival_dv,
        total_dsm_dv: result.total_dsm_dv,
        launch_vinf: result.launch_vinf,
        c3_departure: result.c3_departure,
        v_inf_arrival: result.v_inf_arrival,
        launch_epoch: result.t0,
        tof_days,
        total_tof_days,
        encounter_epochs: Some(result.encounter_epochs.clone()),
        decision,
        legs,
        flybys,
        departure_state: result.departure_state.to_vec(),
        arrival_state: result.arrival_state.to_vec(),
    }
}

#[pyfunction]
#[pyo3(signature = (r1, r2, tof_seconds, mu, revolutions = 0, prograde = true, path = "short", branch = "right"))]
fn solve_lambert<'py>(
    py: Python<'py>,
    r1: PyReadonlyArray1<'py, f64>,
    r2: PyReadonlyArray1<'py, f64>,
    tof_seconds: f64,
    mu: f64,
    revolutions: usize,
    prograde: bool,
    path: &str,
    branch: &str,
) -> PyResult<LambertSolution> {
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = LambertRequest::from_spec(LambertSpec {
        r1: read_vec3("r1", r1)?,
        r2: read_vec3("r2", r2)?,
        tof_seconds,
        revolutions,
        mu,
        prograde,
        path,
        branch,
    })
    .map_err(to_py_err)?;
    let solution = py
        .detach(move || LambertService::solve(request))
        .map_err(to_py_err)?;

    Ok(LambertSolution {
        v1: solution.v1,
        v2: solution.v2,
        extremal_distances: solution.extremal_distances,
        solver: solution.solver.as_str().to_owned(),
        prograde,
        path: path.as_str().to_owned(),
        branch: branch.as_str().to_owned(),
        revolutions,
    })
}

#[pyfunction]
#[pyo3(signature = (
    departure_body,
    arrival_body,
    departure_et,
    arrival_et,
    *,
    central_body = None,
    revolutions = 0,
    prograde = true,
    path = "short",
    branch = "right",
    ctx,
))]
fn solve_lambert_transfer(
    py: Python<'_>,
    departure_body: &str,
    arrival_body: &str,
    departure_et: f64,
    arrival_et: f64,
    central_body: Option<&str>,
    revolutions: usize,
    prograde: bool,
    path: &str,
    branch: &str,
    ctx: &PyContext,
) -> PyResult<LambertTransferSolution> {
    let ctx = ctx.inner;
    let registry = ctx.bodies();

    let cb_name = match central_body {
        Some(name) => name.to_owned(),
        None => registry.infer_central_body(departure_body, arrival_body),
    };

    let dep = registry.get(departure_body).ok_or_else(|| {
        PyValueError::new_err(format!(
            "departure body '{departure_body}' not found in registry"
        ))
    })?;
    let arr = registry.get(arrival_body).ok_or_else(|| {
        PyValueError::new_err(format!(
            "arrival body '{arrival_body}' not found in registry"
        ))
    })?;
    let cb = registry.get(&cb_name).ok_or_else(|| {
        PyValueError::new_err(format!("central body '{cb_name}' not found in registry"))
    })?;

    let dep_state = dep
        .state_at(departure_et, cb, "ECLIPJ2000", &ctx)
        .map_err(to_py_err)?;
    let arr_state = arr
        .state_at(arrival_et, cb, "ECLIPJ2000", &ctx)
        .map_err(to_py_err)?;

    let tof_seconds = arrival_et - departure_et;
    let mu = cb.mu_km3_s2;

    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;

    let request = LambertRequest::from_spec(LambertSpec {
        r1: [dep_state[0], dep_state[1], dep_state[2]],
        r2: [arr_state[0], arr_state[1], arr_state[2]],
        tof_seconds,
        revolutions,
        mu,
        prograde,
        path,
        branch,
    })
    .map_err(to_py_err)?;
    let solution = py
        .detach(move || LambertService::solve(request))
        .map_err(to_py_err)?;

    Ok(LambertTransferSolution {
        v1: solution.v1,
        v2: solution.v2,
        extremal_distances: solution.extremal_distances,
        solver: solution.solver.as_str().to_owned(),
        prograde,
        path: path.as_str().to_owned(),
        branch: branch.as_str().to_owned(),
        revolutions,
        departure_state: dep_state,
        arrival_state: arr_state,
        mu,
        central_body: cb_name,
    })
}

#[pyfunction]
#[pyo3(signature = (
    departure_body,
    arrival_body,
    departure_epochs,
    arrival_epochs,
    *,
    central_body = None,
    revolutions = 0,
    prograde = true,
    path = "short",
    branch = "right",
    ctx,
))]
fn solve_porkchop_transfer<'py>(
    py: Python<'py>,
    departure_body: &str,
    arrival_body: &str,
    departure_epochs: PyReadonlyArray1<'py, f64>,
    arrival_epochs: PyReadonlyArray1<'py, f64>,
    central_body: Option<&str>,
    revolutions: usize,
    prograde: bool,
    path: &str,
    branch: &str,
    ctx: &PyContext,
) -> PyResult<PorkchopResult> {
    let ctx = ctx.inner;
    let registry = ctx.bodies();

    let cb_name = match central_body {
        Some(name) => name.to_owned(),
        None => registry.infer_central_body(departure_body, arrival_body),
    };

    let dep = registry.get(departure_body).ok_or_else(|| {
        PyValueError::new_err(format!(
            "departure body '{departure_body}' not found in registry"
        ))
    })?;
    let arr = registry.get(arrival_body).ok_or_else(|| {
        PyValueError::new_err(format!(
            "arrival body '{arrival_body}' not found in registry"
        ))
    })?;
    let cb = registry.get(&cb_name).ok_or_else(|| {
        PyValueError::new_err(format!("central body '{cb_name}' not found in registry"))
    })?;

    let deps_slice = departure_epochs.as_slice()?;
    let arrs_slice = arrival_epochs.as_slice()?;

    let dep_states = dep
        .states_at(deps_slice, cb, "ECLIPJ2000", &ctx)
        .map_err(to_py_err)?;
    let arr_states = arr
        .states_at(arrs_slice, cb, "ECLIPJ2000", &ctx)
        .map_err(to_py_err)?;

    let mu = cb.mu_km3_s2;

    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;

    let request = LambertPorkchopRequest {
        departure_states: dep_states,
        arrival_states: arr_states,
        departures: deps_slice.to_vec(),
        arrivals: arrs_slice.to_vec(),
        mu,
        revolutions,
        prograde,
        path,
        branch,
    };
    let solution = py
        .detach(move || native_core::transfers::lambert::porkchop::solve_porkchop(request))
        .map_err(to_py_err)?;

    Ok(PorkchopResult {
        c3_departure_flat: solution.c3_departure_grid,
        v_inf_arrival_flat: solution.v_inf_arrival_grid,
        tof_days_flat: solution.tof_days_grid,
        n_departures: solution.n_departures,
        n_arrivals: solution.n_arrivals,
        feasible_count: solution.feasible_count,
        best_departure_index: solution.best_departure_index,
        best_arrival_index: solution.best_arrival_index,
        best_c3_departure: solution.best_c3_departure,
        best_v_inf_arrival: solution.best_v_inf_arrival,
        best_tof_days: solution.best_tof_days,
    })
}

#[pyfunction]
#[pyo3(signature = (v_inf_in, body, *, periapsis_radius_km = None, beta = 0.0, ctx))]
fn compute_flyby_transfer<'py>(
    _py: Python<'py>,
    v_inf_in: PyReadonlyArray1<'py, f64>,
    body: &str,
    periapsis_radius_km: Option<f64>,
    beta: f64,
    ctx: &PyContext,
) -> PyResult<FlybyResult> {
    let ctx = ctx.inner;
    let registry = ctx.bodies();
    let body_data = registry
        .get(body)
        .ok_or_else(|| PyValueError::new_err(format!("body '{body}' not found in registry")))?;

    let r_p = periapsis_radius_km.unwrap_or_else(|| body_data.min_flyby_radius_km());
    let mu = body_data.mu_km3_s2;

    let v_inf = read_vec3("v_inf_in", v_inf_in)?;
    let result = unpowered_flyby(v_inf, r_p, beta, mu).map_err(to_py_err)?;

    Ok(FlybyResult {
        v_inf_mag: norm3(v_inf),
        v_inf_out: result.v_inf_out,
        turning_angle_rad: result.turning_angle,
        turning_angle_deg: result.turning_angle.to_degrees(),
        eccentricity: result.eccentricity,
        semi_major_axis_km: result.semi_major_axis,
        periapsis_radius_km: result.periapsis_radius,
        impact_parameter_km: result.impact_parameter,
    })
}

#[pyfunction]
#[pyo3(signature = (body_names, v_inf_range, n_vinf, n_points, *, colors = None, ctx))]
fn compute_tisserand_grids_transfer<'py>(
    py: Python<'py>,
    body_names: Vec<String>,
    v_inf_range: [f64; 2],
    n_vinf: usize,
    n_points: usize,
    colors: Option<Vec<String>>,
    ctx: &PyContext,
) -> PyResult<Vec<TisserandBodyGrid>> {
    let ctx = ctx.inner;
    let registry = ctx.bodies();

    let mut body_specs = Vec::with_capacity(body_names.len());
    let mut body_colors = Vec::with_capacity(body_names.len());

    for (idx, name) in body_names.iter().enumerate() {
        let body_data = registry
            .get(name)
            .ok_or_else(|| PyValueError::new_err(format!("body '{name}' not found in registry")))?;

        if body_data.physical.semi_major_axis_km <= 0.0 {
            continue;
        }

        body_specs.push(TisserandBodySpec {
            body_id: body_data.key.clone(),
            semi_major_axis_km: body_data.physical.semi_major_axis_km,
            mu_body: body_data.mu_km3_s2,
            radius_km: body_data.radius_km,
        });

        let color = colors
            .as_ref()
            .and_then(|c| c.get(idx))
            .cloned()
            .unwrap_or_else(|| "#888888".to_owned());
        body_colors.push(color);
    }

    let grids =
        py.detach(move || compute_multi_body_grids(&body_specs, v_inf_range, n_vinf, n_points));

    let mut out = Vec::new();
    for (grid, color) in grids.iter().zip(body_colors.iter()) {
        let contours: Vec<TisserandContour> = grid
            .contour_lines
            .iter()
            .filter(|c| !c.r_p_au.is_empty())
            .map(|c| TisserandContour {
                v_inf: c.v_inf,
                r_p_au: c.r_p_au.clone(),
                r_a_au: c.r_a_au.clone(),
            })
            .collect();
        out.push(TisserandBodyGrid {
            body_id: grid.body_id.clone(),
            color: color.clone(),
            contours,
        });
    }
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (
    departure_states,
    arrival_states,
    departures,
    arrivals,
    mu,
    revolutions = 0,
    prograde = true,
    path = "short",
    branch = "right"
))]
fn solve_lambert_porkchop<'py>(
    py: Python<'py>,
    departure_states: PyReadonlyArray2<'py, f64>,
    arrival_states: PyReadonlyArray2<'py, f64>,
    departures: PyReadonlyArray1<'py, f64>,
    arrivals: PyReadonlyArray1<'py, f64>,
    mu: f64,
    revolutions: usize,
    prograde: bool,
    path: &str,
    branch: &str,
) -> PyResult<PorkchopResult> {
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = LambertPorkchopRequest {
        departure_states: read_state_samples("departure_states", departure_states)?,
        arrival_states: read_state_samples("arrival_states", arrival_states)?,
        departures: departures.as_array().iter().copied().collect(),
        arrivals: arrivals.as_array().iter().copied().collect(),
        mu,
        revolutions,
        prograde,
        path,
        branch,
    };
    let solution = py
        .detach(move || native_core::transfers::lambert::porkchop::solve_porkchop(request))
        .map_err(to_py_err)?;

    Ok(PorkchopResult {
        c3_departure_flat: solution.c3_departure_grid,
        v_inf_arrival_flat: solution.v_inf_arrival_grid,
        tof_days_flat: solution.tof_days_grid,
        n_departures: solution.n_departures,
        n_arrivals: solution.n_arrivals,
        feasible_count: solution.feasible_count,
        best_departure_index: solution.best_departure_index,
        best_arrival_index: solution.best_arrival_index,
        best_c3_departure: solution.best_c3_departure,
        best_v_inf_arrival: solution.best_v_inf_arrival,
        best_tof_days: solution.best_tof_days,
    })
}

/// Parse a list of body definition dicts from Python into Rust BodyEphemerisTable.
///
/// Each real-body dict must have: body_id (str), mu (float), radius_km (float),
/// soi_radius_km (float), and min_flyby_altitude_km (float). `times`,
/// `positions`, and `velocities` are optional table-sample fields for
/// precomputed body states.
fn parse_ephemeris_tables(py_list: &Bound<'_, PyList>) -> PyResult<Vec<BodyEphemerisTable>> {
    let mut tables = Vec::with_capacity(py_list.len());
    for item in py_list.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        tables.push(py_dict_to_body_ephemeris_table(d)?);
    }
    Ok(tables)
}

fn parse_custom_target(
    dict: &Bound<'_, PyDict>,
) -> PyResult<(MgaCustomTargetSpec, CustomTargetOrbit)> {
    let body_id: String = dict
        .get_item("body_id")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or_else(|| "custom_target".to_string());
    let epoch: f64 = dict
        .get_item("epoch")?
        .ok_or_else(|| PyValueError::new_err("custom_target missing 'epoch'"))?
        .extract()?;
    let keplerian_vec: Vec<f64> = dict
        .get_item("keplerian")?
        .ok_or_else(|| PyValueError::new_err("custom_target missing 'keplerian'"))?
        .extract()?;
    if keplerian_vec.len() != 6 {
        return Err(PyValueError::new_err(
            "custom_target.keplerian must have exactly 6 elements",
        ));
    }
    let mut keplerian = [0.0_f64; 6];
    for (idx, value) in keplerian_vec.into_iter().enumerate() {
        if !value.is_finite() {
            return Err(PyValueError::new_err(
                "custom_target.keplerian must contain only finite values",
            ));
        }
        keplerian[idx] = value;
    }
    let mu: f64 = dict
        .get_item("mu")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or(0.0);
    let radius_km: f64 = dict
        .get_item("radius_km")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or(0.0);
    let min_flyby_altitude_km: f64 = dict
        .get_item("min_flyby_altitude_km")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or(0.0);

    let normalized = normalize_body_id(&body_id);
    Ok((
        MgaCustomTargetSpec {
            body_id: normalized.clone(),
            keplerian,
            epoch,
            mu,
            radius_km,
            min_flyby_altitude_km,
        },
        CustomTargetOrbit { epoch, keplerian },
    ))
}

fn is_custom_target_name(name: &str, custom_target_body_id: Option<&str>) -> bool {
    let normalized = normalize_body_id(name);
    normalized == "custom_target"
        || custom_target_body_id.is_some_and(|body_id| normalized == normalize_body_id(body_id))
}

fn build_mga_problem_definition(
    sequence: SequenceSpec,
    options: MgaOptimizeOptions,
    variable_bounds: MgaVariableBounds,
    constraints: MgaConstraintDefinition,
    provider: SharedStateProvider,
    custom_target: Option<&PyCustomTargetState>,
) -> LeibnizResult<MgaProblemDefinition> {
    let mut kernel: MgaKernelProblem = (sequence, options).into();
    kernel.custom_target = custom_target.map(|target| target.spec.clone());
    MgaProblemDefinition::new(kernel, variable_bounds, constraints, provider)
}

#[pyfunction]
#[pyo3(signature = (
    body_indices,
    ephemeris_tables,
    t0_bounds,
    launch_vinf_bounds,
    tof_bounds,
    launch_dir_u_bounds = [0.0, 1.0],
    launch_dir_v_bounds = [0.0, 1.0],
    tof_bounds_per_leg = None,
    alpha_bounds_per_leg = None,
    rp_bounds_per_flyby = None,
    gamma_bounds_per_flyby = None,
    total_tof_bounds = None,
    trajectory_model = "mgadsm",
    mission_mode = "total_dv_orbit_insertion",
    custom_target = None,
    departure_altitude_km = 200.0,
    arrival_altitude_km = 300.0,
    arrival_eccentricity = 0.0,
    max_c3 = None,
    max_arrival_vinf = None,
    max_revolutions = 0,
    allow_short_way = true,
    allow_long_way = false,
    allow_right_branch = true,
    allow_left_branch = true,
    max_family_combinations = 256,
    algorithm = "jde_sqp",
    mu_central = 132_712_440_041.94,
    population_size = 0,
    generations = 500,
    enable_sqp_refinement = false,
    sqp_refinement_count = 5,
    sqp_max_iterations = 150,
    sqp_finite_diff_step = 1.0e-5,
    mbh_stop = 5,
    mbh_perturb = 0.01,
    seed = 0,
))]
fn solve_mga_global<'py>(
    py: Python<'py>,
    body_indices: Vec<usize>,
    ephemeris_tables: &Bound<'py, PyList>,
    t0_bounds: [f64; 2],
    launch_vinf_bounds: [f64; 2],
    tof_bounds: [f64; 2],
    launch_dir_u_bounds: [f64; 2],
    launch_dir_v_bounds: [f64; 2],
    tof_bounds_per_leg: Option<Vec<[f64; 2]>>,
    alpha_bounds_per_leg: Option<Vec<[f64; 2]>>,
    rp_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    gamma_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    total_tof_bounds: Option<[f64; 2]>,
    trajectory_model: &str,
    mission_mode: &str,
    custom_target: Option<&Bound<'py, PyDict>>,
    departure_altitude_km: f64,
    arrival_altitude_km: f64,
    arrival_eccentricity: f64,
    max_c3: Option<f64>,
    max_arrival_vinf: Option<f64>,
    max_revolutions: usize,
    allow_short_way: bool,
    allow_long_way: bool,
    allow_right_branch: bool,
    allow_left_branch: bool,
    max_family_combinations: usize,
    algorithm: &str,
    mu_central: f64,
    population_size: usize,
    generations: usize,
    enable_sqp_refinement: bool,
    sqp_refinement_count: usize,
    sqp_max_iterations: usize,
    sqp_finite_diff_step: f64,
    mbh_stop: usize,
    mbh_perturb: f64,
    seed: u64,
) -> PyResult<MgaGlobalResult> {
    let ephemeris = parse_ephemeris_tables(ephemeris_tables)?;
    let custom_target = custom_target
        .map(parse_custom_target)
        .transpose()?
        .map(|(spec, orbit)| PyCustomTargetState {
            spec,
            orbit,
            body_index: ephemeris.len(),
        });
    let (sequence, sequence_body_ids) =
        sequence_from_indices(body_indices, &ephemeris, custom_target.as_ref())?;
    let trajectory_model = MgaTrajectoryModel::parse(trajectory_model)
        .ok_or_else(|| PyValueError::new_err("trajectory_model must be one of: mgadsm, mga"))?;
    let mission_mode = MgaMissionMode::parse(mission_mode).ok_or_else(|| {
        PyValueError::new_err(
            "mission_mode must be one of: orbit_insertion, total_dv_orbit_insertion, rendezvous, total_dv_rendezvous, asteroid_target, time2aus",
        )
    })?;

    let variable_bounds = MgaVariableBounds::for_sequence(
        trajectory_model,
        &sequence,
        &ephemeris,
        t0_bounds,
        launch_vinf_bounds,
        launch_dir_u_bounds,
        launch_dir_v_bounds,
        tof_bounds,
        tof_bounds_per_leg.as_deref(),
        alpha_bounds_per_leg.as_deref(),
        rp_bounds_per_flyby.as_deref(),
        gamma_bounds_per_flyby.as_deref(),
    )
    .map_err(to_py_err)?;
    let provider: SharedStateProvider = Arc::new(PyExactStateProvider::new(
        ephemeris.clone(),
        custom_target.clone(),
    ));
    let problem = build_mga_problem_definition(
        sequence,
        MgaOptimizeOptions {
            trajectory_model,
            mission_mode,
            departure_altitude_km: AltitudeKm::new(departure_altitude_km),
            arrival_altitude_km: AltitudeKm::new(arrival_altitude_km),
            arrival_eccentricity,
            mu_central,
        },
        variable_bounds,
        MgaConstraintDefinition {
            total_tof_bounds,
            max_c3,
            max_arrival_vinf,
        },
        provider.clone(),
        custom_target.as_ref(),
    )
    .map_err(to_py_err)?;

    let algorithm_kind = MgaAlgorithmKind::parse(algorithm)
        .ok_or_else(|| PyValueError::new_err("algorithm must be one of: jde_sqp, mbh_sqp, sqp"))?;
    let sqp_options = SqpOptions {
        max_iterations: sqp_max_iterations,
        finite_diff_step: sqp_finite_diff_step,
        ..Default::default()
    };
    let algorithm_options = MgaAlgorithmOptions {
        kind: algorithm_kind,
        family_search: MgaFamilySearchOptions {
            max_revolutions,
            allow_short_way,
            allow_long_way,
            allow_right_branch,
            allow_left_branch,
            max_family_combinations,
        },
        de_options: DeOptions {
            generations,
            population_size,
            seed,
            self_adaptive: true,
            ..Default::default()
        },
        sqp_options: sqp_options.clone(),
        enable_sqp_refinement,
        sqp_refinement_count,
        mbh_options: MbhOptions {
            stop: mbh_stop,
            perturb: mbh_perturb,
            constraint_tolerance: sqp_options.constraint_tolerance,
            seed,
        },
    };
    let results = py.detach(move || optimize_problem_with_provider(&problem, &algorithm_options));

    let solutions: Vec<MgaSolution> = results
        .results
        .iter()
        .map(|result| build_mga_solution(result, &sequence_body_ids, &ephemeris, result.feasible))
        .collect();

    Ok(MgaGlobalResult {
        solutions,
        f_evals: results.f_evals,
        family_assignments_considered: results.family_assignments_considered,
        converged: results.converged,
        algorithm_used: results.algorithm_used,
    })
}

#[pyfunction]
#[pyo3(signature = (
    departure_body,
    arrival_body,
    flyby_candidates,
    max_flybys = 2,
    allow_resonant = false,
))]
fn enumerate_mga_sequences_native(
    _py: Python<'_>,
    departure_body: String,
    arrival_body: String,
    flyby_candidates: Vec<String>,
    max_flybys: usize,
    allow_resonant: bool,
) -> PyResult<MgaSequenceEnumResult> {
    let departure = normalize_body_id(&departure_body);
    let arrival = normalize_body_id(&arrival_body);
    let candidates: Vec<String> = flyby_candidates
        .into_iter()
        .map(|body| normalize_body_id(&body))
        .collect();

    let mut unique_bodies = Vec::new();
    let mut body_indices = HashMap::new();
    for body in std::iter::once(&departure)
        .chain(std::iter::once(&arrival))
        .chain(candidates.iter())
    {
        if !body_indices.contains_key(body) {
            let idx = unique_bodies.len();
            unique_bodies.push(body.clone());
            body_indices.insert(body.clone(), idx);
        }
    }

    let config = EnumerationConfig {
        departure_idx: *body_indices
            .get(&departure)
            .ok_or_else(|| PyValueError::new_err(format!("unknown body: {departure}")))?,
        arrival_idx: *body_indices
            .get(&arrival)
            .ok_or_else(|| PyValueError::new_err(format!("unknown body: {arrival}")))?,
        flyby_candidates: candidates
            .iter()
            .map(|body| {
                body_indices
                    .get(body)
                    .copied()
                    .ok_or_else(|| PyValueError::new_err(format!("unknown body: {body}")))
            })
            .collect::<PyResult<Vec<_>>>()?,
        max_flybys,
        allow_resonant,
    };
    let sequences = enumerate_sequences(&config);

    let sequence_names: Vec<Vec<String>> = sequences
        .iter()
        .map(|seq| {
            seq.body_indices
                .iter()
                .map(|idx| unique_bodies[*idx].clone())
                .collect()
        })
        .collect();
    let count = sequence_names.len();

    Ok(MgaSequenceEnumResult {
        departure_body: departure,
        arrival_body: arrival,
        flyby_candidates: candidates,
        max_flybys,
        allow_resonant,
        sequences: sequence_names,
        count,
    })
}

#[pyfunction]
#[pyo3(signature = (
    sequence,
    ephemeris_tables,
    t0_bounds,
    launch_vinf_bounds,
    tof_bounds_days,
    launch_dir_u_bounds = [0.0, 1.0],
    launch_dir_v_bounds = [0.0, 1.0],
    tof_bounds_per_leg_days = None,
    alpha_bounds_per_leg = None,
    rp_bounds_per_flyby = None,
    gamma_bounds_per_flyby = None,
    total_tof_bounds_days = None,
    trajectory_model = "mgadsm",
    mission_mode = "total_dv_orbit_insertion",
    custom_target = None,
    departure_altitude_km = 200.0,
    arrival_altitude_km = 300.0,
    arrival_eccentricity = 0.0,
    max_c3 = None,
    max_arrival_vinf = None,
    max_revolutions = 0,
    allow_short_way = true,
    allow_long_way = false,
    allow_right_branch = true,
    allow_left_branch = true,
    max_family_combinations = 256,
    algorithm = "jde_sqp",
    mu_central = 132_712_440_041.94,
    population_size = 0,
    generations = 500,
    enable_sqp_refinement = false,
    sqp_refinement_count = 5,
    sqp_max_iterations = 150,
    sqp_finite_diff_step = 1.0e-5,
    mbh_stop = 5,
    mbh_perturb = 0.01,
    seed = 0,
))]
fn solve_mga<'py>(
    py: Python<'py>,
    sequence: Vec<String>,
    ephemeris_tables: &Bound<'py, PyList>,
    t0_bounds: [f64; 2],
    launch_vinf_bounds: [f64; 2],
    tof_bounds_days: [f64; 2],
    launch_dir_u_bounds: [f64; 2],
    launch_dir_v_bounds: [f64; 2],
    tof_bounds_per_leg_days: Option<Vec<[f64; 2]>>,
    alpha_bounds_per_leg: Option<Vec<[f64; 2]>>,
    rp_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    gamma_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    total_tof_bounds_days: Option<[f64; 2]>,
    trajectory_model: &str,
    mission_mode: &str,
    custom_target: Option<&Bound<'py, PyDict>>,
    departure_altitude_km: f64,
    arrival_altitude_km: f64,
    arrival_eccentricity: f64,
    max_c3: Option<f64>,
    max_arrival_vinf: Option<f64>,
    max_revolutions: usize,
    allow_short_way: bool,
    allow_long_way: bool,
    allow_right_branch: bool,
    allow_left_branch: bool,
    max_family_combinations: usize,
    algorithm: &str,
    mu_central: f64,
    population_size: usize,
    generations: usize,
    enable_sqp_refinement: bool,
    sqp_refinement_count: usize,
    sqp_max_iterations: usize,
    sqp_finite_diff_step: f64,
    mbh_stop: usize,
    mbh_perturb: f64,
    seed: u64,
) -> PyResult<MgaOptimizeResult> {
    let ephemeris = parse_ephemeris_tables(ephemeris_tables)?;
    let custom_target = custom_target
        .map(parse_custom_target)
        .transpose()?
        .map(|(spec, orbit)| PyCustomTargetState {
            spec,
            orbit,
            body_index: ephemeris.len(),
        });
    let (sequence_spec, sequence_body_ids) =
        sequence_from_names(sequence, &ephemeris, custom_target.as_ref())?;
    let trajectory_model = MgaTrajectoryModel::parse(trajectory_model)
        .ok_or_else(|| PyValueError::new_err("trajectory_model must be one of: mgadsm, mga"))?;
    let mission_mode = MgaMissionMode::parse(mission_mode).ok_or_else(|| {
        PyValueError::new_err(
            "mission_mode must be one of: orbit_insertion, total_dv_orbit_insertion, rendezvous, total_dv_rendezvous, asteroid_target, time2aus",
        )
    })?;

    let tof_bounds = seconds_bounds_from_days(tof_bounds_days);
    let tof_bounds_per_leg = tof_bounds_per_leg_days.map(|bounds| {
        bounds
            .into_iter()
            .map(seconds_bounds_from_days)
            .collect::<Vec<_>>()
    });
    let total_tof_bounds = total_tof_bounds_days.map(seconds_bounds_from_days);
    let variable_bounds = MgaVariableBounds::for_sequence(
        trajectory_model,
        &sequence_spec,
        &ephemeris,
        t0_bounds,
        launch_vinf_bounds,
        launch_dir_u_bounds,
        launch_dir_v_bounds,
        tof_bounds,
        tof_bounds_per_leg.as_deref(),
        alpha_bounds_per_leg.as_deref(),
        rp_bounds_per_flyby.as_deref(),
        gamma_bounds_per_flyby.as_deref(),
    )
    .map_err(to_py_err)?;
    let provider: SharedStateProvider = Arc::new(PyExactStateProvider::new(
        ephemeris.clone(),
        custom_target.clone(),
    ));
    let problem = build_mga_problem_definition(
        sequence_spec,
        MgaOptimizeOptions {
            trajectory_model,
            mission_mode,
            departure_altitude_km: AltitudeKm::new(departure_altitude_km),
            arrival_altitude_km: AltitudeKm::new(arrival_altitude_km),
            arrival_eccentricity,
            mu_central,
        },
        variable_bounds,
        MgaConstraintDefinition {
            total_tof_bounds,
            max_c3,
            max_arrival_vinf,
        },
        provider.clone(),
        custom_target.as_ref(),
    )
    .map_err(to_py_err)?;

    let algorithm_kind = MgaAlgorithmKind::parse(algorithm)
        .ok_or_else(|| PyValueError::new_err("algorithm must be one of: jde_sqp, mbh_sqp, sqp"))?;
    let sqp_options = SqpOptions {
        max_iterations: sqp_max_iterations,
        finite_diff_step: sqp_finite_diff_step,
        ..Default::default()
    };
    let algorithm_options = MgaAlgorithmOptions {
        kind: algorithm_kind,
        family_search: MgaFamilySearchOptions {
            max_revolutions,
            allow_short_way,
            allow_long_way,
            allow_right_branch,
            allow_left_branch,
            max_family_combinations,
        },
        de_options: DeOptions {
            generations,
            population_size,
            seed,
            self_adaptive: true,
            ..Default::default()
        },
        sqp_options: sqp_options.clone(),
        enable_sqp_refinement,
        sqp_refinement_count,
        mbh_options: MbhOptions {
            stop: mbh_stop,
            perturb: mbh_perturb,
            constraint_tolerance: sqp_options.constraint_tolerance,
            seed,
        },
    };

    let results = py.detach(move || optimize_problem_with_provider(&problem, &algorithm_options));
    let mut feasible_results = results
        .results
        .iter()
        .filter(|result| result.feasible)
        .cloned()
        .collect::<Vec<_>>();
    feasible_results.sort_by(|a, b| {
        a.total_dv
            .partial_cmp(&b.total_dv)
            .unwrap_or(Ordering::Equal)
    });

    let solutions: Vec<MgaSolution> = feasible_results
        .iter()
        .take(20)
        .map(|r| build_mga_solution(r, &sequence_body_ids, &ephemeris, true))
        .collect();

    Ok(MgaOptimizeResult {
        sequence: sequence_body_ids,
        trajectory_model: trajectory_model.as_str().to_owned(),
        mission_mode: feasible_results
            .first()
            .map(|r| r.mission_mode.as_str())
            .unwrap_or(mission_mode.as_str())
            .to_owned(),
        algorithm_used: results.algorithm_used,
        solutions,
        best_dv: feasible_results
            .first()
            .map(|r| r.total_dv)
            .unwrap_or(f64::INFINITY),
        f_evals: results.f_evals,
        family_assignments_considered: results.family_assignments_considered,
        converged: results.converged && !feasible_results.is_empty(),
    })
}

#[pyfunction]
#[pyo3(signature = (
    sequence,
    t0_bounds,
    total_tof_upper_seconds,
    *,
    central_body = None,
    launch_vinf_bounds = [0.0, 20.0],
    tof_bounds_days = [30.0, 365.25],
    launch_dir_u_bounds = [0.0, 1.0],
    launch_dir_v_bounds = [0.0, 1.0],
    tof_bounds_per_leg_days = None,
    alpha_bounds_per_leg = None,
    rp_bounds_per_flyby = None,
    gamma_bounds_per_flyby = None,
    total_tof_bounds_days = None,
    trajectory_model = "mgadsm",
    mission_mode = "total_dv_orbit_insertion",
    custom_target = None,
    departure_altitude_km = 200.0,
    arrival_altitude_km = 300.0,
    arrival_eccentricity = 0.0,
    max_c3 = None,
    max_arrival_vinf = None,
    max_revolutions = 0,
    allow_short_way = true,
    allow_long_way = false,
    allow_right_branch = true,
    allow_left_branch = true,
    max_family_combinations = 256,
    algorithm = "jde_sqp",
    mu_central = None,
    population_size = 0,
    generations = 500,
    enable_sqp_refinement = false,
    sqp_refinement_count = 5,
    sqp_max_iterations = 150,
    sqp_finite_diff_step = 1e-5,
    mbh_stop = 5,
    mbh_perturb = 0.01,
    seed = 42,
    ephemeris_n_samples = 1000,
    ctx,
))]
#[expect(clippy::too_many_arguments)]
fn solve_mga_transfer<'py>(
    py: Python<'py>,
    sequence: Vec<String>,
    t0_bounds: [f64; 2],
    total_tof_upper_seconds: f64,
    central_body: Option<&str>,
    launch_vinf_bounds: [f64; 2],
    tof_bounds_days: [f64; 2],
    launch_dir_u_bounds: [f64; 2],
    launch_dir_v_bounds: [f64; 2],
    tof_bounds_per_leg_days: Option<Vec<[f64; 2]>>,
    alpha_bounds_per_leg: Option<Vec<[f64; 2]>>,
    rp_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    gamma_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    total_tof_bounds_days: Option<[f64; 2]>,
    trajectory_model: &str,
    mission_mode: &str,
    custom_target: Option<&Bound<'py, PyDict>>,
    departure_altitude_km: f64,
    arrival_altitude_km: f64,
    arrival_eccentricity: f64,
    max_c3: Option<f64>,
    max_arrival_vinf: Option<f64>,
    max_revolutions: usize,
    allow_short_way: bool,
    allow_long_way: bool,
    allow_right_branch: bool,
    allow_left_branch: bool,
    max_family_combinations: usize,
    algorithm: &str,
    mu_central: Option<f64>,
    population_size: usize,
    generations: usize,
    enable_sqp_refinement: bool,
    sqp_refinement_count: usize,
    sqp_max_iterations: usize,
    sqp_finite_diff_step: f64,
    mbh_stop: usize,
    mbh_perturb: f64,
    seed: u64,
    ephemeris_n_samples: usize,
    ctx: &PyContext,
) -> PyResult<MgaOptimizeResult> {
    let ctx = ctx.inner;
    let registry = ctx.bodies();

    // Normalize body names
    let normalized: Vec<String> = sequence.iter().map(|s| normalize_body_id(s)).collect();
    if normalized.len() < 2 {
        return Err(PyValueError::new_err(
            "sequence must have at least 2 bodies",
        ));
    }

    // Resolve central body
    let cb_name = match central_body {
        Some(name) => name.to_ascii_lowercase(),
        None => registry.infer_central_body(&normalized[0], &normalized[normalized.len() - 1]),
    };
    let cb = registry.get(&cb_name).ok_or_else(|| {
        PyValueError::new_err(format!("central body '{cb_name}' not found in registry"))
    })?;
    let mu_central = mu_central.unwrap_or(cb.mu_km3_s2);

    // Compute sample times: linspace from t_start to t_end
    let t_start = t0_bounds[0];
    let t_end = t0_bounds[0].max(t0_bounds[1]) + total_tof_upper_seconds;
    let n_samples = ephemeris_n_samples.max(2);
    let sample_times: Vec<f64> = (0..n_samples)
        .map(|i| t_start + (t_end - t_start) * (i as f64) / ((n_samples - 1) as f64))
        .collect();

    let parsed_custom_target = custom_target.map(parse_custom_target).transpose()?;

    // Collect unique body names (excluding "custom_target")
    let unique_bodies: Vec<&str> = {
        let mut seen = Vec::new();
        for name in &normalized {
            if !is_custom_target_name(
                name,
                parsed_custom_target
                    .as_ref()
                    .map(|(spec, _)| spec.body_id.as_str()),
            ) && !seen.contains(&name.as_str())
            {
                seen.push(name.as_str());
            }
        }
        seen
    };

    // Build ephemeris tables from registry + SPICE
    let ephemeris = registry
        .build_ephemeris_tables(&unique_bodies, &sample_times, &cb_name, "ECLIPJ2000", &ctx)
        .map_err(to_py_err)?;
    let custom_target = parsed_custom_target.map(|(spec, orbit)| PyCustomTargetState {
        spec,
        orbit,
        body_index: ephemeris.len(),
    });

    // Build sequence spec from names
    let (sequence_spec, sequence_body_ids) =
        sequence_from_names(normalized, &ephemeris, custom_target.as_ref())?;

    // Parse trajectory model and mission mode
    let trajectory_model = MgaTrajectoryModel::parse(trajectory_model)
        .ok_or_else(|| PyValueError::new_err("trajectory_model must be one of: mgadsm, mga"))?;
    let mission_mode = MgaMissionMode::parse(mission_mode).ok_or_else(|| {
        PyValueError::new_err(
            "mission_mode must be one of: orbit_insertion, total_dv_orbit_insertion, rendezvous, total_dv_rendezvous, asteroid_target, time2aus",
        )
    })?;

    // Build bounds
    let tof_bounds = seconds_bounds_from_days(tof_bounds_days);
    let tof_bounds_per_leg = tof_bounds_per_leg_days.map(|bounds| {
        bounds
            .into_iter()
            .map(seconds_bounds_from_days)
            .collect::<Vec<_>>()
    });
    let total_tof_bounds = total_tof_bounds_days.map(seconds_bounds_from_days);
    let variable_bounds = MgaVariableBounds::for_sequence(
        trajectory_model,
        &sequence_spec,
        &ephemeris,
        t0_bounds,
        launch_vinf_bounds,
        launch_dir_u_bounds,
        launch_dir_v_bounds,
        tof_bounds,
        tof_bounds_per_leg.as_deref(),
        alpha_bounds_per_leg.as_deref(),
        rp_bounds_per_flyby.as_deref(),
        gamma_bounds_per_flyby.as_deref(),
    )
    .map_err(to_py_err)?;

    // Build provider and problem
    let provider: SharedStateProvider = Arc::new(PyExactStateProvider::new(
        ephemeris.clone(),
        custom_target.clone(),
    ));
    let problem = build_mga_problem_definition(
        sequence_spec,
        MgaOptimizeOptions {
            trajectory_model,
            mission_mode,
            departure_altitude_km: AltitudeKm::new(departure_altitude_km),
            arrival_altitude_km: AltitudeKm::new(arrival_altitude_km),
            arrival_eccentricity,
            mu_central,
        },
        variable_bounds,
        MgaConstraintDefinition {
            total_tof_bounds,
            max_c3,
            max_arrival_vinf,
        },
        provider.clone(),
        custom_target.as_ref(),
    )
    .map_err(to_py_err)?;

    // Build algorithm options
    let algorithm_kind = MgaAlgorithmKind::parse(algorithm)
        .ok_or_else(|| PyValueError::new_err("algorithm must be one of: jde_sqp, mbh_sqp, sqp"))?;
    let sqp_options = SqpOptions {
        max_iterations: sqp_max_iterations,
        finite_diff_step: sqp_finite_diff_step,
        ..Default::default()
    };
    let algorithm_options = MgaAlgorithmOptions {
        kind: algorithm_kind,
        family_search: MgaFamilySearchOptions {
            max_revolutions,
            allow_short_way,
            allow_long_way,
            allow_right_branch,
            allow_left_branch,
            max_family_combinations,
        },
        de_options: DeOptions {
            generations,
            population_size,
            seed,
            self_adaptive: true,
            ..Default::default()
        },
        sqp_options: sqp_options.clone(),
        enable_sqp_refinement,
        sqp_refinement_count,
        mbh_options: MbhOptions {
            stop: mbh_stop,
            perturb: mbh_perturb,
            constraint_tolerance: sqp_options.constraint_tolerance,
            seed,
        },
    };

    // Optimize and collect results
    let results = py.detach(move || optimize_problem_with_provider(&problem, &algorithm_options));
    let mut feasible_results = results
        .results
        .iter()
        .filter(|result| result.feasible)
        .cloned()
        .collect::<Vec<_>>();
    feasible_results.sort_by(|a, b| {
        a.total_dv
            .partial_cmp(&b.total_dv)
            .unwrap_or(Ordering::Equal)
    });

    let solutions: Vec<MgaSolution> = feasible_results
        .iter()
        .take(20)
        .map(|r| build_mga_solution(r, &sequence_body_ids, &ephemeris, true))
        .collect();

    Ok(MgaOptimizeResult {
        sequence: sequence_body_ids,
        trajectory_model: trajectory_model.as_str().to_owned(),
        mission_mode: feasible_results
            .first()
            .map(|r| r.mission_mode.as_str())
            .unwrap_or(mission_mode.as_str())
            .to_owned(),
        algorithm_used: results.algorithm_used,
        solutions,
        best_dv: feasible_results
            .first()
            .map(|r| r.total_dv)
            .unwrap_or(f64::INFINITY),
        f_evals: results.f_evals,
        family_assignments_considered: results.family_assignments_considered,
        converged: results.converged && !feasible_results.is_empty(),
    })
}

#[pyfunction]
#[pyo3(signature = (
    sequence,
    launch_epoch,
    departure_state,
    legs,
    samples_per_leg = 300,
    mu_central = 132_712_440_041.94,
))]
fn propagate_mga<'py>(
    py: Python<'py>,
    sequence: Vec<String>,
    launch_epoch: f64,
    departure_state: Vec<f64>,
    legs: &Bound<'py, PyList>,
    samples_per_leg: usize,
    mu_central: f64,
) -> PyResult<MgaPropagationResult> {
    let normalized_sequence: Vec<String> = sequence
        .into_iter()
        .map(|body| normalize_body_id(&body))
        .collect();
    if normalized_sequence.len() < 2 {
        return Err(PyValueError::new_err(
            "sequence must have at least 2 bodies",
        ));
    }
    if legs.len() != normalized_sequence.len() - 1 {
        return Err(PyValueError::new_err("Invalid MGADSM propagation payload"));
    }

    let initial_departure_state = read_state_vec6("departure_state", &departure_state)?;
    let samples_per_leg = samples_per_leg.max(20);

    // Extract all leg data from Python objects before releasing the GIL
    struct LegData {
        departure_state: [f64; 6],
        departure_epoch: f64,
        arrival_epoch: f64,
        dsm_epoch: f64,
        dsm_state_post: Option<[f64; 6]>,
    }
    let mut extracted_legs: Vec<LegData> = Vec::with_capacity(legs.len());
    for item in legs.iter() {
        let leg: &Bound<'_, PyDict> = item.cast()?;
        let leg_departure_values = extract_optional_vec_f64(leg, "departure_state")?
            .unwrap_or_else(|| departure_state.clone());
        let leg_departure_state = read_state_vec6("departure_state", &leg_departure_values)?;
        let departure_epoch = extract_optional_f64(leg, "departure_epoch")?.unwrap_or(launch_epoch);
        let arrival_epoch = extract_optional_f64(leg, "arrival_epoch")?.unwrap_or(departure_epoch);
        let dsm_epoch = extract_optional_f64(leg, "dsm_epoch")?.unwrap_or(departure_epoch);
        let dsm_state_post = extract_optional_vec_f64(leg, "dsm_state_post")?
            .map(|v| read_state_vec6("dsm_state_post", &v))
            .transpose()?;
        extracted_legs.push(LegData {
            departure_state: leg_departure_state,
            departure_epoch,
            arrival_epoch,
            dsm_epoch,
            dsm_state_post,
        });
    }

    let (all_times, all_states) = py
        .detach(move || -> LeibnizResult<_> {
            let mut all_times = Vec::<f64>::new();
            let mut all_states = Vec::<Vec<f64>>::new();
            for leg in &extracted_legs {
                let pre_dt = (leg.dsm_epoch - leg.departure_epoch).max(0.0);
                let post_dt = (leg.arrival_epoch - leg.dsm_epoch).max(0.0);
                let total_dt = (leg.arrival_epoch - leg.departure_epoch).max(0.0);
                if let Some(dsm_state_post) = leg.dsm_state_post {
                    let pre_samples = if total_dt > 0.0 {
                        (((samples_per_leg as f64) * (pre_dt / total_dt)).round() as usize).max(2)
                    } else {
                        2
                    };
                    let post_samples = (samples_per_leg - pre_samples + 1).max(2);
                    for (state0, dt, segment_start, n_samples) in [
                        (
                            leg.departure_state,
                            pre_dt,
                            leg.departure_epoch,
                            pre_samples,
                        ),
                        (dsm_state_post, post_dt, leg.dsm_epoch, post_samples),
                    ] {
                        if dt <= 0.0 {
                            continue;
                        }
                        let (times, states) =
                            sample_two_body_segment(state0, dt, mu_central, n_samples)?;
                        for (sample_idx, (t_local, state)) in
                            times.iter().zip(states.iter()).enumerate()
                        {
                            let absolute_offset = segment_start - launch_epoch + *t_local;
                            if sample_idx == 0
                                && all_times
                                    .last()
                                    .is_some_and(|last| (absolute_offset - *last).abs() < 1.0e-9)
                            {
                                continue;
                            }
                            all_times.push(absolute_offset);
                            all_states.push(state.to_vec());
                        }
                    }
                } else {
                    let (times, states) = sample_two_body_segment(
                        leg.departure_state,
                        total_dt,
                        mu_central,
                        samples_per_leg,
                    )?;
                    for (sample_idx, (t_local, state)) in
                        times.iter().zip(states.iter()).enumerate()
                    {
                        let absolute_offset = leg.departure_epoch - launch_epoch + *t_local;
                        if sample_idx == 0
                            && all_times
                                .last()
                                .is_some_and(|last| (absolute_offset - *last).abs() < 1.0e-9)
                        {
                            continue;
                        }
                        all_times.push(absolute_offset);
                        all_states.push(state.to_vec());
                    }
                }
            }
            Ok((all_times, all_states))
        })
        .map_err(to_py_err)?;

    Ok(MgaPropagationResult {
        times: all_times,
        states: all_states,
        sequence: normalized_sequence,
        departure_state: initial_departure_state.to_vec(),
    })
}

#[pyfunction]
#[pyo3(signature = (v_inf_in, r_p, beta, mu))]
fn compute_flyby<'py>(
    _py: Python<'py>,
    v_inf_in: PyReadonlyArray1<'py, f64>,
    r_p: f64,
    beta: f64,
    mu: f64,
) -> PyResult<FlybyResult> {
    let v_inf = read_vec3("v_inf_in", v_inf_in)?;
    let result = unpowered_flyby(v_inf, r_p, beta, mu).map_err(to_py_err)?;

    Ok(FlybyResult {
        v_inf_mag: norm3(v_inf),
        v_inf_out: result.v_inf_out,
        turning_angle_rad: result.turning_angle,
        turning_angle_deg: result.turning_angle.to_degrees(),
        eccentricity: result.eccentricity,
        semi_major_axis_km: result.semi_major_axis,
        periapsis_radius_km: result.periapsis_radius,
        impact_parameter_km: result.impact_parameter,
    })
}

#[pyfunction]
#[pyo3(signature = (v_inf, orbit_radius, mu))]
fn compute_departure_delta_v(v_inf: f64, orbit_radius: f64, mu: f64) -> PyResult<DeltaVResult> {
    let result = departure_delta_v(v_inf, orbit_radius, mu).map_err(to_py_err)?;

    Ok(DeltaVResult {
        delta_v: result.delta_v,
        v_inf: result.v_inf,
        c3: Some(result.c3),
        v_circular: result.v_circular,
        v_escape: Some(result.v_escape),
        v_approach: None,
        orbit_radius_km: result.orbit_radius,
    })
}

#[pyfunction]
#[pyo3(signature = (v_inf, orbit_radius, mu))]
fn compute_arrival_delta_v(v_inf: f64, orbit_radius: f64, mu: f64) -> PyResult<DeltaVResult> {
    let result = arrival_delta_v(v_inf, orbit_radius, mu).map_err(to_py_err)?;

    Ok(DeltaVResult {
        delta_v: result.delta_v,
        v_inf: result.v_inf,
        c3: None,
        v_circular: result.v_circular,
        v_escape: None,
        v_approach: Some(result.v_approach),
        orbit_radius_km: result.orbit_radius,
    })
}

#[pyfunction]
#[pyo3(signature = (a, e, i_deg, raan_deg, aop_deg, ta_deg, mu))]
fn coe_to_cartesian_ta_deg(
    a: f64,
    e: f64,
    i_deg: f64,
    raan_deg: f64,
    aop_deg: f64,
    ta_deg: f64,
    mu: f64,
) -> PyResult<Vec<f64>> {
    const DEG2RAD: f64 = std::f64::consts::PI / 180.0;
    let i = i_deg * DEG2RAD;
    let raan = raan_deg * DEG2RAD;
    let aop = aop_deg * DEG2RAD;
    let ta = ta_deg * DEG2RAD;
    let ea = true_anomaly_to_eccentric_anomaly(ta, e);

    let elements = [a, e, i, raan, aop, ea];
    let (r, v) = par2ic(elements, mu);
    Ok([r[0], r[1], r[2], v[0], v[1], v[2]].to_vec())
}

#[pyfunction]
fn cartesian_to_coe<'py>(
    r: PyReadonlyArray1<'py, f64>,
    v: PyReadonlyArray1<'py, f64>,
    mu: f64,
) -> PyResult<Vec<f64>> {
    let r_vec = read_vec3("r", r)?;
    let v_vec = read_vec3("v", v)?;
    let el = ic2par_ta(r_vec, v_vec, mu);
    Ok(el.to_vec())
}

/// Batch-convert Cartesian state vectors to classical orbital elements.
///
/// Input: `(N, 6)` array of `[x, y, z, vx, vy, vz]` states and gravitational parameter `mu`.
/// Output: `(N, 6)` array of `[a, e, i_rad, raan_rad, aop_rad, ta_rad]`.
#[pyfunction]
fn batch_cartesian_to_coe<'py>(
    py: Python<'py>,
    states: PyReadonlyArray2<'py, f64>,
    mu: f64,
) -> PyResult<Bound<'py, numpy::PyArray2<f64>>> {
    let view = states.as_array();
    let shape = view.shape();
    if shape.len() != 2 || shape[1] != 6 {
        return Err(PyValueError::new_err(format!(
            "states must be (N, 6), got shape {:?}",
            shape
        )));
    }
    let n = shape[0];
    let slice = view
        .as_slice()
        .ok_or_else(|| PyValueError::new_err("states must be C-contiguous"))?;

    let mut out = Vec::with_capacity(n * 6);
    for i in 0..n {
        let b = i * 6;
        let r = [slice[b], slice[b + 1], slice[b + 2]];
        let v = [slice[b + 3], slice[b + 4], slice[b + 5]];
        let el = ic2par_ta(r, v, mu);
        out.extend_from_slice(&el);
    }
    flat_to_pyarray2(py, out, n, 6)
}

/// Batch-convert classical orbital elements to Cartesian state vectors.
///
/// Input: `(N, 6)` array of `[a, e, i_deg, raan_deg, aop_deg, ta_deg]` (angles in degrees)
/// and gravitational parameter `mu`.
/// Output: `(N, 6)` array of `[x, y, z, vx, vy, vz]`.
#[pyfunction]
fn batch_coe_to_cartesian<'py>(
    py: Python<'py>,
    elements: PyReadonlyArray2<'py, f64>,
    mu: f64,
) -> PyResult<Bound<'py, numpy::PyArray2<f64>>> {
    use std::f64::consts::PI;
    const DEG2RAD: f64 = PI / 180.0;

    let view = elements.as_array();
    let shape = view.shape();
    if shape.len() != 2 || shape[1] != 6 {
        return Err(PyValueError::new_err(format!(
            "elements must be (N, 6), got shape {:?}",
            shape
        )));
    }
    let n = shape[0];
    let slice = view
        .as_slice()
        .ok_or_else(|| PyValueError::new_err("elements must be C-contiguous"))?;

    let mut out = Vec::with_capacity(n * 6);
    for i in 0..n {
        let b = i * 6;
        let a = slice[b];
        let e = slice[b + 1];
        let i_rad = slice[b + 2] * DEG2RAD;
        let raan = slice[b + 3] * DEG2RAD;
        let aop = slice[b + 4] * DEG2RAD;
        let ta = slice[b + 5] * DEG2RAD;
        let ea = true_anomaly_to_eccentric_anomaly(ta, e);
        let (r, v) = par2ic([a, e, i_rad, raan, aop, ea], mu);
        out.extend_from_slice(&[r[0], r[1], r[2], v[0], v[1], v[2]]);
    }
    flat_to_pyarray2(py, out, n, 6)
}

fn parse_tisserand_body(d: &Bound<'_, PyDict>) -> PyResult<(TisserandBodySpec, String)> {
    let body_id: String = d
        .get_item("body_id")?
        .ok_or_else(|| PyValueError::new_err("body dict missing 'body_id'"))?
        .extract()?;
    let semi_major_axis_km: f64 = d
        .get_item("semi_major_axis_km")?
        .ok_or_else(|| PyValueError::new_err("body dict missing 'semi_major_axis_km'"))?
        .extract()?;
    let mu_body: f64 = d
        .get_item("mu_body")?
        .ok_or_else(|| PyValueError::new_err("body dict missing 'mu_body'"))?
        .extract()?;
    let radius_km: f64 = d
        .get_item("radius_km")?
        .map(|v| v.extract())
        .transpose()?
        .unwrap_or(0.0);
    let color: String = d
        .get_item("color")?
        .map(|v| v.extract())
        .transpose()?
        .unwrap_or_else(|| "#888888".to_string());
    Ok((
        TisserandBodySpec {
            body_id: body_id.clone(),
            semi_major_axis_km,
            mu_body,
            radius_km,
        },
        color,
    ))
}

#[pyfunction]
#[pyo3(signature = (bodies, v_inf_range, n_vinf, n_points))]
fn compute_tisserand_grids<'py>(
    py: Python<'py>,
    bodies: &Bound<'py, PyList>,
    v_inf_range: [f64; 2],
    n_vinf: usize,
    n_points: usize,
) -> PyResult<Vec<TisserandBodyGrid>> {
    let mut body_specs = Vec::with_capacity(bodies.len());
    let mut colors = Vec::with_capacity(bodies.len());
    for item in bodies.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        let (spec, color) = parse_tisserand_body(d)?;
        if spec.semi_major_axis_km <= 0.0 {
            continue;
        }
        body_specs.push(spec);
        colors.push(color);
    }

    let grids =
        py.detach(move || compute_multi_body_grids(&body_specs, v_inf_range, n_vinf, n_points));

    let mut out = Vec::new();
    for (grid, color) in grids.iter().zip(colors.iter()) {
        let contours: Vec<TisserandContour> = grid
            .contour_lines
            .iter()
            .filter(|c| !c.r_p_au.is_empty())
            .map(|c| TisserandContour {
                v_inf: c.v_inf,
                r_p_au: c.r_p_au.clone(),
                r_a_au: c.r_a_au.clone(),
            })
            .collect();
        out.push(TisserandBodyGrid {
            body_id: grid.body_id.clone(),
            color: color.clone(),
            contours,
        });
    }
    Ok(out)
}

/// Uniform-time samples along an unperturbed two-body arc (Kepler propagation).
/// Same kernel as MGA `propagate_mga` leg sampling; matches Lambert conic after `solve_lambert`.
#[pyfunction]
#[pyo3(signature = (state0, dt_seconds, mu, n_samples))]
fn sample_two_body_kepler_arc<'py>(
    _py: Python<'py>,
    state0: PyReadonlyArray1<'py, f64>,
    dt_seconds: f64,
    mu: f64,
    n_samples: usize,
) -> PyResult<KeplerArcSample> {
    let s0 = read_state_vec6("state0", state0.as_slice()?)?;
    let (times, states) =
        sample_two_body_segment(s0, dt_seconds, mu, n_samples).map_err(to_py_err)?;
    Ok(KeplerArcSample {
        times,
        states: states.iter().map(|row| row.to_vec()).collect(),
    })
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(solve_lambert, m)?)?;
    m.add_function(wrap_pyfunction!(solve_lambert_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(solve_lambert_porkchop, m)?)?;
    m.add_function(wrap_pyfunction!(solve_porkchop_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(compute_flyby, m)?)?;
    m.add_function(wrap_pyfunction!(compute_flyby_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(compute_departure_delta_v, m)?)?;
    m.add_function(wrap_pyfunction!(compute_arrival_delta_v, m)?)?;
    m.add_function(wrap_pyfunction!(coe_to_cartesian_ta_deg, m)?)?;
    m.add_function(wrap_pyfunction!(cartesian_to_coe, m)?)?;
    m.add_function(wrap_pyfunction!(compute_tisserand_grids, m)?)?;
    m.add_function(wrap_pyfunction!(compute_tisserand_grids_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(solve_mga_global, m)?)?;
    m.add_function(wrap_pyfunction!(enumerate_mga_sequences_native, m)?)?;
    m.add_function(wrap_pyfunction!(solve_mga, m)?)?;
    m.add_function(wrap_pyfunction!(solve_mga_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(propagate_mga, m)?)?;
    m.add_function(wrap_pyfunction!(sample_two_body_kepler_arc, m)?)?;
    m.add_function(wrap_pyfunction!(batch_cartesian_to_coe, m)?)?;
    m.add_function(wrap_pyfunction!(batch_coe_to_cartesian, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::transfers::mga::{BodyEphemerisTable, MgaCustomTargetSpec, MgaStateProvider};
    use pyo3::{
        Python,
        types::{PyDict, PyDictMethods, PyList, PyListMethods},
    };

    use super::{
        CustomTargetOrbit, PyCustomTargetState, PyExactStateProvider, parse_custom_target,
        parse_ephemeris_tables, sequence_from_names,
    };

    #[test]
    fn parse_ephemeris_tables_rejects_missing_soi_radius_km_for_real_bodies() {
        Python::initialize();
        Python::attach(|py| {
            let table = PyDict::new(py);
            table
                .set_item("body_id", "earth")
                .expect("body_id should be set");
            table
                .set_item("mu", 398_600.4418)
                .expect("mu should be set");
            table
                .set_item("radius_km", 6_378.1366)
                .expect("radius should be set");
            table
                .set_item("min_flyby_altitude_km", 300.0)
                .expect("flyby altitude should be set");

            let tables = PyList::empty(py);
            tables.append(&table).expect("table should append");

            let err = parse_ephemeris_tables(&tables)
                .expect_err("real body tables must require soi_radius_km");
            assert!(
                err.to_string().contains("soi_radius_km"),
                "expected soi_radius_km schema error, got: {err}"
            );
        });
    }

    #[test]
    fn parse_custom_target_returns_core_spec_and_orbit_without_fake_body_table() {
        Python::initialize();
        Python::attach(|py| {
            let target = PyDict::new(py);
            target
                .set_item("body_id", "Custom_Target")
                .expect("body_id should be set");
            target
                .set_item("epoch", 1234.5)
                .expect("epoch should be set");
            target
                .set_item("keplerian", vec![1.0, 0.1, 2.0, 3.0, 4.0, 5.0])
                .expect("keplerian should be set");
            target.set_item("mu", 7.0).expect("mu should be set");
            target
                .set_item("radius_km", 8.0)
                .expect("radius should be set");
            target
                .set_item("min_flyby_altitude_km", 9.0)
                .expect("flyby altitude should be set");

            let (spec, orbit) =
                parse_custom_target(&target).expect("custom target should convert cleanly");

            assert_eq!(spec.body_id, "custom_target");
            assert_eq!(spec.epoch, 1234.5);
            assert_eq!(spec.keplerian, [1.0, 0.1, 2.0, 3.0, 4.0, 5.0]);
            assert_eq!(spec.mu, 7.0);
            assert_eq!(spec.radius_km, 8.0);
            assert_eq!(spec.min_flyby_altitude_km, 9.0);

            assert_eq!(orbit.epoch, 1234.5);
            assert_eq!(orbit.keplerian, [1.0, 0.1, 2.0, 3.0, 4.0, 5.0]);
        });
    }

    #[test]
    fn custom_target_uses_explicit_state_slot_instead_of_fake_body_table() {
        let ephemeris = vec![BodyEphemerisTable {
            body_id: "earth".into(),
            mu: 398_600.4418,
            radius_km: 6_378.1366,
            soi_radius_km: 924_000.0,
            min_flyby_altitude_km: 300.0,
            times: vec![],
            positions: vec![],
            velocities: vec![],
        }];
        let custom_target = PyCustomTargetState {
            spec: MgaCustomTargetSpec {
                body_id: "custom_target".into(),
                keplerian: [1.0, 0.1, 2.0, 3.0, 4.0, 5.0],
                epoch: 1234.5,
                mu: 7.0,
                radius_km: 8.0,
                min_flyby_altitude_km: 9.0,
            },
            orbit: CustomTargetOrbit {
                epoch: 1234.5,
                keplerian: [1.0, 0.1, 2.0, 3.0, 4.0, 5.0],
            },
            body_index: 1,
        };

        let (sequence, body_ids) = sequence_from_names(
            vec!["earth".into(), "custom_target".into()],
            &ephemeris,
            Some(&custom_target),
        )
        .expect("custom target should resolve as a distinct sequence slot");
        assert_eq!(
            body_ids,
            vec!["earth".to_string(), "custom_target".to_string()]
        );
        assert_eq!(sequence.body_indices, vec![0, 1]);

        let provider = PyExactStateProvider::new(ephemeris, Some(custom_target.clone()));
        assert!(
            provider.body(custom_target.body_index).is_err(),
            "custom target must not masquerade as a real body ephemeris table"
        );
        assert_eq!(
            provider
                .state_at(custom_target.body_index, custom_target.spec.epoch)
                .expect("custom target state should come from explicit custom-target handling"),
            custom_target.orbit.state_at(custom_target.spec.epoch)
        );
    }
}
