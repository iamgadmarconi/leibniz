use std::{cmp::Ordering, collections::HashMap};

use native_core::{
    dynamics::context::{StateLayout, UnitSystem},
    errors::LeibnizResult,
    numerics::math::norm3,
    optimization::{SqpOptions, de::DeOptions, mbh::MbhOptions},
    trajectory::{
        Frame, FrameAxes, FrameOrigin, InertialAxes, Trajectory as CoreTrajectory,
        TrajectoryMetadata,
    },
    transfers::{
        LambertPorkchopRequest, LambertRequest, LambertService, LambertSpec, MultiRevBranch,
        TransferOutcome, TransferPath, TransferRequest, TransferService, TransferSpec,
        TransferStrategySpec,
        flyby::{arrival_delta_v, departure_delta_v, unpowered_flyby},
        kepler::{ic2par_ta, par2ic, true_anomaly_to_eccentric_anomaly},
        mga::{
            EnumerationConfig, MgaAlgorithmKind, MgaAlgorithmOptions, MgaConstraintDefinition,
            MgaFamilySearchOptions, MgaMissionMode, MgaOptimizeOptions, MgaProblemDefinition,
            MgaTrajectoryModel, MgaVariableBounds, enumerate_sequences,
            optimize_problem_with_provider, propagation::sample_two_body_segment,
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

use super::transfer_mga::{
    build_mga_solution, parse_body_tables, parse_custom_target_spec, sequence_from_indices,
    sequence_from_names,
};
use crate::{
    bindings::{common::to_py_err, py_arrays::flat_to_pyarray2},
    types::{
        context::PyContext,
        spacecraft::PySpacecraftState,
        trajectory::Trajectory as PyTrajectory,
        transfer::{
            DeltaVResult, FlybyResult, KeplerArcSample, LambertSolution,
            LambertTrajectoryTransferSolution, LambertTransferSolution, MgaGlobalResult,
            MgaOptimizeResult, MgaPropagationResult, MgaSequenceEnumResult, MgaSolution,
            MgaTransferPropagationResult, PorkchopResult, TisserandBodyGrid, TisserandContour,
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

pub(super) fn normalize_body_id(value: &str) -> String {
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

#[derive(Clone)]
struct MgaLegData {
    departure_state: [f64; 6],
    departure_epoch: f64,
    arrival_epoch: f64,
    dsm_epoch: f64,
    dsm_state_post: Option<[f64; 6]>,
}

fn propagate_mga_leg_data(
    py: Python<'_>,
    launch_epoch: f64,
    extracted_legs: Vec<MgaLegData>,
    samples_per_leg: usize,
    mu_central: f64,
) -> PyResult<(Vec<f64>, Vec<Vec<f64>>)> {
    py.detach(move || -> LeibnizResult<_> {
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
                for (sample_idx, (t_local, state)) in times.iter().zip(states.iter()).enumerate() {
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
    .map_err(to_py_err)
}

fn make_translational_trajectory(
    times: Vec<f64>,
    states: Vec<Vec<f64>>,
    central_body: &str,
    epoch_et: f64,
) -> PyResult<PyTrajectory> {
    let dim = states.first().map(Vec::len).unwrap_or(6);
    let flat_states = states.into_iter().flatten().collect::<Vec<_>>();
    let frame = Frame::new(
        FrameOrigin::CentralBody(central_body.to_string()),
        FrameAxes::Inertial(InertialAxes::J2000),
    );
    let inner = CoreTrajectory::new(
        times,
        flat_states,
        dim,
        frame,
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: Some(epoch_et),
            state_layout: StateLayout::Translational6,
            accepted_steps: 0,
            rejected_steps: 0,
        },
        None,
    )
    .map_err(to_py_err)?;
    Ok(PyTrajectory { inner })
}

fn seconds_bounds_from_days(bounds_days: [f64; 2]) -> [f64; 2] {
    [bounds_days[0] * 86_400.0, bounds_days[1] * 86_400.0]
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
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = TransferRequest::from_spec(TransferSpec::lambert_body_lookup(
        departure_body.into(),
        arrival_body.into(),
        departure_et,
        arrival_et,
        central_body.map(|body| body.to_string()),
        revolutions,
        prograde,
        path,
        branch,
    ))
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::LambertBodyLookup(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for named-body Lambert: {other:?}"
            )));
        }
    };

    Ok(LambertTransferSolution {
        v1: payload.solution.v1,
        v2: payload.solution.v2,
        extremal_distances: payload.solution.extremal_distances,
        solver: payload.solution.solver.as_str().to_owned(),
        prograde,
        path: path.as_str().to_owned(),
        branch: branch.as_str().to_owned(),
        revolutions,
        departure_body: normalize_body_id(departure_body),
        arrival_body: normalize_body_id(arrival_body),
        departure_epoch: departure_et,
        arrival_epoch: arrival_et,
        departure_state: PySpacecraftState::from_core_state(payload.departure_state.clone()),
        arrival_state: PySpacecraftState::from_core_state(payload.arrival_state.clone()),
        mu: payload.mu,
        central_body: payload.central_body.clone(),
    })
}

#[pyfunction]
#[pyo3(signature = (
    departure_trajectory,
    arrival_trajectory,
    departure_epoch_et,
    arrival_epoch_et,
    mu,
    *,
    ctx,
    revolutions = 0,
    prograde = true,
    path = "short",
    branch = "right",
))]
fn solve_lambert_trajectory_transfer(
    py: Python<'_>,
    departure_trajectory: &PyTrajectory,
    arrival_trajectory: &PyTrajectory,
    departure_epoch_et: f64,
    arrival_epoch_et: f64,
    mu: f64,
    ctx: &PyContext,
    revolutions: usize,
    prograde: bool,
    path: &str,
    branch: &str,
) -> PyResult<LambertTrajectoryTransferSolution> {
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = TransferRequest::from_spec(TransferSpec::lambert_trajectory_lookup(
        departure_trajectory.inner.clone(),
        arrival_trajectory.inner.clone(),
        departure_epoch_et,
        arrival_epoch_et,
        mu,
        revolutions,
        prograde,
        path,
        branch,
    ))
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::LambertTrajectoryLookup(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for trajectory-backed Lambert: {other:?}"
            )));
        }
    };

    Ok(LambertTrajectoryTransferSolution {
        v1: payload.solution.v1,
        v2: payload.solution.v2,
        extremal_distances: payload.solution.extremal_distances,
        solver: payload.solution.solver.as_str().to_owned(),
        prograde,
        path: path.as_str().to_owned(),
        branch: branch.as_str().to_owned(),
        revolutions,
        departure_epoch: departure_epoch_et,
        arrival_epoch: arrival_epoch_et,
        departure_state: PySpacecraftState::from_core_state(payload.departure_state.clone()),
        arrival_state: PySpacecraftState::from_core_state(payload.arrival_state.clone()),
        mu: payload.mu,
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
    let deps_slice = departure_epochs.as_slice()?;
    let arrs_slice = arrival_epochs.as_slice()?;
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = TransferRequest::from_spec(TransferSpec::lambert_porkchop_body_lookup(
        departure_body.into(),
        arrival_body.into(),
        deps_slice.to_vec(),
        arrs_slice.to_vec(),
        central_body.map(|body| body.to_string()),
        revolutions,
        prograde,
        path,
        branch,
    ))
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::LambertPorkchopBodyLookup(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for porkchop transfer: {other:?}"
            )));
        }
    };

    Ok(PorkchopResult {
        central_body: Some(payload.central_body.clone()),
        c3_departure_flat: payload.solution.c3_departure_grid.clone(),
        v_inf_arrival_flat: payload.solution.v_inf_arrival_grid.clone(),
        tof_days_flat: payload.solution.tof_days_grid.clone(),
        n_departures: payload.solution.n_departures,
        n_arrivals: payload.solution.n_arrivals,
        feasible_count: payload.solution.feasible_count,
        best_departure_index: payload.solution.best_departure_index,
        best_arrival_index: payload.solution.best_arrival_index,
        best_c3_departure: payload.solution.best_c3_departure,
        best_v_inf_arrival: payload.solution.best_v_inf_arrival,
        best_tof_days: payload.solution.best_tof_days,
    })
}

#[pyfunction]
#[pyo3(signature = (v_inf_in, body, *, periapsis_radius_km = None, beta = 0.0, ctx))]
fn compute_flyby_transfer<'py>(
    py: Python<'py>,
    v_inf_in: PyReadonlyArray1<'py, f64>,
    body: &str,
    periapsis_radius_km: Option<f64>,
    beta: f64,
    ctx: &PyContext,
) -> PyResult<FlybyResult> {
    let v_inf = read_vec3("v_inf_in", v_inf_in)?;
    let request = TransferRequest::from_spec(TransferSpec::flyby_body_lookup(
        body.into(),
        v_inf,
        periapsis_radius_km,
        beta,
    ))
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::FlybyBodyLookup(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for flyby transfer: {other:?}"
            )));
        }
    };

    Ok(FlybyResult {
        body: normalize_body_id(body),
        v_inf_in: v_inf,
        v_inf_mag: norm3(v_inf),
        v_inf_out: payload.result.v_inf_out,
        turning_angle_rad: payload.result.turning_angle,
        turning_angle_deg: payload.result.turning_angle.to_degrees(),
        eccentricity: payload.result.eccentricity,
        semi_major_axis_km: payload.result.semi_major_axis,
        periapsis_radius_km: payload.result.periapsis_radius,
        periapsis_altitude_km: payload.result.periapsis_radius - payload.body_radius_km,
        impact_parameter_km: payload.result.impact_parameter,
        beta_rad: beta,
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
    let request = TransferRequest::from_spec(TransferSpec::tisserand_body_lookup(
        body_names.clone(),
        v_inf_range,
        n_vinf,
        n_points,
    ))
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let grids = match result.outcome() {
        TransferOutcome::TisserandBodyLookup(grids) => grids.as_slice(),
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for Tisserand transfer: {other:?}"
            )));
        }
    };

    let mut out = Vec::new();
    for (idx, grid) in grids.iter().enumerate() {
        let color = colors
            .as_ref()
            .and_then(|palette| palette.get(idx))
            .cloned()
            .unwrap_or_else(|| "#888888".to_owned());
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
            color,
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
        central_body: None,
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
#[pyo3(signature = (
    body_indices,
    body_tables,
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
    body_tables: &Bound<'py, PyList>,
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
    let ephemeris = parse_body_tables(body_tables)?;
    let custom_target = custom_target.map(parse_custom_target_spec).transpose()?;
    let (sequence, sequence_body_ids) = sequence_from_indices(
        body_indices,
        &ephemeris,
        custom_target.as_ref().map(|target| target.body_id.as_str()),
    )?;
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
    let problem = MgaProblemDefinition::from_explicit_ephemeris(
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
        ephemeris.clone(),
        custom_target.clone(),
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
        .map(|result| build_mga_solution(result, &sequence_body_ids, result.feasible, None, None))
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
    body_tables,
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
    body_tables: &Bound<'py, PyList>,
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
    let ephemeris = parse_body_tables(body_tables)?;
    let custom_target = custom_target.map(parse_custom_target_spec).transpose()?;
    let (sequence_spec, sequence_body_ids) = sequence_from_names(
        sequence,
        &ephemeris,
        custom_target.as_ref().map(|target| target.body_id.as_str()),
    )?;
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
    let problem = MgaProblemDefinition::from_explicit_ephemeris(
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
        ephemeris.clone(),
        custom_target.clone(),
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
        .map(|r| build_mga_solution(r, &sequence_body_ids, true, None, Some(mu_central)))
        .collect();

    Ok(MgaOptimizeResult {
        sequence: sequence_body_ids,
        central_body: None,
        mu_central: Some(mu_central),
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
    let trajectory_model = MgaTrajectoryModel::parse(trajectory_model)
        .ok_or_else(|| PyValueError::new_err("trajectory_model must be one of: mgadsm, mga"))?;
    let mission_mode = MgaMissionMode::parse(mission_mode).ok_or_else(|| {
        PyValueError::new_err(
            "mission_mode must be one of: orbit_insertion, total_dv_orbit_insertion, rendezvous, total_dv_rendezvous, asteroid_target, time2aus",
        )
    })?;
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
    let request = TransferRequest::from_spec(TransferSpec {
        strategy: TransferStrategySpec::MgaNamedSequence {
            sequence: sequence
                .into_iter()
                .map(|body| normalize_body_id(&body))
                .collect(),
            t0_bounds,
            total_tof_upper_seconds,
            central_body: central_body.map(|body| normalize_body_id(body)),
            launch_vinf_bounds,
            tof_bounds_days,
            launch_dir_u_bounds,
            launch_dir_v_bounds,
            tof_bounds_per_leg_days,
            alpha_bounds_per_leg,
            rp_bounds_per_flyby,
            gamma_bounds_per_flyby,
            total_tof_bounds_days,
            trajectory_model,
            mission_mode,
            custom_target: custom_target.map(parse_custom_target_spec).transpose()?,
            departure_altitude_km,
            arrival_altitude_km,
            arrival_eccentricity,
            max_c3,
            max_arrival_vinf,
            algorithm: algorithm_options,
            mu_central,
            ephemeris_n_samples,
        },
    })
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::MgaNamedSequence(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for MGA transfer: {other:?}"
            )));
        }
    };

    let mut feasible_results = payload
        .optimization
        .results
        .iter()
        .filter(|candidate| candidate.feasible)
        .cloned()
        .collect::<Vec<_>>();
    feasible_results.sort_by(|left, right| {
        left.total_dv
            .partial_cmp(&right.total_dv)
            .unwrap_or(Ordering::Equal)
    });
    let solutions = feasible_results
        .iter()
        .take(20)
        .map(|candidate| {
            build_mga_solution(
                candidate,
                payload.sequence_body_ids.as_slice(),
                true,
                Some(payload.central_body.as_str()),
                Some(payload.mu),
            )
        })
        .collect::<Vec<_>>();

    Ok(MgaOptimizeResult {
        sequence: payload.sequence_body_ids.clone(),
        central_body: Some(payload.central_body.clone()),
        mu_central: Some(payload.mu),
        trajectory_model: trajectory_model.as_str().to_owned(),
        mission_mode: feasible_results
            .first()
            .map(|candidate| candidate.mission_mode.as_str())
            .unwrap_or(mission_mode.as_str())
            .to_owned(),
        algorithm_used: payload.optimization.algorithm_used.clone(),
        solutions,
        best_dv: feasible_results
            .first()
            .map(|candidate| candidate.total_dv)
            .unwrap_or(f64::INFINITY),
        f_evals: payload.optimization.f_evals,
        family_assignments_considered: payload.optimization.family_assignments_considered,
        converged: payload.optimization.converged && !feasible_results.is_empty(),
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
    let mut extracted_legs: Vec<MgaLegData> = Vec::with_capacity(legs.len());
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
        extracted_legs.push(MgaLegData {
            departure_state: leg_departure_state,
            departure_epoch,
            arrival_epoch,
            dsm_epoch,
            dsm_state_post,
        });
    }
    let (all_times, all_states) = propagate_mga_leg_data(
        py,
        launch_epoch,
        extracted_legs,
        samples_per_leg,
        mu_central,
    )?;

    Ok(MgaPropagationResult {
        times: all_times,
        states: all_states,
        sequence: normalized_sequence,
        departure_state: initial_departure_state.to_vec(),
    })
}

#[pyfunction]
#[pyo3(signature = (solution, ctx, *, samples_per_leg = 300))]
fn propagate_mga_transfer_solution<'py>(
    py: Python<'py>,
    solution: &MgaSolution,
    ctx: &PyContext,
    samples_per_leg: usize,
) -> PyResult<MgaTransferPropagationResult> {
    let ctx_handle = ctx.inner;
    if solution.legs.is_empty() {
        return Err(PyValueError::new_err(
            "MGA transfer propagation requires at least one leg",
        ));
    }

    let mut sequence = Vec::with_capacity(solution.legs.len() + 1);
    sequence.push(normalize_body_id(&solution.legs[0].departure_body));
    for leg in &solution.legs {
        sequence.push(normalize_body_id(&leg.arrival_body));
    }

    let launch_epoch = solution.launch_epoch;
    let central_body = solution
        .central_body
        .as_deref()
        .map(normalize_body_id)
        .unwrap_or_else(|| {
            ctx_handle.bodies().infer_central_body(
                sequence.first().map(String::as_str).unwrap_or("sun"),
                sequence.last().map(String::as_str).unwrap_or("sun"),
            )
        });
    let mu_central = if let Some(mu_central) = solution.mu_central {
        mu_central
    } else {
        ctx_handle
            .bodies()
            .get(&central_body)
            .ok_or_else(|| PyValueError::new_err(format!("Unknown central body '{central_body}'")))?
            .mu_km3_s2
    };
    let extracted_legs = solution
        .legs
        .iter()
        .map(|leg| -> PyResult<MgaLegData> {
            let departure_state = read_state_vec6("departure_state", &leg.departure_state)?;
            let dsm_state_post = leg
                .dsm_state_post
                .as_ref()
                .map(|values| read_state_vec6("dsm_state_post", values))
                .transpose()?;
            Ok(MgaLegData {
                departure_state,
                departure_epoch: leg.departure_epoch,
                arrival_epoch: leg.arrival_epoch,
                dsm_epoch: leg.dsm_epoch.unwrap_or(leg.departure_epoch),
                dsm_state_post,
            })
        })
        .collect::<PyResult<Vec<_>>>()?;
    let (all_times, all_states) = propagate_mga_leg_data(
        py,
        launch_epoch,
        extracted_legs,
        samples_per_leg.max(20),
        mu_central,
    )?;
    let trajectory = make_translational_trajectory(
        all_times.clone(),
        all_states.clone(),
        &central_body,
        launch_epoch,
    )?;
    let absolute_epochs = all_times
        .iter()
        .map(|offset| launch_epoch + *offset)
        .collect::<Vec<_>>();
    let mut render_bodies = Vec::<String>::new();
    for body in std::iter::once(central_body.as_str()).chain(
        sequence
            .iter()
            .map(String::as_str)
            .filter(|body| *body != "custom_target"),
    ) {
        if !render_bodies.iter().any(|existing| existing == body) {
            render_bodies.push(body.to_string());
        }
    }
    let render_bodies_for_query = render_bodies.clone();
    let absolute_epochs_for_query = absolute_epochs.clone();
    let observer_body = central_body.clone();
    let body_states = py
        .detach(move || {
            let body_name_refs = render_bodies_for_query
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>();
            ctx_handle.bodies().states_for_bodies(
                &body_name_refs,
                &absolute_epochs_for_query,
                &observer_body,
                "ECLIPJ2000",
                &ctx_handle,
            )
        })
        .map_err(to_py_err)?;
    let mut body_ephemeris = Vec::with_capacity(render_bodies.len());
    for body in &render_bodies {
        let states = body_states.body_states(body).ok_or_else(|| {
            PyValueError::new_err(format!("Missing propagated ephemeris for body '{body}'"))
        })?;
        let rows = states
            .chunks_exact(6)
            .map(|state| state.to_vec())
            .collect::<Vec<_>>();
        body_ephemeris.push((
            body.clone(),
            make_translational_trajectory(all_times.clone(), rows, &central_body, launch_epoch)?,
        ));
    }

    Ok(MgaTransferPropagationResult {
        trajectory,
        body_ephemeris,
        sequence,
        launch_epoch,
        total_tof_days: solution.total_tof_days,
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
        body: String::new(),
        v_inf_in: v_inf,
        v_inf_mag: norm3(v_inf),
        v_inf_out: result.v_inf_out,
        turning_angle_rad: result.turning_angle,
        turning_angle_deg: result.turning_angle.to_degrees(),
        eccentricity: result.eccentricity,
        semi_major_axis_km: result.semi_major_axis,
        periapsis_radius_km: result.periapsis_radius,
        periapsis_altitude_km: f64::NAN,
        impact_parameter_km: result.impact_parameter,
        beta_rad: beta,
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
    m.add_function(wrap_pyfunction!(solve_lambert_trajectory_transfer, m)?)?;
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
    m.add_function(wrap_pyfunction!(enumerate_mga_sequences_native, m)?)?;
    m.add_function(wrap_pyfunction!(solve_mga_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(propagate_mga, m)?)?;
    m.add_function(wrap_pyfunction!(propagate_mga_transfer_solution, m)?)?;
    m.add_function(wrap_pyfunction!(sample_two_body_kepler_arc, m)?)?;
    m.add_function(wrap_pyfunction!(batch_cartesian_to_coe, m)?)?;
    m.add_function(wrap_pyfunction!(batch_coe_to_cartesian, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::{
        bodies::BodyRegistry,
        context::Context,
        dynamics::context::{StateLayout, UnitSystem},
        errors::LeibnizResult,
        spice::SpiceBackend,
        trajectory::{
            Frame, FrameAxes, FrameOrigin, InertialAxes, Trajectory as CoreTrajectory,
            TrajectoryMetadata,
        },
    };
    use numpy::{PyArray1, PyArrayMethods};
    use pyo3::{
        Python,
        types::{PyAnyMethods, PyModule},
    };

    use super::{
        propagate_mga_transfer_solution, register, solve_lambert,
        solve_lambert_trajectory_transfer, solve_lambert_transfer, solve_mga_transfer,
    };
    use crate::types::{context::PyContext, trajectory::Trajectory as PyTrajectory};

    struct MockSpice;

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
            fn absolute_state(body: &str, et: f64) -> LeibnizResult<[f64; 6]> {
                match body {
                    "10" => Ok([0.0; 6]),
                    "3" | "399" => Ok([100_000.0 + et, 5_000.0, 0.0, 0.0, 30.0, 0.0]),
                    "4" | "499" => Ok([10_000.0, 150_000.0 + 0.5 * et, 0.0, -20.0, 0.0, 0.0]),
                    other => Err(native_core::errors::LeibnizError::validation(format!(
                        "unsupported target {other}"
                    ))),
                }
            }

            let target_state = absolute_state(target, et)?;
            let observer_state = absolute_state(observer, et)?;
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

    fn inertial_py_trajectory(
        epoch_et: f64,
        times: [f64; 2],
        states: [[f64; 6]; 2],
    ) -> PyTrajectory {
        let frame = Frame::new(
            FrameOrigin::CentralBody("sun".to_string()),
            FrameAxes::Inertial(InertialAxes::J2000),
        );
        let flat_states = states
            .into_iter()
            .flat_map(|state| state.into_iter())
            .collect::<Vec<_>>();
        let inner = CoreTrajectory::new(
            times.to_vec(),
            flat_states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(epoch_et),
                state_layout: StateLayout::Translational6,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            None,
        )
        .expect("test trajectory should build");
        PyTrajectory { inner }
    }

    #[test]
    fn register_still_exports_transfer_entrypoints() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_transfers").unwrap();
            register(&module.as_borrowed()).unwrap();
            for name in [
                "solve_lambert",
                "solve_lambert_transfer",
                "solve_lambert_trajectory_transfer",
                "solve_porkchop_transfer",
                "solve_mga_transfer",
                "propagate_mga_transfer_solution",
            ] {
                assert!(module.getattr(name).is_ok(), "missing export {name}");
            }
            for name in ["solve_mga", "solve_mga_global"] {
                assert!(
                    module.getattr(name).is_err(),
                    "legacy explicit-ephemeris MGA entrypoint should not be exported: {name}"
                );
            }
        });
    }

    #[test]
    fn solve_lambert_keeps_explicit_numeric_utility_context_free() {
        Python::initialize();
        Python::attach(|py| {
            let r1 = PyArray1::from_vec(py, vec![7000.0, 0.0, 0.0]);
            let r2 = PyArray1::from_vec(py, vec![0.0, 9000.0, 0.0]);

            let result = solve_lambert(
                py,
                r1.readonly(),
                r2.readonly(),
                3600.0,
                398600.4418,
                0,
                true,
                "short",
                "right",
            )
            .expect("explicit numeric Lambert should remain a direct utility");

            assert_eq!(result.revolutions, 0);
            assert_eq!(result.path, "short");
        });
    }

    #[test]
    fn solve_lambert_transfer_uses_named_body_service_boundary() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let result = solve_lambert_transfer(
                py, "earth", "mars", 0.0, 86_400.0, None, 0, true, "short", "right", &ctx,
            )
            .expect("named-body Lambert should execute through the transfer service");

            assert_eq!(result.central_body, "sun");
            assert!(result.mu.is_finite());
            assert_eq!(result.departure_state.state_layout, "translational6");
            assert_eq!(result.arrival_state.state_layout, "translational6");
            assert!(
                result
                    .departure_state
                    .state_vector()
                    .iter()
                    .all(|value| value.is_finite())
            );
            assert!(
                result
                    .arrival_state
                    .state_vector()
                    .iter()
                    .all(|value| value.is_finite())
            );
        });
    }

    #[test]
    fn solve_lambert_trajectory_transfer_uses_history_backed_service_boundary() {
        Python::initialize();
        Python::attach(|py| {
            let departure = inertial_py_trajectory(
                0.0,
                [0.0, 86_400.0],
                [
                    [100_000.0, 5_000.0, 0.0, 0.0, 30.0, 0.0],
                    [186_400.0, 5_000.0, 0.0, 0.0, 30.0, 0.0],
                ],
            );
            let arrival = inertial_py_trajectory(
                0.0,
                [0.0, 86_400.0],
                [
                    [10_000.0, 150_000.0, 0.0, -20.0, 0.0, 0.0],
                    [10_000.0, 193_200.0, 0.0, -20.0, 0.0, 0.0],
                ],
            );
            let ctx = test_context();

            let result = solve_lambert_trajectory_transfer(
                py,
                &departure,
                &arrival,
                0.0,
                86_400.0,
                1.327_124_400_18e11,
                &ctx,
                0,
                true,
                "short",
                "right",
            )
            .expect("trajectory-backed Lambert should execute through the transfer service");

            assert!(result.mu.is_finite());
            assert_eq!(result.departure_state.state_layout, "translational6");
            assert_eq!(result.arrival_state.state_layout, "translational6");
        });
    }

    #[test]
    fn solve_mga_transfer_runs_without_python_body_state_fallback() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let result = solve_mga_transfer(
                py,
                vec!["earth".into(), "mars".into()],
                [0.0, 0.0],
                120.0 * 86_400.0,
                None,
                [0.0, 20.0],
                [30.0, 120.0],
                [0.0, 1.0],
                [0.0, 1.0],
                None,
                None,
                None,
                None,
                None,
                "mga",
                "total_dv_orbit_insertion",
                None,
                200.0,
                300.0,
                0.0,
                None,
                None,
                0,
                true,
                false,
                true,
                false,
                1,
                "sqp",
                None,
                0,
                1,
                false,
                1,
                5,
                1.0e-5,
                1,
                0.01,
                0,
                8,
                &ctx,
            )
            .expect("named-body MGA should run through the transfer service without Python fallback state lookup");

            assert_eq!(
                result.sequence,
                vec!["earth".to_string(), "mars".to_string()]
            );
            assert_eq!(result.central_body.as_deref(), Some("sun"));
            assert!(
                result
                    .mu_central
                    .is_some_and(|mu| mu.is_finite() && mu > 0.0)
            );
        });
    }

    #[test]
    fn propagate_mga_transfer_solution_materializes_body_ephemeris_in_native_code() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let optimize_result = solve_mga_transfer(
                py,
                vec!["earth".into(), "mars".into()],
                [0.0, 0.0],
                120.0 * 86_400.0,
                None,
                [0.0, 20.0],
                [30.0, 120.0],
                [0.0, 1.0],
                [0.0, 1.0],
                None,
                None,
                None,
                None,
                None,
                "mga",
                "total_dv_orbit_insertion",
                None,
                200.0,
                300.0,
                0.0,
                None,
                None,
                0,
                true,
                false,
                true,
                false,
                1,
                "sqp",
                None,
                0,
                1,
                false,
                1,
                5,
                1.0e-5,
                1,
                0.01,
                0,
                8,
                &ctx,
            )
            .expect("named-body MGA should build a solution for propagation");

            let solution = optimize_result
                .solutions
                .first()
                .expect("MGA optimization should return at least one solution")
                .clone();
            let propagated = propagate_mga_transfer_solution(py, &solution, &ctx, 32)
                .expect("propagation should succeed");

            assert_eq!(
                propagated.sequence,
                vec!["earth".to_string(), "mars".to_string()]
            );
            assert!(
                propagated
                    .body_ephemeris
                    .iter()
                    .any(|(name, _)| name == "sun"),
                "native propagation should materialize central-body ephemeris"
            );
            assert_eq!(
                propagated.trajectory.inner.metadata().epoch_et,
                Some(solution.launch_epoch)
            );
        });
    }

    #[test]
    fn compute_flyby_transfer_releases_gil_before_service_execution() {
        let source = include_str!("transfers.rs");
        let start = source
            .find("fn compute_flyby_transfer")
            .expect("compute_flyby_transfer should exist");
        let end = source[start..]
            .find("fn compute_tisserand_grids_transfer")
            .map(|offset| start + offset)
            .expect("compute_tisserand_grids_transfer should delimit the flyby binding");
        let flyby_binding = &source[start..end];

        assert!(
            flyby_binding.contains(".detach("),
            "service-backed flyby binding must release the GIL before native execution"
        );
    }
}
