use native_core::{
    dynamics::transfers::{
        LambertPorkchopRequest, LambertRequest, LambertService, LambertSpec, MultiRevBranch,
        TransferOutcome, TransferPath, TransferRequest, TransferService, TransferSpec,
        TransferStrategySpec,
        flyby::{arrival_delta_v, departure_delta_v, unpowered_flyby},
        kepler::{OrbitalElements, ic2par_ta, par2ic, true_anomaly_to_eccentric_anomaly},
        mga::{
            MgaAlgorithmKind, MgaAlgorithmOptions, MgaFamilySearchOptions, MgaMissionMode,
            MgaTrajectoryModel,
        },
        tisserand::{TisserandBodySpec, compute_multi_body_grids},
    },
    math::{
        numerics::math::norm3,
        optimization::{SqpOptions, de::DeOptions, mbh::MbhOptions},
    },
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use super::transfer_mga::{build_mga_solution, parse_custom_target_spec};
use crate::{
    support::{
        common::to_py_err,
        py_arrays::{
            flat_to_pyarray2, parse_matrix_2d_flat_with_cols, parse_state_samples_6, parse_vec3,
            validate_finite_array,
        },
    },
    types::{
        dynamics::{
            trajectory::Trajectory as PyTrajectory,
            transfer::{
                DeltaVResult, FlybyResult, LambertSolution, LambertTrajectoryTransferSolution,
                LambertTransferPropagationResult, LambertTransferSolution, MgaOptimizeResult,
                MgaSequenceEnumResult, MgaSolution, MgaTransferPropagationResult, PorkchopResult,
                TisserandBodyGrid, TisserandContour,
            },
        },
        mission::spacecraft::PySpacecraftState,
        runtime::context::PyContext,
    },
};

pub(super) fn normalize_body_id(value: &str) -> String {
    value.trim().to_ascii_lowercase()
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
        r1: parse_vec3("r1", r1)?,
        r2: parse_vec3("r2", r2)?,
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
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::lambert_body_lookup(
            departure_body.into(),
            arrival_body.into(),
            departure_et,
            arrival_et,
            central_body.map(|body| body.to_string()),
            revolutions,
            prograde,
            path,
            branch,
        ),
        ctx.inner,
    )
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
        departure_state: PySpacecraftState::from_core(payload.departure_state.clone()),
        arrival_state: PySpacecraftState::from_core(payload.arrival_state.clone()),
        mu: payload.mu,
        central_body: payload.central_body.clone(),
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
    samples_per_arc = 400,
    ctx,
))]
#[expect(clippy::too_many_arguments)]
fn solve_lambert_propagation_transfer(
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
    samples_per_arc: usize,
    ctx: &PyContext,
) -> PyResult<LambertTransferPropagationResult> {
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::lambert_propagation_body_lookup(
            departure_body.into(),
            arrival_body.into(),
            departure_et,
            arrival_et,
            central_body.map(|body| body.to_string()),
            revolutions,
            prograde,
            path,
            branch,
            samples_per_arc,
        ),
        ctx.inner,
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::LambertPropagationBodyLookup(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for Lambert propagation: {other:?}"
            )));
        }
    };

    let body_ephemeris = payload
        .body_ephemeris
        .iter()
        .map(|entry| {
            Ok((
                entry.body_id.clone(),
                PyTrajectory::from_core(entry.trajectory.clone())?,
            ))
        })
        .collect::<PyResult<Vec<_>>>()?;

    Ok(LambertTransferPropagationResult {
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
        central_body: payload.central_body.clone(),
        mu: payload.mu,
        departure_epoch: payload.departure_epoch,
        arrival_epoch: payload.arrival_epoch,
        departure_state: PySpacecraftState::from_core(payload.departure_state.clone()),
        arrival_state: PySpacecraftState::from_core(payload.arrival_state.clone()),
        trajectory: PyTrajectory::from_core(payload.trajectory.clone())?,
        body_ephemeris,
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
        departure_state: PySpacecraftState::from_core(payload.departure_state.clone()),
        arrival_state: PySpacecraftState::from_core(payload.arrival_state.clone()),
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
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::lambert_porkchop_body_lookup(
            departure_body.into(),
            arrival_body.into(),
            deps_slice.to_vec(),
            arrs_slice.to_vec(),
            central_body.map(|body| body.to_string()),
            revolutions,
            prograde,
            path,
            branch,
        ),
        ctx.inner,
    )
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
        departures: payload.solution.departures.clone(),
        arrivals: payload.solution.arrivals.clone(),
        best_departure_epoch: payload.solution.best_departure_epoch,
        best_arrival_epoch: payload.solution.best_arrival_epoch,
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
    let v_inf = parse_vec3("v_inf_in", v_inf_in)?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::flyby_body_lookup(body.into(), v_inf, periapsis_radius_km, beta),
        ctx.inner,
    )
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
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::tisserand_body_lookup(body_names.clone(), v_inf_range, n_vinf, n_points),
        ctx.inner,
    )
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
        departure_states: parse_state_samples_6("departure_states", &departure_states)?,
        arrival_states: parse_state_samples_6("arrival_states", &arrival_states)?,
        departures: validate_finite_array("departures", departures)?,
        arrivals: validate_finite_array("arrivals", arrivals)?,
        mu,
        revolutions,
        prograde,
        path,
        branch,
    };
    let solution = py
        .detach(move || {
            native_core::dynamics::transfers::lambert::porkchop::solve_porkchop(request)
        })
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
        departures: solution.departures,
        arrivals: solution.arrivals,
        best_departure_epoch: solution.best_departure_epoch,
        best_arrival_epoch: solution.best_arrival_epoch,
    })
}

#[pyfunction]
#[pyo3(signature = (
    departure_body,
    arrival_body,
    flyby_candidates,
    max_flybys = 2,
    allow_resonant = false,
    *,
    ctx,
))]
fn enumerate_mga_sequences_native(
    py: Python<'_>,
    departure_body: String,
    arrival_body: String,
    flyby_candidates: Vec<String>,
    max_flybys: usize,
    allow_resonant: bool,
    ctx: &PyContext,
) -> PyResult<MgaSequenceEnumResult> {
    let request = TransferRequest::from_spec(TransferSpec::mga_sequence_enumeration(
        departure_body,
        arrival_body,
        flyby_candidates,
        max_flybys,
        allow_resonant,
    ))
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.inner)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;
    let payload = match result.outcome() {
        TransferOutcome::MgaSequenceEnumeration(payload) => payload,
        other => {
            return Err(PyValueError::new_err(format!(
                "transfer service returned unexpected outcome for MGA enumeration: {other:?}"
            )));
        }
    };

    Ok(MgaSequenceEnumResult {
        departure_body: payload.departure_body.clone(),
        arrival_body: payload.arrival_body.clone(),
        flyby_candidates: payload.flyby_candidates.clone(),
        max_flybys: payload.max_flybys,
        allow_resonant: payload.allow_resonant,
        sequences: payload.sequences.clone(),
        count: payload.count,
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
    let request = TransferRequest::from_spec_with_context(
        TransferSpec {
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
        },
        ctx.inner,
    )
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

    let solutions = payload
        .solutions
        .iter()
        .map(build_mga_solution)
        .collect::<Vec<_>>();

    Ok(MgaOptimizeResult {
        sequence: payload.sequence_body_ids.clone(),
        central_body: Some(payload.central_body.clone()),
        mu_central: Some(payload.mu),
        trajectory_model: payload.trajectory_model.as_str().to_owned(),
        mission_mode: payload.mission_mode.as_str().to_owned(),
        algorithm_used: payload.algorithm_used.clone(),
        solutions,
        best_dv: payload.best_dv,
        f_evals: payload.f_evals,
        family_assignments_considered: payload.family_assignments_considered,
        converged: payload.converged,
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
    let spec =
        TransferSpec::mga_solution_propagation(solution.runtime.clone(), samples_per_leg.max(20));
    let request = TransferRequest::from_spec(spec).map_err(to_py_err)?;
    let ctx_handle = ctx.inner;
    let transfer_result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx_handle)?;
            TransferService::run(prepared)
        })
        .map_err(to_py_err)?;

    match transfer_result.outcome() {
        TransferOutcome::MgaSolutionPropagation(payload) => Ok(MgaTransferPropagationResult {
            trajectory: PyTrajectory::from_core(payload.trajectory.clone())?,
            body_ephemeris: payload
                .body_ephemeris
                .iter()
                .map(|entry| {
                    Ok((
                        entry.body_id.clone(),
                        PyTrajectory::from_core(entry.trajectory.clone())?,
                    ))
                })
                .collect::<PyResult<Vec<_>>>()?,
            sequence: payload.sequence_body_ids.clone(),
            launch_epoch: payload.launch_epoch,
            total_tof_days: payload.total_tof_days,
        }),
        other => Err(PyValueError::new_err(format!(
            "transfer service returned unexpected outcome for MGA propagation: {other:?}"
        ))),
    }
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
    let v_inf = parse_vec3("v_inf_in", v_inf_in)?;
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

    let (r, v) = par2ic(OrbitalElements::from_array([a, e, i, raan, aop, ea]), mu);
    Ok([r[0], r[1], r[2], v[0], v[1], v[2]].to_vec())
}

#[pyfunction]
fn cartesian_to_coe<'py>(
    r: PyReadonlyArray1<'py, f64>,
    v: PyReadonlyArray1<'py, f64>,
    mu: f64,
) -> PyResult<Vec<f64>> {
    let r_vec = parse_vec3("r", r)?;
    let v_vec = parse_vec3("v", v)?;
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
    let (slice, n) = parse_matrix_2d_flat_with_cols("states", &states, 6)?;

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

    let (slice, n) = parse_matrix_2d_flat_with_cols("elements", &elements, 6)?;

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
        let (r, v) = par2ic(
            OrbitalElements::from_array([a, e, i_rad, raan, aop, ea]),
            mu,
        );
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
    let spec = TisserandBodySpec {
        body_id: body_id.clone(),
        semi_major_axis_km,
        mu_body,
        radius_km,
    };
    spec.validate().map_err(to_py_err)?;
    Ok((spec, color))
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

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(solve_lambert, m)?)?;
    m.add_function(wrap_pyfunction!(solve_lambert_transfer, m)?)?;
    m.add_function(wrap_pyfunction!(solve_lambert_propagation_transfer, m)?)?;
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
    m.add_function(wrap_pyfunction!(propagate_mga_transfer_solution, m)?)?;
    m.add_function(wrap_pyfunction!(batch_cartesian_to_coe, m)?)?;
    m.add_function(wrap_pyfunction!(batch_coe_to_cartesian, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory as CoreTrajectory, TrajectoryMetadata},
        },
        environment::{
            bodies::BodyRegistry,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            spice::SpiceBackend,
        },
        runtime::{context::Context, errors::LeibnizResult},
    };
    use numpy::{PyArray1, PyArray2, PyArrayMethods};
    use pyo3::{
        Py, Python,
        types::{PyAnyMethods, PyDict, PyList, PyListMethods, PyModule},
    };

    use super::{
        batch_cartesian_to_coe, compute_tisserand_grids, propagate_mga_transfer_solution, register,
        solve_lambert, solve_lambert_trajectory_transfer, solve_lambert_transfer,
        solve_mga_transfer,
    };
    use crate::types::{
        dynamics::trajectory::Trajectory as PyTrajectory, runtime::context::PyContext,
    };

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
                    other => Err(native_core::runtime::errors::LeibnizError::validation(
                        format!("unsupported target {other}"),
                    )),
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
                "solve_lambert_propagation_transfer",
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
    fn batch_cartesian_to_coe_rejects_non_finite_state_matrices() {
        Python::initialize();
        Python::attach(|py| {
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
                    vec![1.0, 2.0, f64::NAN, 4.0, 5.0, 6.0],
                ],
            )
            .expect("states should allocate");

            let err = batch_cartesian_to_coe(py, states.readonly(), 398600.4418)
                .expect_err("batch conversion should reject non-finite state matrices");

            assert!(err.to_string().contains("finite"));
        });
    }

    #[test]
    fn compute_tisserand_grids_rejects_invalid_body_specs() {
        Python::initialize();
        Python::attach(|py| {
            let bodies = PyList::empty(py);
            let body = PyDict::new(py);
            body.set_item("body_id", "invalid")
                .expect("body_id should serialize");
            body.set_item("semi_major_axis_km", -1.0)
                .expect("semi-major axis should serialize");
            body.set_item("mu_body", 398600.4418)
                .expect("mu should serialize");
            body.set_item("radius_km", 6378.0)
                .expect("radius should serialize");
            bodies.append(body).expect("body should append");

            let err = compute_tisserand_grids(py, &bodies, [1.0, 5.0], 3, 16)
                .expect_err("invalid Tisserand bodies should be rejected");

            assert!(err.to_string().contains("semi_major_axis_km"));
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
            assert_eq!(result.departure_state.state_layout_id(), "translational6");
            assert_eq!(result.arrival_state.state_layout_id(), "translational6");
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
            assert_eq!(result.departure_state.state_layout_id(), "translational6");
            assert_eq!(result.arrival_state.state_layout_id(), "translational6");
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
    fn propagate_mga_transfer_solution_to_dict_serializes_body_ephemeris_trajectories() {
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

            let payload = Py::new(py, propagated)
                .expect("propagation result should allocate")
                .bind(py)
                .call_method0("to_dict")
                .expect("propagation result should serialize");
            let body_ephemeris = payload
                .get_item("body_ephemeris")
                .expect("serialized result should include body_ephemeris")
                .cast_into::<PyDict>()
                .expect("body_ephemeris should serialize as a dict");
            let sun = body_ephemeris
                .get_item("sun")
                .expect("body_ephemeris lookup should succeed");

            assert!(
                sun.get_item("times").is_ok(),
                "body ephemeris entries should serialize to canonical trajectory payload dicts"
            );
        });
    }

    #[test]
    fn enumerate_mga_sequences_native_uses_transfer_service_boundary() {
        let source = include_str!("transfers.rs");
        let start = source
            .find("fn enumerate_mga_sequences_native")
            .expect("enumerate_mga_sequences_native should exist");
        let end = source
            .find("fn solve_mga_transfer")
            .expect("solve_mga_transfer should delimit MGA enumeration binding");
        let body = &source[start..end];

        assert!(
            body.contains("TransferRequest::from_spec("),
            "named-body MGA enumeration should build a canonical transfer request"
        );
        assert!(
            body.contains("TransferService::prepare_with_context"),
            "named-body MGA enumeration should execute through TransferService"
        );
        assert!(
            !body.contains("EnumerationConfig"),
            "bindings should not own MGA sequence enumeration orchestration"
        );
    }

    #[test]
    fn propagate_mga_transfer_solution_does_not_reconstruct_runtime_world_in_bindings() {
        let source = include_str!("transfers.rs");
        let start = source
            .find("fn propagate_mga_transfer_solution")
            .expect("propagate_mga_transfer_solution should exist");
        let end = source[start..]
            .find("fn compute_flyby")
            .map(|offset| start + offset)
            .expect("compute_flyby should delimit MGA transfer propagation binding");
        let body = &source[start..end];

        assert!(
            !body.contains("infer_central_body("),
            "MGA transfer propagation binding should not infer central bodies; native core should own runtime lookup"
        );
        assert!(
            !body.contains("states_for_bodies("),
            "MGA transfer propagation binding should not materialize body ephemerides directly; native core should own runtime assembly"
        );
        assert!(
            !body.contains("MgaPropagationLegSpec"),
            "MGA transfer propagation binding should not rebuild transfer leg DTOs once the transfer-owned runtime product exists"
        );
        assert!(
            !body.contains("read_state_vec6("),
            "MGA transfer propagation binding should not reparse raw six-vectors from Python DTOs"
        );
        assert!(
            !body.contains("solution.legs"),
            "MGA transfer propagation binding should not reconstruct propagation state from Python-visible solution leg lists"
        );
        assert!(
            body.contains("TransferRequest::from_spec("),
            "MGA transfer propagation should build a canonical transfer request"
        );
        assert!(
            body.contains("TransferService::prepare_with_context"),
            "MGA transfer propagation should execute through TransferService"
        );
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
