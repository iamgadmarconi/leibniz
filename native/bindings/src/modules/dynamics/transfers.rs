use native_core::{
    dynamics::transfers::{
        LambertPorkchopRequest, LambertPorkchopSolution, LambertRequest, LambertService,
        LambertSpec, MultiRevBranch, ORBITAL_STATE_ROW_WIDTH, OrbitalStateBatchShape,
        OrbitalStateConversionService, TransferOutcome, TransferPath, TransferRequest,
        TransferService, TransferSpec, TransferStrategySpec, TransferWorkBudget,
        TrueAnomalyOrbitalElements,
        flyby::{arrival_delta_v, departure_delta_v, unpowered_flyby},
        mga::MgaAlgorithmOptions,
        tisserand::{TisserandBodySpec, compute_multi_body_grids},
    },
    environment::bodies::BodyRegistryKey,
    math::numerics::math::norm3,
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

use super::transfer_mga::build_mga_solution;
use crate::{
    support::{
        py_arrays::{
            flat_to_pyarray2, matrix_2d_shape, parse_matrix_2d_flat_with_cols,
            parse_state_samples_6, parse_vec3, validate_finite_array,
        },
        py_errors::to_py_err,
    },
    types::{
        dynamics::{
            trajectory::Trajectory as PyTrajectory,
            transfer::{
                DeltaVResult, FlybyResult, LambertSolution, LambertTrajectoryTransferSolution,
                LambertTransferPropagationResult, LambertTransferSolution, MgaBoundsConfig,
                MgaMissionConfig, MgaOptimizeResult, MgaOptimizerOptions, MgaSequenceConfig,
                MgaSequenceEnumResult, MgaSolution, MgaTransferPropagationResult, PorkchopResult,
                TisserandBodyGrid, TisserandContour,
            },
        },
        mission::spacecraft::PySpacecraftState,
        runtime::context::PyContext,
    },
};

fn body_key(value: &str, label: &str) -> PyResult<BodyRegistryKey> {
    BodyRegistryKey::new(value).map_err(|error| PyValueError::new_err(format!("{label}: {error}")))
}

fn optional_body_key(value: Option<&str>, label: &str) -> PyResult<Option<BodyRegistryKey>> {
    value.map(|value| body_key(value, label)).transpose()
}

fn body_keys(values: Vec<String>, label: &str) -> PyResult<Vec<BodyRegistryKey>> {
    values
        .into_iter()
        .enumerate()
        .map(|(index, value)| body_key(&value, &format!("{label}[{index}]")))
        .collect()
}

fn project_porkchop_result(
    solution: &LambertPorkchopSolution,
    central_body: Option<String>,
) -> PorkchopResult {
    let best = solution.best_cell();
    PorkchopResult {
        central_body,
        c3_departure_flat: solution.c3_departure_grid().to_vec(),
        v_inf_arrival_flat: solution.v_inf_arrival_grid().to_vec(),
        tof_days_flat: solution.tof_days_grid().to_vec(),
        n_departures: solution.n_departures(),
        n_arrivals: solution.n_arrivals(),
        feasible_count: solution.feasible_count(),
        best_departure_index: best.map(|cell| cell.dep_idx),
        best_arrival_index: best.map(|cell| cell.arr_idx),
        best_c3_departure: best.map(|cell| cell.c3_departure),
        best_v_inf_arrival: best.map(|cell| cell.v_inf_arrival),
        best_tof_days: best.map(|cell| cell.tof_days),
        departures: solution.departures().to_vec(),
        arrivals: solution.arrivals().to_vec(),
        best_departure_epoch: solution.best_departure_epoch(),
        best_arrival_epoch: solution.best_arrival_epoch(),
    }
}

#[pyfunction(name = "_validate_transfer_porkchop_grid")]
fn validate_transfer_porkchop_grid(departure_count: usize, arrival_count: usize) -> PyResult<()> {
    let budget = TransferWorkBudget::default();
    let cells = budget
        .checked_grid_cells(
            "Lambert porkchop grid",
            &[
                ("departure sample count", departure_count, 1),
                ("arrival sample count", arrival_count, 1),
            ],
        )
        .map_err(to_py_err)?;
    budget
        .checked_solver_work("Lambert porkchop solve", &[("Lambert solves", cells)])
        .map_err(to_py_err)?;
    Ok(())
}

#[pyfunction(name = "_validate_transfer_tisserand_grid")]
fn validate_transfer_tisserand_grid(
    body_count: usize,
    contour_count: usize,
    points_per_contour: usize,
) -> PyResult<()> {
    TransferWorkBudget::default()
        .checked_grid_cells(
            "Tisserand contour grid",
            &[
                ("Tisserand body count", body_count, 1),
                ("Tisserand contour count", contour_count, 1),
                ("Tisserand points per contour", points_per_contour, 1),
            ],
        )
        .map_err(to_py_err)?;
    Ok(())
}

#[pyfunction(name = "_validate_mga_sequence_enumeration")]
#[pyo3(signature = (departure_body, arrival_body, flyby_candidates, max_flybys, allow_resonant=false))]
fn validate_mga_sequence_enumeration(
    departure_body: String,
    arrival_body: String,
    flyby_candidates: Vec<String>,
    max_flybys: usize,
    allow_resonant: bool,
) -> PyResult<()> {
    let departure_body = body_key(&departure_body, "departure_body")?;
    let arrival_body = body_key(&arrival_body, "arrival_body")?;
    let flyby_candidates = body_keys(flyby_candidates, "flyby_candidates")?;
    TransferRequest::from_spec(TransferSpec::mga_sequence_enumeration(
        departure_body,
        arrival_body,
        flyby_candidates,
        max_flybys,
        allow_resonant,
    ))
    .map_err(to_py_err)?;
    Ok(())
}

#[pyfunction(name = "_validate_mga_sequence_length")]
fn validate_mga_sequence_length(sequence_len: usize) -> PyResult<()> {
    let budget = TransferWorkBudget::default();
    budget
        .validate_axis_count("MGA sequence body count", sequence_len, 2)
        .map_err(to_py_err)?;
    budget
        .validate_recursion_depth("MGA sequence leg count", sequence_len - 1)
        .map_err(to_py_err)?;
    Ok(())
}

#[pyfunction]
#[pyo3(signature = (r1, r2, tof_seconds, mu, revolutions = 0, prograde = true, path = "short", branch = "right"))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
        v1: solution.v1(),
        v2: solution.v2(),
        extremal_distances: solution.extremal_distances(),
        solver: solution.solver().as_str().to_owned(),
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    let departure_body = body_key(departure_body, "departure_body")?;
    let arrival_body = body_key(arrival_body, "arrival_body")?;
    let central_body = optional_body_key(central_body, "central_body")?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::lambert_body_lookup(
            departure_body.clone(),
            arrival_body.clone(),
            departure_et,
            arrival_et,
            central_body,
            revolutions,
            prograde,
            path,
            branch,
        ),
        ctx.get(),
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
        v1: payload.solution.v1(),
        v2: payload.solution.v2(),
        extremal_distances: payload.solution.extremal_distances(),
        solver: payload.solution.solver().as_str().to_owned(),
        prograde,
        path: path.as_str().to_owned(),
        branch: branch.as_str().to_owned(),
        revolutions,
        departure_body: departure_body.to_string(),
        arrival_body: arrival_body.to_string(),
        departure_epoch: departure_et,
        arrival_epoch: arrival_et,
        departure_state: PySpacecraftState::from_core(payload.departure_state.clone()),
        arrival_state: PySpacecraftState::from_core(payload.arrival_state.clone()),
        mu: payload.mu,
        central_body: payload.central_body.to_string(),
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    let departure_body = body_key(departure_body, "departure_body")?;
    let arrival_body = body_key(arrival_body, "arrival_body")?;
    let central_body = optional_body_key(central_body, "central_body")?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::lambert_propagation_body_lookup(
            departure_body,
            arrival_body,
            departure_et,
            arrival_et,
            central_body,
            revolutions,
            prograde,
            path,
            branch,
            samples_per_arc,
        ),
        ctx.get(),
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
                entry.body_id.to_string(),
                PyTrajectory::from_core(entry.trajectory.clone())?,
            ))
        })
        .collect::<PyResult<Vec<_>>>()?;

    Ok(LambertTransferPropagationResult {
        v1: payload.solution.v1(),
        v2: payload.solution.v2(),
        extremal_distances: payload.solution.extremal_distances(),
        solver: payload.solution.solver().as_str().to_owned(),
        prograde,
        path: path.as_str().to_owned(),
        branch: branch.as_str().to_owned(),
        revolutions,
        departure_body: payload.departure_body.to_string(),
        arrival_body: payload.arrival_body.to_string(),
        central_body: payload.central_body.to_string(),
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
        v1: payload.solution.v1(),
        v2: payload.solution.v2(),
        extremal_distances: payload.solution.extremal_distances(),
        solver: payload.solution.solver().as_str().to_owned(),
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    validate_transfer_porkchop_grid(departure_epochs.len()?, arrival_epochs.len()?)?;
    let deps_slice = departure_epochs.as_slice()?;
    let arrs_slice = arrival_epochs.as_slice()?;
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let departure_body = body_key(departure_body, "departure_body")?;
    let arrival_body = body_key(arrival_body, "arrival_body")?;
    let central_body = optional_body_key(central_body, "central_body")?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::lambert_porkchop_body_lookup(
            departure_body,
            arrival_body,
            deps_slice.to_vec(),
            arrs_slice.to_vec(),
            central_body,
            revolutions,
            prograde,
            path,
            branch,
        ),
        ctx.get(),
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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

    Ok(project_porkchop_result(
        &payload.solution,
        Some(payload.central_body.to_string()),
    ))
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
    let body = body_key(body, "body")?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::flyby_body_lookup(body.clone(), v_inf, periapsis_radius_km, beta),
        ctx.get(),
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
        body: body.to_string(),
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
    validate_transfer_tisserand_grid(body_names.len(), n_vinf, n_points)?;
    let body_names = body_keys(body_names, "body_names")?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec::tisserand_body_lookup(body_names, v_inf_range, n_vinf, n_points),
        ctx.get(),
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
            body_id: grid.body_id.to_string(),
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
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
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
    let departure_state_count = departure_states.as_array().nrows();
    let arrival_state_count = arrival_states.as_array().nrows();
    validate_transfer_porkchop_grid(departure_state_count, arrival_state_count)?;
    if departures.len()? != departure_state_count || arrivals.len()? != arrival_state_count {
        return Err(PyValueError::new_err(
            "Lambert porkchop state and epoch axes must have matching lengths",
        ));
    }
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

    Ok(project_porkchop_result(&solution, None))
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
    let departure_body = body_key(&departure_body, "departure_body")?;
    let arrival_body = body_key(&arrival_body, "arrival_body")?;
    let flyby_candidates = body_keys(flyby_candidates, "flyby_candidates")?;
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
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
        departure_body: payload.departure_body.to_string(),
        arrival_body: payload.arrival_body.to_string(),
        flyby_candidates: payload
            .flyby_candidates
            .iter()
            .map(ToString::to_string)
            .collect(),
        max_flybys: payload.max_flybys,
        allow_resonant: payload.allow_resonant,
        sequences: payload
            .sequences
            .iter()
            .map(|sequence| sequence.iter().map(ToString::to_string).collect())
            .collect(),
        count: payload.count,
    })
}

#[pyfunction]
#[pyo3(signature = (
    sequence,
    *,
    bounds = None,
    mission = None,
    optimizer = None,
    ctx,
))]
fn solve_mga_transfer<'py>(
    py: Python<'py>,
    sequence: MgaSequenceConfig,
    bounds: Option<MgaBoundsConfig>,
    mission: Option<MgaMissionConfig>,
    optimizer: Option<MgaOptimizerOptions>,
    ctx: &PyContext,
) -> PyResult<MgaOptimizeResult> {
    let bounds = bounds.unwrap_or_default();
    let mission = mission.unwrap_or_default();
    let optimizer = optimizer.unwrap_or_default();
    let algorithm_options = optimizer.to_algorithm_options()?;
    solve_mga_transfer_with_algorithm(py, sequence, bounds, mission, algorithm_options, ctx)
}

fn solve_mga_transfer_with_algorithm(
    py: Python<'_>,
    sequence: MgaSequenceConfig,
    bounds: MgaBoundsConfig,
    mission: MgaMissionConfig,
    algorithm_options: MgaAlgorithmOptions,
    ctx: &PyContext,
) -> PyResult<MgaOptimizeResult> {
    let budget = TransferWorkBudget::default();
    let sequence_len = sequence.sequence.len();
    budget
        .validate_axis_count("MGA sequence body count", sequence_len, 2)
        .map_err(to_py_err)?;
    let n_legs = sequence_len - 1;
    budget
        .validate_recursion_depth("MGA sequence leg count", n_legs)
        .map_err(to_py_err)?;
    budget
        .checked_grid_cells(
            "MGA ephemeris grid",
            &[
                ("MGA sequence body count", sequence_len, 2),
                ("MGA ephemeris sample count", mission.ephemeris_n_samples, 2),
            ],
        )
        .map_err(to_py_err)?;
    let family_search = &algorithm_options.family_search;
    let enabled_path_count =
        usize::from(family_search.allow_short_way) + usize::from(family_search.allow_long_way);
    let enabled_branch_count = usize::from(family_search.allow_right_branch)
        + usize::from(family_search.allow_left_branch);
    let family_count = budget
        .checked_lambert_family_count(
            family_search.max_revolutions,
            enabled_path_count,
            enabled_branch_count,
        )
        .map_err(to_py_err)?;
    if family_count == 0 {
        return Err(PyValueError::new_err(
            "MGA family search must enable at least one Lambert family",
        ));
    }
    if family_search.max_family_combinations == 0 {
        return Err(PyValueError::new_err(
            "max_family_combinations must be positive",
        ));
    }
    budget
        .checked_family_assignment_work(n_legs, family_count, family_search.max_family_combinations)
        .map_err(to_py_err)?;
    for (label, bounds_len) in [
        (
            "tof_bounds_per_leg_days",
            bounds.tof_bounds_per_leg_days.as_ref().map(Vec::len),
        ),
        (
            "alpha_bounds_per_leg",
            bounds.alpha_bounds_per_leg.as_ref().map(Vec::len),
        ),
        (
            "rp_bounds_per_flyby",
            bounds.rp_bounds_per_flyby.as_ref().map(Vec::len),
        ),
        (
            "gamma_bounds_per_flyby",
            bounds.gamma_bounds_per_flyby.as_ref().map(Vec::len),
        ),
    ] {
        if let Some(bounds_len) = bounds_len {
            budget
                .validate_axis_count(label, bounds_len, 0)
                .map_err(to_py_err)?;
        }
    }
    let trajectory_model = mission.parse_trajectory_model()?;
    let mission_mode = mission.parse_mission_mode()?;
    let sequence_body_ids = body_keys(sequence.sequence, "sequence")?;
    let central_body = optional_body_key(sequence.central_body.as_deref(), "central_body")?;
    let request = TransferRequest::from_spec_with_context(
        TransferSpec {
            strategy: TransferStrategySpec::MgaNamedSequence {
                sequence: sequence_body_ids,
                t0_bounds: sequence.t0_bounds,
                total_tof_upper_seconds: sequence.total_tof_upper_seconds,
                central_body,
                launch_vinf_bounds: bounds.launch_vinf_bounds,
                tof_bounds_days: bounds.tof_bounds_days,
                launch_dir_u_bounds: bounds.launch_dir_u_bounds,
                launch_dir_v_bounds: bounds.launch_dir_v_bounds,
                tof_bounds_per_leg_days: bounds.tof_bounds_per_leg_days,
                alpha_bounds_per_leg: bounds.alpha_bounds_per_leg,
                rp_bounds_per_flyby: bounds.rp_bounds_per_flyby,
                gamma_bounds_per_flyby: bounds.gamma_bounds_per_flyby,
                total_tof_bounds_days: bounds.total_tof_bounds_days,
                trajectory_model,
                mission_mode,
                departure_altitude_km: mission.departure_altitude_km,
                arrival_altitude_km: mission.arrival_altitude_km,
                arrival_eccentricity: mission.arrival_eccentricity,
                max_c3: mission.max_c3,
                max_arrival_vinf: mission.max_arrival_vinf,
                algorithm: algorithm_options,
                mu_central: mission.mu_central,
                ephemeris_n_samples: mission.ephemeris_n_samples,
            },
        },
        ctx.get(),
    )
    .map_err(to_py_err)?;
    let result = py
        .detach(move || {
            let prepared = TransferService::prepare_with_context(request, ctx.get())?;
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
        sequence: payload
            .sequence_body_ids
            .iter()
            .map(ToString::to_string)
            .collect(),
        central_body: Some(payload.central_body.to_string()),
        mu_central: Some(payload.mu),
        trajectory_model: payload.trajectory_model.as_str().to_owned(),
        mission_mode: payload.mission_mode.as_str().to_owned(),
        algorithm_used: payload.algorithm_used.clone(),
        solutions,
        best_dv: payload.best_dv,
        f_evals: payload.f_evals,
        family_assignments_considered: payload.family_assignments_considered,
        has_feasible_solution: payload.has_feasible_solution,
        termination: payload.termination.as_str().to_owned(),
        mbh_outer_termination: payload
            .mbh_outer_termination
            .map(|termination| termination.as_str().to_owned()),
        mbh_incumbent_termination: payload
            .mbh_incumbent_termination
            .map(|termination| termination.as_str().to_owned()),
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
    let spec = TransferSpec::mga_solution_propagation(solution.runtime.clone(), samples_per_leg);
    let request = TransferRequest::from_spec(spec).map_err(to_py_err)?;
    let ctx_handle = ctx.get();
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
                        entry.body_id.to_string(),
                        PyTrajectory::from_core(entry.trajectory.clone())?,
                    ))
                })
                .collect::<PyResult<Vec<_>>>()?,
            sequence: payload
                .sequence_body_ids
                .iter()
                .map(ToString::to_string)
                .collect(),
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
    let converter = OrbitalStateConversionService::new(mu).map_err(to_py_err)?;
    let elements = TrueAnomalyOrbitalElements::new(
        a,
        e,
        i_deg * DEG2RAD,
        raan_deg * DEG2RAD,
        aop_deg * DEG2RAD,
        ta_deg * DEG2RAD,
    );
    let (r, v) = converter
        .true_anomaly_to_cartesian(elements)
        .map_err(to_py_err)?;
    Ok([r[0], r[1], r[2], v[0], v[1], v[2]].to_vec())
}

#[pyfunction]
fn cartesian_to_coe<'py>(
    r: PyReadonlyArray1<'py, f64>,
    v: PyReadonlyArray1<'py, f64>,
    mu: f64,
) -> PyResult<Vec<f64>> {
    let converter = OrbitalStateConversionService::new(mu).map_err(to_py_err)?;
    let r_vec = parse_vec3("r", r)?;
    let v_vec = parse_vec3("v", v)?;
    let elements = converter
        .cartesian_to_true_anomaly(r_vec, v_vec)
        .map_err(to_py_err)?;
    Ok(elements.to_array().to_vec())
}

fn preflight_orbital_state_batch(
    values: &PyReadonlyArray2<'_, f64>,
    mu: f64,
) -> PyResult<(OrbitalStateBatchShape, OrbitalStateConversionService)> {
    let (row_count, column_count) = matrix_2d_shape(values);
    let shape = OrbitalStateBatchShape::new(row_count, column_count).map_err(to_py_err)?;
    let converter = OrbitalStateConversionService::new(mu).map_err(to_py_err)?;
    Ok((shape, converter))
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
    let (shape, converter) = preflight_orbital_state_batch(&states, mu)?;
    let (flat, row_count) =
        parse_matrix_2d_flat_with_cols("states", &states, ORBITAL_STATE_ROW_WIDTH)?;
    debug_assert_eq!(row_count, shape.row_count());

    let mut out = Vec::with_capacity(shape.scalar_count());
    for row in flat.chunks_exact(ORBITAL_STATE_ROW_WIDTH) {
        let elements = converter
            .cartesian_to_true_anomaly([row[0], row[1], row[2]], [row[3], row[4], row[5]])
            .map_err(to_py_err)?;
        out.extend_from_slice(&elements.to_array());
    }
    flat_to_pyarray2(py, out, shape.row_count(), ORBITAL_STATE_ROW_WIDTH)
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
    const DEG2RAD: f64 = std::f64::consts::PI / 180.0;
    let (shape, converter) = preflight_orbital_state_batch(&elements, mu)?;
    let (flat, row_count) =
        parse_matrix_2d_flat_with_cols("elements", &elements, ORBITAL_STATE_ROW_WIDTH)?;
    debug_assert_eq!(row_count, shape.row_count());

    let mut out = Vec::with_capacity(shape.scalar_count());
    for row in flat.chunks_exact(ORBITAL_STATE_ROW_WIDTH) {
        let elements = TrueAnomalyOrbitalElements::new(
            row[0],
            row[1],
            row[2] * DEG2RAD,
            row[3] * DEG2RAD,
            row[4] * DEG2RAD,
            row[5] * DEG2RAD,
        );
        let (r, v) = converter
            .true_anomaly_to_cartesian(elements)
            .map_err(to_py_err)?;
        out.extend_from_slice(&[r[0], r[1], r[2], v[0], v[1], v[2]]);
    }
    flat_to_pyarray2(py, out, shape.row_count(), ORBITAL_STATE_ROW_WIDTH)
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
    let body_id = BodyRegistryKey::new(body_id).map_err(to_py_err)?;
    let spec = TisserandBodySpec {
        body_id,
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
    validate_transfer_tisserand_grid(bodies.len(), n_vinf, n_points)?;
    let mut body_specs = Vec::with_capacity(bodies.len());
    let mut colors = Vec::with_capacity(bodies.len());
    for item in bodies.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        let (spec, color) = parse_tisserand_body(d)?;
        body_specs.push(spec);
        colors.push(color);
    }

    let grids = py
        .detach(move || compute_multi_body_grids(&body_specs, v_inf_range, n_vinf, n_points))
        .map_err(to_py_err)?;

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
            body_id: grid.body_id.to_string(),
            color: color.clone(),
            contours,
        });
    }
    Ok(out)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(validate_transfer_porkchop_grid, m)?)?;
    m.add_function(wrap_pyfunction!(validate_transfer_tisserand_grid, m)?)?;
    m.add_function(wrap_pyfunction!(validate_mga_sequence_enumeration, m)?)?;
    m.add_function(wrap_pyfunction!(validate_mga_sequence_length, m)?)?;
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
            transfers::MAX_TRANSFER_GRID_CELLS,
        },
        environment::{
            bodies::{BodyRegistry, BodyRegistryKey},
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            spice::SpiceBackend,
        },
        runtime::{context::Context, errors::LeibnizResult},
    };
    use numpy::{PyArray1, PyArray2, PyArrayMethods};
    use pyo3::{
        Py, PyResult, Python,
        types::{PyAnyMethods, PyDict, PyList, PyListMethods, PyModule, PyStringMethods},
    };

    use super::{
        batch_cartesian_to_coe, batch_coe_to_cartesian, cartesian_to_coe, coe_to_cartesian_ta_deg,
        compute_tisserand_grids, enumerate_mga_sequences_native, propagate_mga_transfer_solution,
        register, solve_lambert, solve_lambert_trajectory_transfer, solve_lambert_transfer,
        solve_mga_transfer, solve_mga_transfer_with_algorithm,
    };
    use crate::types::{
        dynamics::{
            trajectory::Trajectory as PyTrajectory,
            transfer::{
                MgaBoundsConfig, MgaMissionConfig, MgaOptimizeResult, MgaOptimizerOptions,
                MgaSequenceConfig,
            },
        },
        runtime::context::PyContext,
    };

    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn capabilities(&self) -> native_core::environment::spice::SpiceCapabilities {
            native_core::environment::spice::SpiceCapabilities::only(
                native_core::environment::spice::SpiceCapability::EphemerisStates,
            )
        }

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
        PyContext::from_context(Context::new(spice, bodies))
    }

    fn quick_mga_inputs() -> (MgaSequenceConfig, MgaBoundsConfig, MgaMissionConfig) {
        (
            MgaSequenceConfig {
                sequence: vec!["  Earth  ".into(), "MARS".into()],
                t0_bounds: [0.0, 0.0],
                total_tof_upper_seconds: 120.0 * 86_400.0,
                central_body: Some(" SUN ".into()),
            },
            MgaBoundsConfig {
                tof_bounds_days: [30.0, 120.0],
                ..Default::default()
            },
            MgaMissionConfig {
                trajectory_model: "mga".into(),
                ephemeris_n_samples: 8,
                ..Default::default()
            },
        )
    }

    /// Solve a minimal earth->mars MGA problem through the typed config DTOs.
    fn solve_quick_mga(py: Python<'_>, ctx: &PyContext) -> PyResult<MgaOptimizeResult> {
        let (sequence, bounds, mission) = quick_mga_inputs();
        solve_mga_transfer(
            py,
            sequence,
            Some(bounds),
            Some(mission),
            Some(MgaOptimizerOptions {
                algorithm: "sqp".into(),
                allow_left_branch: false,
                max_family_combinations: 1,
                generations: 1,
                sqp_refinement_count: 1,
                sqp_max_iterations: 5,
                mbh_stop: 1,
                seed: 0,
                ..Default::default()
            }),
            ctx,
        )
    }

    fn solve_quick_feasible_mga(py: Python<'_>, ctx: &PyContext) -> PyResult<MgaOptimizeResult> {
        let (sequence, bounds, mission) = quick_mga_inputs();
        let mut algorithm = MgaOptimizerOptions {
            algorithm: "sqp".into(),
            allow_left_branch: false,
            max_family_combinations: 1,
            sqp_max_iterations: 5,
            ..Default::default()
        }
        .to_algorithm_options()?;
        algorithm.sqp_options.kkt_tolerance = f64::MAX;
        solve_mga_transfer_with_algorithm(py, sequence, bounds, mission, algorithm, ctx)
    }

    fn solve_quick_nonconverged_mga(
        py: Python<'_>,
        ctx: &PyContext,
    ) -> PyResult<MgaOptimizeResult> {
        let (sequence, bounds, mission) = quick_mga_inputs();
        let mut algorithm = MgaOptimizerOptions {
            algorithm: "jde_sqp".into(),
            allow_left_branch: false,
            max_family_combinations: 1,
            population_size: 6,
            generations: 1,
            enable_sqp_refinement: false,
            seed: 17,
            ..Default::default()
        }
        .to_algorithm_options()?;
        algorithm.de_options.xtol = 0.0;
        algorithm.de_options.ftol = 0.0;
        solve_mga_transfer_with_algorithm(py, sequence, bounds, mission, algorithm, ctx)
    }

    fn solve_quick_nested_mbh_termination(
        py: Python<'_>,
        ctx: &PyContext,
    ) -> PyResult<MgaOptimizeResult> {
        let (sequence, bounds, mission) = quick_mga_inputs();
        let mut algorithm = MgaOptimizerOptions {
            algorithm: "mbh_sqp".into(),
            allow_left_branch: false,
            max_family_combinations: 1,
            sqp_max_iterations: 1,
            mbh_stop: 1,
            mbh_max_hops: 1,
            ..Default::default()
        }
        .to_algorithm_options()?;
        algorithm.sqp_options.step_tolerance = f64::MAX;
        solve_mga_transfer_with_algorithm(py, sequence, bounds, mission, algorithm, ctx)
    }

    fn inertial_py_trajectory(
        epoch_et: f64,
        times: [f64; 2],
        states: [[f64; 6]; 2],
    ) -> PyTrajectory {
        let frame = Frame::new(
            FrameOrigin::CentralBody(BodyRegistryKey::from_static("sun")),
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
    fn orbital_conversion_bindings_share_fallible_mu_and_geometry_validation() {
        Python::initialize();
        Python::attach(|py| {
            let r = PyArray1::from_vec(py, vec![7_000.0, 0.0, 0.0]);
            let v = PyArray1::from_vec(py, vec![0.0, 7.5, 1.0]);
            let mu_error = cartesian_to_coe(r.readonly(), v.readonly(), 0.0)
                .expect_err("Cartesian conversion must reject nonpositive mu");
            assert!(mu_error.to_string().contains("positive mu"));

            let state_error =
                coe_to_cartesian_ta_deg(7_000.0, 1.0, 10.0, 20.0, 30.0, 40.0, 398_600.441_8)
                    .expect_err("COE conversion must reject the parabolic singularity");
            assert!(state_error.to_string().contains("parabolic"));
        });
    }

    #[test]
    fn orbital_conversion_batches_reject_borrowed_shape_before_copy() {
        Python::initialize();
        Python::attach(|py| {
            let rows = MAX_TRANSFER_GRID_CELLS / 6 + 1;
            let fortran_order = PyArray2::<f64>::zeros(py, [rows, 6], true);

            let cartesian_error =
                batch_cartesian_to_coe(py, fortran_order.readonly(), 398_600.441_8).expect_err(
                    "oversized Cartesian batches must fail at borrowed-shape preflight",
                );
            assert!(cartesian_error.to_string().contains("cell count"));
            assert!(!cartesian_error.to_string().contains("C-contiguous"));

            let elements_error =
                batch_coe_to_cartesian(py, fortran_order.readonly(), 398_600.441_8)
                    .expect_err("oversized COE batches must fail at borrowed-shape preflight");
            assert!(elements_error.to_string().contains("cell count"));
            assert!(!elements_error.to_string().contains("C-contiguous"));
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
    fn compute_tisserand_grids_round_trips_canonical_body_identity() {
        Python::initialize();
        Python::attach(|py| {
            let bodies = PyList::empty(py);
            let body = PyDict::new(py);
            body.set_item("body_id", "  Earth  ")
                .expect("body_id should serialize");
            body.set_item("semi_major_axis_km", 149_597_870.7)
                .expect("semi-major axis should serialize");
            body.set_item("mu_body", 398_600.441_8)
                .expect("mu should serialize");
            body.set_item("radius_km", 6_378.0)
                .expect("radius should serialize");
            bodies.append(body).expect("body should append");

            let grids = compute_tisserand_grids(py, &bodies, [1.0, 5.0], 3, 16)
                .expect("valid Tisserand body should compute");

            assert_eq!(grids[0].body_id, "earth");
        });
    }

    #[test]
    fn compute_tisserand_grids_rejects_empty_body_identity() {
        Python::initialize();
        Python::attach(|py| {
            let bodies = PyList::empty(py);
            let body = PyDict::new(py);
            body.set_item("body_id", "   ")
                .expect("body_id should serialize");
            body.set_item("semi_major_axis_km", 149_597_870.7)
                .expect("semi-major axis should serialize");
            body.set_item("mu_body", 398_600.441_8)
                .expect("mu should serialize");
            body.set_item("radius_km", 6_378.0)
                .expect("radius should serialize");
            bodies.append(body).expect("body should append");

            let error = compute_tisserand_grids(py, &bodies, [1.0, 5.0], 3, 16)
                .expect_err("empty body identity must fail at the binding boundary");

            assert!(error.to_string().contains("non-empty"));
        });
    }

    #[test]
    fn solve_lambert_transfer_uses_named_body_service_boundary() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let result = solve_lambert_transfer(
                py,
                "  Earth  ",
                "MARS",
                0.0,
                86_400.0,
                Some(" SUN "),
                0,
                true,
                "short",
                "right",
                &ctx,
            )
            .expect("named-body Lambert should execute through the transfer service");

            assert_eq!(result.departure_body, "earth");
            assert_eq!(result.arrival_body, "mars");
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
            let result = solve_quick_mga(py, &ctx)
                .expect("named-body MGA should run through the transfer service without Python fallback state lookup");

            assert_eq!(
                result.sequence,
                vec!["earth".to_string(), "mars".to_string()]
            );
            assert_eq!(result.central_body.as_deref(), Some("sun"));
            if let Some(first) = result.solutions.first() {
                let first_leg = first
                    .legs
                    .first()
                    .expect("MGA solution should expose its first typed leg");
                assert_eq!(first_leg.departure_body, "earth");
                assert_eq!(first_leg.arrival_body, "mars");
                assert_eq!(result.best_dv, Some(first.total_dv));
                assert!(result.best_dv.is_some_and(f64::is_finite));
                assert!(result.has_feasible_solution);
            } else {
                assert_eq!(result.best_dv, None);
                assert!(!result.has_feasible_solution);
            }
            assert_eq!(result.converged, result.termination == "converged");
            assert_eq!(result.mbh_outer_termination, None);
            assert_eq!(result.mbh_incumbent_termination, None);
            assert!(
                result
                    .mu_central
                    .is_some_and(|mu| mu.is_finite() && mu > 0.0)
            );
        });
    }

    #[test]
    fn iteration_exhausted_named_mga_preserves_feasible_public_incumbents() {
        Python::initialize();
        Python::attach(|py| {
            let result = solve_quick_nonconverged_mga(py, &test_context())
                .expect("iteration-exhausted named MGA should remain a public result");
            let first = result
                .solutions
                .first()
                .expect("iteration exhaustion must preserve a feasible DE incumbent");
            let first_total_dv = first.total_dv;
            assert_eq!(result.best_dv, Some(first_total_dv));
            assert!(result.has_feasible_solution);
            assert_eq!(result.termination, "max_iterations");
            assert_eq!(result.mbh_outer_termination, None);
            assert_eq!(result.mbh_incumbent_termination, None);
            assert!(!result.converged);
            assert!(result.mu_central.is_some_and(f64::is_finite));

            let result = Py::new(py, result).expect("nonconverged named MGA result should bind");
            let bound = result.bind(py);

            assert_eq!(
                bound.getattr("best_dv").unwrap().extract::<f64>().unwrap(),
                first_total_dv
            );
            let public = bound
                .call_method0("to_dict")
                .expect("named MGA result should expose a public dict");
            assert_eq!(
                public
                    .get_item("best_dv")
                    .unwrap()
                    .extract::<f64>()
                    .unwrap(),
                first_total_dv
            );
            assert!(public.get_item("solutions").unwrap().len().unwrap() > 0);
            assert!(
                public
                    .get_item("has_feasible_solution")
                    .unwrap()
                    .extract::<bool>()
                    .unwrap()
            );
            assert_eq!(
                public
                    .get_item("termination")
                    .unwrap()
                    .extract::<String>()
                    .unwrap(),
                "max_iterations"
            );
            assert!(
                !public
                    .get_item("converged")
                    .unwrap()
                    .extract::<bool>()
                    .unwrap()
            );

            let kwargs = PyDict::new(py);
            kwargs
                .set_item("allow_nan", false)
                .expect("strict JSON option should bind");
            let encoded = PyModule::import(py, "json")
                .unwrap()
                .call_method("dumps", (&public,), Some(&kwargs))
                .expect("public named MGA dict must be strict-JSON serializable")
                .extract::<String>()
                .unwrap();
            assert!(encoded.contains("\"termination\": \"max_iterations\""));
            assert!(!encoded.contains("Infinity"));
            assert!(!encoded.contains("NaN"));

            let representation = bound.repr().unwrap().to_str().unwrap().to_owned();
            assert!(!representation.contains("best_dv=None"));
            assert!(representation.contains("termination=max_iterations"));
            assert!(!representation.contains("inf"));
            assert!(!representation.contains("nan"));
        });
    }

    #[test]
    fn nested_mbh_termination_round_trips_through_python_result() {
        Python::initialize();
        Python::attach(|py| {
            let result = solve_quick_nested_mbh_termination(py, &test_context())
                .expect("bounded MBH result should bind");
            assert_eq!(result.termination, "mixed");
            assert_eq!(
                result.mbh_outer_termination.as_deref(),
                Some("max_iterations")
            );
            assert_eq!(
                result.mbh_incumbent_termination.as_deref(),
                Some("step_too_small")
            );
            assert!(!result.converged);

            let result = Py::new(py, result).expect("MBH result should allocate");
            let public = result
                .bind(py)
                .call_method0("to_dict")
                .expect("MBH result should expose a dictionary");
            assert_eq!(
                public
                    .get_item("mbh_outer_termination")
                    .unwrap()
                    .extract::<String>()
                    .unwrap(),
                "max_iterations"
            );
            assert_eq!(
                public
                    .get_item("mbh_incumbent_termination")
                    .unwrap()
                    .extract::<String>()
                    .unwrap(),
                "step_too_small"
            );
        });
    }

    #[test]
    fn enumerate_mga_sequences_round_trips_canonical_body_identity() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let result = enumerate_mga_sequences_native(
                py,
                "  Earth  ".into(),
                "MARS".into(),
                vec![" Venus ".into(), "EARTH".into()],
                1,
                false,
                &ctx,
            )
            .expect("MGA enumeration should normalize through TransferRequest");

            assert_eq!(result.departure_body, "earth");
            assert_eq!(result.arrival_body, "mars");
            assert_eq!(result.flyby_candidates, vec!["venus", "earth"]);
            assert!(result.sequences.iter().flatten().all(|body| {
                BodyRegistryKey::new(body).is_ok_and(|key| key.as_str() == body.as_str())
            }));
        });
    }

    #[test]
    fn propagate_mga_transfer_solution_materializes_body_ephemeris_in_native_code() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let optimize_result = solve_quick_feasible_mga(py, &ctx)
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
            let optimize_result = solve_quick_feasible_mga(py, &ctx)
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
