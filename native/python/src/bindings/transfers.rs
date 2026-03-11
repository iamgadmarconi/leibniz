use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use native_core::transfers::mga::{
    BodyEphemerisTable, MgaBounds, MgaFamilySearchOptions, MgaGlobalOptions, MgaMissionMode,
    MgaOptimizeOptions, SequenceSpec, optimize_sequence_global,
};
use native_core::transfers::{
    LambertPorkchopRequest, LambertRequest, LambertService, LambertSpec, MultiRevBranch,
    TransferPath,
};

use crate::bindings::common::to_py_err;
use crate::bindings::py_arrays::flat_to_pyarray2;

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
) -> PyResult<Bound<'py, PyDict>> {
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
    let solution = LambertService::solve(request).map_err(to_py_err)?;

    let out = PyDict::new(py);
    out.set_item("v1", solution.v1.to_vec())?;
    out.set_item("v2", solution.v2.to_vec())?;
    out.set_item("extremal_distances", solution.extremal_distances.to_vec())?;
    out.set_item("solver", solution.solver.as_str())?;
    out.set_item("prograde", prograde)?;
    out.set_item("path", path.as_str())?;
    out.set_item("branch", branch.as_str())?;
    out.set_item("revolutions", revolutions)?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (
    departure_states,
    arrival_states,
    departure_ets,
    arrival_ets,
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
    departure_ets: PyReadonlyArray1<'py, f64>,
    arrival_ets: PyReadonlyArray1<'py, f64>,
    mu: f64,
    revolutions: usize,
    prograde: bool,
    path: &str,
    branch: &str,
) -> PyResult<Bound<'py, PyDict>> {
    let path = TransferPath::parse(path)
        .ok_or_else(|| PyValueError::new_err("path must be 'short' or 'long'"))?;
    let branch = MultiRevBranch::parse(branch)
        .ok_or_else(|| PyValueError::new_err("branch must be 'right' or 'left'"))?;
    let request = LambertPorkchopRequest {
        departure_states: read_state_samples("departure_states", departure_states)?,
        arrival_states: read_state_samples("arrival_states", arrival_states)?,
        departure_ets: departure_ets.as_array().iter().copied().collect(),
        arrival_ets: arrival_ets.as_array().iter().copied().collect(),
        mu,
        revolutions,
        prograde,
        path,
        branch,
    };
    let solution = LambertService::solve_porkchop(request).map_err(to_py_err)?;

    let out = PyDict::new(py);
    out.set_item(
        "c3_departure_grid",
        flat_to_pyarray2(
            py,
            solution.c3_departure_grid,
            solution.n_arrivals,
            solution.n_departures,
        )?,
    )?;
    out.set_item(
        "v_inf_arrival_grid",
        flat_to_pyarray2(
            py,
            solution.v_inf_arrival_grid,
            solution.n_arrivals,
            solution.n_departures,
        )?,
    )?;
    out.set_item(
        "tof_days_grid",
        flat_to_pyarray2(
            py,
            solution.tof_days_grid,
            solution.n_arrivals,
            solution.n_departures,
        )?,
    )?;
    out.set_item("feasible_count", solution.feasible_count)?;
    out.set_item("best_departure_index", solution.best_departure_index)?;
    out.set_item("best_arrival_index", solution.best_arrival_index)?;
    out.set_item("best_c3_departure", solution.best_c3_departure)?;
    out.set_item("best_v_inf_arrival", solution.best_v_inf_arrival)?;
    out.set_item("best_tof_days", solution.best_tof_days)?;
    Ok(out)
}

/// Parse a list of ephemeris-table dicts from Python into Rust BodyEphemerisTable.
///
/// Each dict must have: body_id (str), mu (float), radius_km (float),
/// min_flyby_altitude_km (float), times_et (list[float]),
/// positions (list[float] -- flattened x,y,z triples),
/// velocities (list[float] -- flattened vx,vy,vz triples).
fn parse_ephemeris_tables(py_list: &Bound<'_, PyList>) -> PyResult<Vec<BodyEphemerisTable>> {
    let mut tables = Vec::with_capacity(py_list.len());
    for item in py_list.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        let body_id: String = d
            .get_item("body_id")?
            .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'body_id'"))?
            .extract()?;
        let mu: f64 = d
            .get_item("mu")?
            .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'mu'"))?
            .extract()?;
        let radius_km: f64 = d
            .get_item("radius_km")?
            .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'radius_km'"))?
            .extract()?;
        let min_flyby_altitude_km: f64 = d
            .get_item("min_flyby_altitude_km")?
            .ok_or_else(|| {
                PyValueError::new_err("ephemeris entry missing 'min_flyby_altitude_km'")
            })?
            .extract()?;
        let times_et: Vec<f64> = d
            .get_item("times_et")?
            .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'times_et'"))?
            .extract()?;
        let positions: Vec<f64> = d
            .get_item("positions")?
            .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'positions'"))?
            .extract()?;
        let velocities: Vec<f64> = d
            .get_item("velocities")?
            .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'velocities'"))?
            .extract()?;

        tables.push(BodyEphemerisTable {
            body_id,
            mu,
            radius_km,
            min_flyby_altitude_km,
            times_et,
            positions,
            velocities,
        });
    }
    Ok(tables)
}

#[pyfunction]
#[pyo3(signature = (
    body_indices,
    ephemeris_tables,
    t0_bounds,
    launch_vinf_bounds,
    tof_bounds,
    total_tof_bounds = None,
    mission_mode = "total_dv_orbit_insertion",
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
    mu_central = 132_712_440_041.94,
    population_size = 0,
    generations = 500,
    sqp_refinement_count = 5,
    seed = 0,
))]
fn solve_mga_global<'py>(
    py: Python<'py>,
    body_indices: Vec<usize>,
    ephemeris_tables: &Bound<'py, PyList>,
    t0_bounds: [f64; 2],
    launch_vinf_bounds: [f64; 2],
    tof_bounds: [f64; 2],
    total_tof_bounds: Option<[f64; 2]>,
    mission_mode: &str,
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
    mu_central: f64,
    population_size: usize,
    generations: usize,
    sqp_refinement_count: usize,
    seed: u64,
) -> PyResult<Bound<'py, PyDict>> {
    let ephemeris = parse_ephemeris_tables(ephemeris_tables)?;
    let sequence = SequenceSpec { body_indices };
    let mission_mode = MgaMissionMode::parse(mission_mode).ok_or_else(|| {
        PyValueError::new_err(
            "mission_mode must be one of: orbit_insertion, total_dv_orbit_insertion, rendezvous, total_dv_rendezvous, asteroid_target",
        )
    })?;

    let mga_options = MgaOptimizeOptions {
        mission_mode,
        departure_altitude_km,
        arrival_altitude_km,
        arrival_eccentricity,
        max_c3,
        max_arrival_vinf,
        mu_central,
        family_search: MgaFamilySearchOptions {
            max_revolutions,
            allow_short_way,
            allow_long_way,
            allow_right_branch,
            allow_left_branch,
            max_family_combinations,
        },
    };

    let mga_bounds = MgaBounds {
        t0_bounds,
        launch_vinf_bounds,
        tof_bounds,
        total_tof_bounds,
    };

    let global_opts = MgaGlobalOptions {
        population_size,
        generations,
        sqp_refinement_count,
        seed,
    };

    let results = optimize_sequence_global(
        &sequence,
        &ephemeris,
        &mga_options,
        &mga_bounds,
        &global_opts,
    );

    let solutions = PyList::empty(py);
    for result in &results.results {
        let d = PyDict::new(py);
        d.set_item("feasible", result.feasible)?;
        d.set_item("total_dv", result.total_dv)?;
        d.set_item("onboard_dv", result.onboard_dv)?;
        d.set_item("departure_dv", result.departure_dv)?;
        d.set_item("arrival_dv", result.arrival_dv)?;
        d.set_item("total_dsm_dv", result.total_dsm_dv)?;
        d.set_item("launch_vinf", result.launch_vinf)?;
        d.set_item("c3_departure", result.c3_departure)?;
        d.set_item("v_inf_arrival", result.v_inf_arrival)?;
        d.set_item("mission_mode", result.mission_mode.as_str())?;
        d.set_item("t0", result.t0)?;
        d.set_item("encounter_epochs", result.encounter_epochs.clone())?;
        d.set_item("departure_state", result.departure_state.to_vec())?;
        d.set_item("arrival_state", result.arrival_state.to_vec())?;

        let decision = PyDict::new(py);
        decision.set_item("t0", result.decision.t0)?;
        decision.set_item("launch_vinf", result.decision.launch_vinf)?;
        decision.set_item("launch_dir_u", result.decision.launch_dir_u)?;
        decision.set_item("launch_dir_v", result.decision.launch_dir_v)?;
        decision.set_item("tof", result.decision.tof.clone())?;
        decision.set_item("alpha", result.decision.alpha.clone())?;
        decision.set_item("rp", result.decision.rp.clone())?;
        decision.set_item("gamma", result.decision.gamma.clone())?;
        d.set_item("decision", decision)?;

        let legs_list = PyList::empty(py);
        for leg in &result.legs {
            let ld = PyDict::new(py);
            ld.set_item("departure_epoch", leg.departure_epoch)?;
            ld.set_item("arrival_epoch", leg.arrival_epoch)?;
            ld.set_item("dsm_epoch", leg.dsm_epoch)?;
            ld.set_item("tof_seconds", leg.tof_seconds)?;
            ld.set_item("alpha", leg.alpha)?;
            ld.set_item("departure_state", leg.departure_state.to_vec())?;
            ld.set_item("dsm_state_pre", leg.dsm_state_pre.to_vec())?;
            ld.set_item("dsm_state_post", leg.dsm_state_post.to_vec())?;
            ld.set_item("arrival_state", leg.arrival_state.to_vec())?;
            ld.set_item("v_inf_dep", leg.v_inf_dep.to_vec())?;
            ld.set_item("v_inf_arr", leg.v_inf_arr.to_vec())?;
            ld.set_item("dsm_delta_v", leg.dsm_delta_v.to_vec())?;
            ld.set_item("dsm_dv_mag", leg.dsm_dv_mag)?;
            ld.set_item("revolutions", leg.family.revolutions)?;
            ld.set_item("path", leg.family.path.as_str())?;
            ld.set_item("branch", leg.family.branch.as_str())?;
            ld.set_item("feasible", leg.feasible)?;
            legs_list.append(ld)?;
        }
        d.set_item("legs", legs_list)?;

        let flybys_list = PyList::empty(py);
        for flyby in &result.flybys {
            let fd = PyDict::new(py);
            fd.set_item("epoch", flyby.epoch)?;
            fd.set_item("body_index", flyby.body_index)?;
            fd.set_item("body_state", flyby.body_state.to_vec())?;
            fd.set_item("v_inf_in", flyby.v_inf_in.to_vec())?;
            fd.set_item("v_inf_out", flyby.v_inf_out.to_vec())?;
            fd.set_item("periapsis_radius", flyby.periapsis_radius)?;
            fd.set_item("gamma", flyby.gamma)?;
            fd.set_item("turning_angle", flyby.turning_angle)?;
            fd.set_item("eccentricity", flyby.eccentricity)?;
            fd.set_item("semi_major_axis", flyby.semi_major_axis)?;
            fd.set_item("impact_parameter", flyby.impact_parameter)?;
            fd.set_item("feasible", flyby.feasible)?;
            flybys_list.append(fd)?;
        }
        d.set_item("flybys", flybys_list)?;
        solutions.append(d)?;
    }

    let out = PyDict::new(py);
    out.set_item("solutions", solutions)?;
    out.set_item("f_evals", results.f_evals)?;
    out.set_item(
        "family_assignments_considered",
        results.family_assignments_considered,
    )?;
    out.set_item("converged", results.converged)?;
    Ok(out)
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(solve_lambert, m)?)?;
    m.add_function(wrap_pyfunction!(solve_lambert_porkchop, m)?)?;
    m.add_function(wrap_pyfunction!(solve_mga_global, m)?)?;
    Ok(())
}
