use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyModule};

use native_core::center_manifold::map::lift_plane_to_center_manifold;
use native_core::center_manifold::request::CenterManifoldMapRequest;
use native_core::center_manifold::service::CenterManifoldService;
use native_core::center_manifold::types::{
    CenterManifoldMapSpec, CenterManifoldSeedingStrategy, CenterSectionCoord,
};
use native_core::continuation::{
    ContinuationParameterSelector, ContinuationRequest, ContinuationService, ContinuationSpec,
    Cr3bpPeriodicOrbitContinuationSpec,
};
use native_core::coordinates::cr3bp::{
    crtbp_energy, energy_to_jacobi, primary_distance, rotating_to_inertial, secondary_distance,
};
use native_core::cr3bp::{
    Cr3bpLibrationPointId, Cr3bpManifoldDirection, Cr3bpManifoldRequest, Cr3bpPeriodicOrbitFamily,
    Cr3bpZenith, OrbitFamilySeedRequest, generate_manifold, libration_points, list_named_systems,
    named_system, prepare_center_manifold_runtime,
};
use native_core::errors::LeibnizResult;
use native_core::events::SurfaceEvent;
use native_core::propagation::diagnostics::DiagnosticsOptions;
use native_core::propagation::events::EventOptions;
use native_core::propagation::request::{NativeEventConfig, PropagationRequest};
use native_core::propagation::service::PropagationService;
use native_core::transfers::{
    ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions, ManifoldConnectionsSectionSpec,
    ManifoldConnectionsSpec, TransferKind, TransferRequest, TransferService, TransferSpec,
};
use native_core::{dynamics, integrators};

use crate::bindings::common::to_py_err;

#[pyfunction]
fn cr3bp_mu_for_system(system_id: &str) -> PyResult<f64> {
    Ok(named_system(system_id).map_err(to_py_err)?.mu)
}

#[pyfunction]
fn cr3bp_system_info<'py>(py: Python<'py>, system_id: &str) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let out = PyDict::new(py);
    out.set_item("key", system.id.as_str())?;
    out.set_item("primary", system.primary)?;
    out.set_item("secondary", system.secondary)?;
    out.set_item("mu_primary", system.mu_primary)?;
    out.set_item("mu_secondary", system.mu_secondary)?;
    out.set_item("mu_total", system.mu_total())?;
    out.set_item("mu", system.mu)?;
    out.set_item("distance_scale_km", system.distance_scale_km)?;
    out.set_item("time_scale_s", system.time_scale_s())?;
    out.set_item("velocity_scale_km_s", system.velocity_scale_km_s())?;
    Ok(out)
}

#[pyfunction]
fn cr3bp_state_geometry<'py>(
    py: Python<'py>,
    system_id: &str,
    state: PyReadonlyArray1<'py, f64>,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let values = state.as_slice()?;
    if values.len() < 3 {
        return Err(PyValueError::new_err(
            "state must contain at least 3 position components",
        ));
    }
    let mut full = [0.0; 6];
    for (idx, value) in values.iter().take(6).enumerate() {
        full[idx] = *value;
    }
    let out = PyDict::new(py);
    out.set_item("x", full[0])?;
    out.set_item("y", full[1])?;
    out.set_item("z", full[2])?;
    out.set_item("r1", primary_distance(&full, system.mu))?;
    out.set_item("r2", secondary_distance(&full, system.mu))?;
    out.set_item("mu", system.mu)?;
    if let (Some(primary_radius), Some(secondary_radius)) = (
        body_radius_km(system.primary),
        body_radius_km(system.secondary),
    ) {
        let primary_surface = primary_radius / system.distance_scale_km;
        let secondary_surface = secondary_radius / system.distance_scale_km;
        out.set_item("primary_surface_radius", primary_surface)?;
        out.set_item("secondary_surface_radius", secondary_surface)?;
        out.set_item(
            "inside_primary",
            primary_distance(&full, system.mu) <= primary_surface,
        )?;
        out.set_item(
            "inside_secondary",
            secondary_distance(&full, system.mu) <= secondary_surface,
        )?;
    }
    Ok(out)
}

#[pyfunction]
fn convert_cr3bp_output<'py>(
    py: Python<'py>,
    system_id: &str,
    output_times: Vec<f64>,
    output_states: Vec<Vec<f64>>,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let mut converted_states = Vec::with_capacity(output_states.len());
    for (idx, state) in output_states.iter().enumerate() {
        let tau = *output_times
            .get(idx)
            .ok_or_else(|| PyValueError::new_err("output_times must match output_states length"))?;
        if state.len() < 3 {
            return Err(PyValueError::new_err(
                "each CR3BP output state must have at least 3 components",
            ));
        }
        let mut full = [0.0; 6];
        for (state_idx, value) in state.iter().take(6).enumerate() {
            full[state_idx] = *value;
        }
        let inertial = rotating_to_inertial(&full, tau);
        let mut row = vec![
            inertial[0] * system.distance_scale_km,
            inertial[1] * system.distance_scale_km,
            inertial[2] * system.distance_scale_km,
        ];
        if state.len() >= 6 {
            row.extend_from_slice(&[
                inertial[3] * system.velocity_scale_km_s(),
                inertial[4] * system.velocity_scale_km_s(),
                inertial[5] * system.velocity_scale_km_s(),
            ]);
        }
        converted_states.push(row);
    }

    let output_times_s: Vec<f64> = output_times
        .iter()
        .map(|time| time * system.time_scale_s())
        .collect();
    let primary_positions: Vec<Vec<f64>> = output_times
        .iter()
        .map(|tau| {
            let ct = tau.cos();
            let st = tau.sin();
            vec![
                -system.mu * ct * system.distance_scale_km,
                -system.mu * st * system.distance_scale_km,
                0.0,
            ]
        })
        .collect();
    let secondary_positions: Vec<Vec<f64>> = output_times
        .iter()
        .map(|tau| {
            let ct = tau.cos();
            let st = tau.sin();
            vec![
                (1.0 - system.mu) * ct * system.distance_scale_km,
                (1.0 - system.mu) * st * system.distance_scale_km,
                0.0,
            ]
        })
        .collect();
    let body_ephem = PyDict::new(py);
    body_ephem.set_item(system.primary, primary_positions)?;
    body_ephem.set_item(system.secondary, secondary_positions)?;

    let out = PyDict::new(py);
    out.set_item("times", output_times_s)?;
    out.set_item("states", converted_states)?;
    out.set_item("body_ephem", body_ephem)?;
    Ok(out)
}

#[pyfunction]
fn generate_cr3bp_libration_points<'py>(
    py: Python<'py>,
    system_id: &str,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let points = libration_points(system.mu).map_err(to_py_err)?;
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("primary", system.primary)?;
    out.set_item("secondary", system.secondary)?;
    out.set_item("mu", system.mu)?;
    let rows = PyList::empty(py);
    for point in points {
        let row = PyDict::new(py);
        row.set_item("id", point.id.index())?;
        row.set_item("index", point.id.index())?;
        row.set_item("position_rot_nd", point.position_rot_nd.to_vec())?;
        row.set_item(
            "position_rot_km",
            point
                .position_rot_nd
                .iter()
                .map(|value| value * system.distance_scale_km)
                .collect::<Vec<_>>(),
        )?;
        row.set_item("jacobi", point.jacobi)?;
        rows.append(row)?;
    }
    out.set_item("points", rows)?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (system_id, family, libration_point, amplitude_x=None, amplitude_y=None, amplitude_z=None, zenith="northern", target_jacobi=None, phi=0.0, psi=0.0))]
fn generate_cr3bp_initial_condition<'py>(
    py: Python<'py>,
    system_id: &str,
    family: &str,
    libration_point: usize,
    amplitude_x: Option<f64>,
    amplitude_y: Option<f64>,
    amplitude_z: Option<f64>,
    zenith: &str,
    target_jacobi: Option<f64>,
    phi: f64,
    psi: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let out = PyDict::new(py);
    if family.trim().eq_ignore_ascii_case("lissajous") {
        if target_jacobi.is_some() {
            return Err(PyValueError::new_err(
                "target_jacobi is not supported for lissajous seeds",
            ));
        }
        let state = native_core::cr3bp::families::lissajous_seed(
            system.mu,
            libration_point,
            amplitude_y
                .ok_or_else(|| PyValueError::new_err("lissajous seeds require amplitude_y"))?,
            amplitude_z
                .ok_or_else(|| PyValueError::new_err("lissajous seeds require amplitude_z"))?,
            phi,
            psi,
        )
        .map_err(to_py_err)?;
        out.set_item("system", system.id.as_str())?;
        out.set_item("family", "lissajous")?;
        out.set_item("libration_point", libration_point.index())?;
        out.set_item("mu", system.mu)?;
        out.set_item("initial_state", state.to_vec())?;
        out.set_item("period_nd", py.None())?;
        out.set_item("jacobi", energy_to_jacobi(crtbp_energy(&state, system.mu)))?;
        return Ok(out);
    }

    let family = Cr3bpPeriodicOrbitFamily::parse(family).map_err(to_py_err)?;
    let zenith = parse_zenith(zenith)?;
    let result = native_core::cr3bp::corrected_initial_condition(OrbitFamilySeedRequest {
        mu: system.mu,
        family,
        libration_point,
        amplitude_x,
        amplitude_y: None,
        amplitude_z,
        zenith,
        target_jacobi,
    })
    .map_err(to_py_err)?;
    out.set_item("system", system.id.as_str())?;
    out.set_item("family", family.as_str())?;
    out.set_item("libration_point", libration_point.index())?;
    out.set_item("mu", system.mu)?;
    out.set_item("initial_state", result.initial_state.to_vec())?;
    out.set_item("period_nd", result.period_nd)?;
    out.set_item("jacobi", result.jacobi)?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (system_id, family, libration_point, amplitude_x=None, amplitude_y=None, amplitude_z=None, zenith="northern", target_jacobi=None, target_axis="auto", target_parameter=None, step_size=0.01, max_members=30, propagation_steps=1000))]
fn generate_cr3bp_orbit_family<'py>(
    py: Python<'py>,
    system_id: &str,
    family: &str,
    libration_point: usize,
    amplitude_x: Option<f64>,
    amplitude_y: Option<f64>,
    amplitude_z: Option<f64>,
    zenith: &str,
    target_jacobi: Option<f64>,
    target_axis: &str,
    target_parameter: Option<f64>,
    step_size: f64,
    max_members: usize,
    propagation_steps: usize,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let family = Cr3bpPeriodicOrbitFamily::parse(family).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let zenith = parse_zenith(zenith)?;
    let seed = native_core::cr3bp::corrected_initial_condition(OrbitFamilySeedRequest {
        mu: system.mu,
        family,
        libration_point,
        amplitude_x,
        amplitude_y,
        amplitude_z,
        zenith,
        target_jacobi,
    })
    .map_err(to_py_err)?;
    let use_jacobi_continuation = target_axis.trim().eq_ignore_ascii_case("jacobi");
    let (selector, target_bounds) = if use_jacobi_continuation {
        let step_sign = if step_size == 0.0 {
            1.0
        } else {
            step_size.signum()
        };
        let default_target = seed.jacobi + 0.05 * step_sign;
        let target = match target_parameter {
            Some(t) if (t - seed.jacobi).abs() > 1.0e-8 => t,
            _ => default_target,
        };
        (
            ContinuationParameterSelector::TargetJacobi,
            [seed.jacobi, target],
        )
    } else {
        let axis = continuation_axis(family, target_axis)?;
        let seed_value = seed.initial_state[axis];
        let default_target = seed_value + 0.1;
        let target = match target_parameter {
            Some(t) if (t - seed_value).abs() > 1.0e-8 => t,
            _ => default_target,
        };
        (
            ContinuationParameterSelector::state_index(axis),
            [seed_value, target],
        )
    };
    let mut spec = Cr3bpPeriodicOrbitContinuationSpec::natural(
        native_core::cr3bp::families::correction_spec(
            OrbitFamilySeedRequest {
                mu: system.mu,
                family,
                libration_point,
                amplitude_x,
                amplitude_y,
                amplitude_z,
                zenith,
                target_jacobi,
            },
            native_core::cr3bp::families::initial_seed(OrbitFamilySeedRequest {
                mu: system.mu,
                family,
                libration_point,
                amplitude_x,
                amplitude_y,
                amplitude_z,
                zenith,
                target_jacobi,
            })
            .map_err(to_py_err)?,
        )
        .map_err(to_py_err)?,
        selector,
        target_bounds,
        step_size,
    );
    spec.max_members = max_members;
    spec.max_retries_per_step = 20;
    let result = ContinuationService::run(
        ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .map_err(to_py_err)?,
    )
    .map_err(to_py_err)?;
    let trajectories = PyList::empty(py);
    for (idx, point) in result.points.iter().enumerate() {
        trajectories.append(trajectory_overlay(
            py,
            &format!("F{}", idx + 1),
            propagate_periodic_orbit(
                system.mu,
                &point.corrected_state,
                point.full_period,
                propagation_steps,
            )
            .map_err(to_py_err)?,
            system.distance_scale_km,
            Some(point.full_period),
            Some(energy_to_jacobi(crtbp_energy(
                &slice6(&point.corrected_state).map_err(to_py_err)?,
                system.mu,
            ))),
        )?)?;
    }
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("family", family.as_str())?;
    out.set_item("libration_point", libration_point.index())?;
    out.set_item("accepted_count", result.accepted_count)?;
    out.set_item("rejected_count", result.rejected_count)?;
    out.set_item("success_rate", result.success_rate)?;
    out.set_item("iterations", result.iterations)?;
    out.set_item("trajectories", trajectories)?;
    out.set_item("logs", vec!["Run native CR3BP continuation".to_string()])?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (system_id, family, libration_point, amplitude_x=None, amplitude_z=None, zenith="northern", target_jacobi=None, stable=true, direction="positive", step=0.02, integration_fraction=0.75, eigenvector_index=1, displacement=1e-6, dt=1e-3, method="adaptive", order=8, propagation_steps=1000))]
fn generate_cr3bp_manifold<'py>(
    py: Python<'py>,
    system_id: &str,
    family: &str,
    libration_point: usize,
    amplitude_x: Option<f64>,
    amplitude_z: Option<f64>,
    zenith: &str,
    target_jacobi: Option<f64>,
    stable: bool,
    direction: &str,
    step: f64,
    integration_fraction: f64,
    eigenvector_index: usize,
    displacement: f64,
    dt: f64,
    method: &str,
    order: u8,
    propagation_steps: usize,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let family = Cr3bpPeriodicOrbitFamily::parse(family).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let zenith = parse_zenith(zenith)?;
    let direction = parse_manifold_direction(direction)?;
    let result = generate_manifold(Cr3bpManifoldRequest {
        mu: system.mu,
        family,
        libration_point,
        amplitude_x,
        amplitude_z,
        zenith,
        target_jacobi,
        stable,
        direction,
        step,
        integration_fraction,
        eigenvector_index,
        displacement,
        dt,
        method: match method {
            "fixed" => "fixed",
            "symplectic" => "symplectic",
            _ => "adaptive",
        },
        order,
        propagation_steps,
    })
    .map_err(to_py_err)?;
    let trajectories = PyList::empty(py);
    for traj in &result.trajectories {
        trajectories.append(trajectory_overlay(
            py,
            &traj.id,
            traj.samples.states.clone(),
            system.distance_scale_km,
            None,
            Some(result.corrected_orbit.jacobi),
        )?)?;
    }
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("family", family.as_str())?;
    out.set_item("libration_point", libration_point.index())?;
    out.set_item("stable", stable)?;
    out.set_item("direction", direction.as_str())?;
    out.set_item("success_rate", result.success_rate)?;
    out.set_item("trajectories", trajectories)?;
    out.set_item(
        "logs",
        vec!["Run native CR3BP manifold generator".to_string()],
    )?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (system_id, libration_point, degree=6, energy=0.7, section_coord="q3"))]
fn generate_cr3bp_center_manifold<'py>(
    py: Python<'py>,
    system_id: &str,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let prepared =
        prepare_center_manifold_runtime(system.mu, libration_point, degree).map_err(to_py_err)?;
    let reduced = lift_plane_to_center_manifold(
        [0.0, 0.0],
        section_coord,
        energy,
        prepared.runtime.energy_polynomial(),
        prepared.runtime.tables(),
        1.0e-3,
        2.0,
        40,
        false,
        1.0e-12,
    )
    .ok_or_else(|| PyValueError::new_err("failed to lift center-manifold seed"))?;
    let seed_state =
        reduced_to_synodic(system.mu, libration_point, reduced, degree).map_err(to_py_err)?;
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("libration_point", libration_point.index())?;
    out.set_item("degree", degree)?;
    out.set_item("energy", energy)?;
    out.set_item("section_coord", section_coord_label(section_coord))?;
    out.set_item("seed_state", seed_state.to_vec())?;
    out.set_item(
        "coefficients",
        coefficients_to_rows(
            py,
            prepared.runtime.energy_polynomial(),
            prepared.runtime.tables(),
        )?,
    )?;
    out.set_item("logs", vec!["Build native center manifold".to_string()])?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (system_id, libration_point, degree=6, energy=0.7, section_coord="q3", axis_x="p2", axis_y="q3", seeding_strategy=None, n_seeds=None, iterations=None))]
fn generate_cr3bp_center_manifold_map<'py>(
    py: Python<'py>,
    system_id: &str,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
    axis_x: &str,
    axis_y: &str,
    seeding_strategy: Option<&str>,
    n_seeds: Option<usize>,
    iterations: Option<usize>,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let prepared =
        prepare_center_manifold_runtime(system.mu, libration_point, degree).map_err(to_py_err)?;
    let mut spec = CenterManifoldMapSpec::new(prepared.runtime.clone(), energy, section_coord);
    if let Some(s) = seeding_strategy {
        spec.seeding.strategy = parse_seeding_strategy(s, section_coord)?;
    }
    if let Some(n) = n_seeds {
        spec.seeding.n_seeds = n;
    }
    if let Some(it) = iterations {
        spec.iterations = it;
    }
    let result =
        CenterManifoldService::run(CenterManifoldMapRequest::from_spec(spec).map_err(to_py_err)?)
            .map_err(to_py_err)?;
    let valid_axes = valid_axes_for_section(section_coord);
    if !valid_axes.contains(&axis_x.to_string()) || !valid_axes.contains(&axis_y.to_string()) {
        return Err(PyValueError::new_err(format!(
            "Axis selection must be in {:?}",
            valid_axes
        )));
    }
    let idx_x = valid_axes
        .iter()
        .position(|label| label == axis_x)
        .unwrap_or(0);
    let idx_y = valid_axes
        .iter()
        .position(|label| label == axis_y)
        .unwrap_or(1);
    let points = result
        .points
        .iter()
        .map(|point| vec![point.plane_point[idx_x], point.plane_point[idx_y]])
        .collect::<Vec<_>>();
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("libration_point", libration_point.index())?;
    out.set_item("degree", degree)?;
    out.set_item("energy", energy)?;
    out.set_item("section_coord", section_coord_label(section_coord))?;
    out.set_item("axis_x", axis_x)?;
    out.set_item("axis_y", axis_y)?;
    out.set_item("valid_axes", valid_axes)?;
    out.set_item("points", points)?;
    out.set_item(
        "coefficients",
        coefficients_to_rows(
            py,
            prepared.runtime.energy_polynomial(),
            prepared.runtime.tables(),
        )?,
    )?;
    out.set_item(
        "logs",
        vec!["Compute native center-manifold map".to_string()],
    )?;
    Ok(out)
}

#[pyfunction]
fn lift_cr3bp_center_manifold_map_point<'py>(
    py: Python<'py>,
    system_id: &str,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
    point: PyReadonlyArray1<'py, f64>,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let plane = point.as_slice()?;
    if plane.len() < 2 {
        return Err(PyValueError::new_err("point must contain two values"));
    }
    let prepared =
        prepare_center_manifold_runtime(system.mu, libration_point, degree).map_err(to_py_err)?;
    let reduced = lift_plane_to_center_manifold(
        [plane[0], plane[1]],
        section_coord,
        energy,
        prepared.runtime.energy_polynomial(),
        prepared.runtime.tables(),
        1.0e-3,
        2.0,
        40,
        false,
        1.0e-12,
    )
    .ok_or_else(|| PyValueError::new_err("failed to lift center-manifold point"))?;
    let seed_state =
        reduced_to_synodic(system.mu, libration_point, reduced, degree).map_err(to_py_err)?;
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("libration_point", libration_point.index())?;
    out.set_item("degree", degree)?;
    out.set_item("energy", energy)?;
    out.set_item("section_coord", section_coord_label(section_coord))?;
    out.set_item("point", vec![plane[0], plane[1]])?;
    out.set_item("seed_state", seed_state.to_vec())?;
    out.set_item(
        "logs",
        vec!["Lift native center-manifold point".to_string()],
    )?;
    Ok(out)
}

#[pyfunction]
#[allow(clippy::too_many_arguments)]
fn generate_cr3bp_heteroclinic_connections<'py>(
    py: Python<'py>,
    system_id: &str,
    source_family: &str,
    source_libration_point: usize,
    source_amplitude_x: Option<f64>,
    source_amplitude_z: Option<f64>,
    source_zenith: &str,
    source_target_jacobi: Option<f64>,
    target_family: &str,
    target_libration_point: usize,
    target_amplitude_x: Option<f64>,
    target_amplitude_z: Option<f64>,
    target_zenith: &str,
    target_target_jacobi: Option<f64>,
    source_stable: bool,
    source_direction: &str,
    target_stable: bool,
    target_direction: &str,
    section_axis: &str,
    section_offset: Option<f64>,
    plane_coord0: &str,
    plane_coord1: &str,
    section_direction: Option<i8>,
    step: f64,
    integration_fraction: f64,
    eigenvector_index: usize,
    displacement: f64,
    dt: f64,
    method: &str,
    order: u8,
    propagation_steps: usize,
    delta_v_tol: f64,
    ballistic_tol: f64,
    eps2d: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let source = generate_manifold(Cr3bpManifoldRequest {
        mu: system.mu,
        family: Cr3bpPeriodicOrbitFamily::parse(source_family).map_err(to_py_err)?,
        libration_point: Cr3bpLibrationPointId::parse(source_libration_point).map_err(to_py_err)?,
        amplitude_x: source_amplitude_x,
        amplitude_z: source_amplitude_z,
        zenith: parse_zenith(source_zenith)?,
        target_jacobi: source_target_jacobi,
        stable: source_stable,
        direction: parse_manifold_direction(source_direction)?,
        step,
        integration_fraction,
        eigenvector_index,
        displacement,
        dt,
        method: match method {
            "fixed" => "fixed",
            "symplectic" => "symplectic",
            _ => "adaptive",
        },
        order,
        propagation_steps,
    })
    .map_err(to_py_err)?;
    let target = generate_manifold(Cr3bpManifoldRequest {
        mu: system.mu,
        family: Cr3bpPeriodicOrbitFamily::parse(target_family).map_err(to_py_err)?,
        libration_point: Cr3bpLibrationPointId::parse(target_libration_point).map_err(to_py_err)?,
        amplitude_x: target_amplitude_x,
        amplitude_z: target_amplitude_z,
        zenith: parse_zenith(target_zenith)?,
        target_jacobi: target_target_jacobi,
        stable: target_stable,
        direction: parse_manifold_direction(target_direction)?,
        step,
        integration_fraction,
        eigenvector_index,
        displacement,
        dt,
        method: match method {
            "fixed" => "fixed",
            "symplectic" => "symplectic",
            _ => "adaptive",
        },
        order,
        propagation_steps,
    })
    .map_err(to_py_err)?;

    let section_component = coord_component(section_axis)?;
    let projection = [
        coord_component(plane_coord0)?,
        coord_component(plane_coord1)?,
    ];
    let surface = SurfaceEvent::Plane {
        component: section_component,
        value: section_offset.unwrap_or(1.0 - system.mu),
        direction: section_direction,
    };
    let mut detection = native_core::poincare::synodic::SynodicDetectionSpec::default();
    detection.projection = projection;
    detection.interpolation = native_core::poincare::synodic::SampleInterpolation::Cubic;
    detection.segment_refine = 4;
    let spec = ManifoldConnectionsSpec {
        source: ManifoldConnectionsBranchSpec {
            trajectories: source
                .trajectories
                .iter()
                .map(|traj| traj.samples.clone())
                .collect(),
            time_direction: source.time_direction,
        },
        target: ManifoldConnectionsBranchSpec {
            trajectories: target
                .trajectories
                .iter()
                .map(|traj| traj.samples.clone())
                .collect(),
            time_direction: target.time_direction,
        },
        section: ManifoldConnectionsSectionSpec {
            surface,
            labels: (plane_coord0.to_string(), plane_coord1.to_string()),
            detection,
        },
        options: ManifoldConnectionsOptions {
            delta_v_tol,
            ballistic_tol,
            eps2d,
            n_workers: Some(1),
        },
    };
    let result = TransferService::run(
        TransferRequest::from_spec(TransferSpec::manifold_connections(spec)).map_err(to_py_err)?,
    )
    .map_err(to_py_err)?;
    let connections = PyList::empty(py);
    for (idx, candidate) in result.candidates.iter().enumerate() {
        let row = PyDict::new(py);
        row.set_item("id", format!("C{}", idx + 1))?;
        row.set_item(
            "kind",
            match candidate.kind {
                TransferKind::Ballistic => "ballistic",
                TransferKind::Impulsive => "impulsive",
            },
        )?;
        row.set_item("delta_v", candidate.delta_v)?;
        row.set_item("point2d", candidate.point2d.unwrap_or([0.0, 0.0]).to_vec())?;
        row.set_item("state_u", candidate.source.state.clone())?;
        row.set_item("state_s", candidate.target.state.clone())?;
        row.set_item("index_u", candidate.source.sample_index.unwrap_or(0))?;
        row.set_item("index_s", candidate.target.sample_index.unwrap_or(0))?;
        row.set_item("trajectory_index_u", candidate.source.trajectory_index)?;
        row.set_item("trajectory_index_s", candidate.target.trajectory_index)?;
        connections.append(row)?;
    }
    let out = PyDict::new(py);
    out.set_item("system", system.id.as_str())?;
    out.set_item("section_axis", section_axis)?;
    out.set_item("section_offset", section_offset.unwrap_or(1.0 - system.mu))?;
    out.set_item(
        "plane_coords",
        vec![plane_coord0.to_string(), plane_coord1.to_string()],
    )?;
    out.set_item("direction", section_direction)?;
    out.set_item(
        "points_src",
        result
            .source_points2d
            .iter()
            .map(|point| point.to_vec())
            .collect::<Vec<_>>(),
    )?;
    out.set_item(
        "points_tgt",
        result
            .target_points2d
            .iter()
            .map(|point| point.to_vec())
            .collect::<Vec<_>>(),
    )?;
    out.set_item(
        "labels",
        vec![plane_coord0.to_string(), plane_coord1.to_string()],
    )?;
    out.set_item("connections", connections)?;
    out.set_item("connection_count", result.candidates.len())?;
    out.set_item(
        "ballistic_count",
        result
            .candidates
            .iter()
            .filter(|candidate| matches!(candidate.kind, TransferKind::Ballistic))
            .count(),
    )?;
    out.set_item(
        "impulsive_count",
        result
            .candidates
            .iter()
            .filter(|candidate| matches!(candidate.kind, TransferKind::Impulsive))
            .count(),
    )?;
    out.set_item(
        "best_delta_v",
        result.candidates.first().map(|candidate| candidate.delta_v),
    )?;
    out.set_item(
        "logs",
        vec!["Run native manifold-connections search".to_string()],
    )?;
    Ok(out)
}

fn parse_zenith(value: &str) -> PyResult<Cr3bpZenith> {
    match value.to_ascii_lowercase().as_str() {
        "northern" => Ok(Cr3bpZenith::Northern),
        "southern" => Ok(Cr3bpZenith::Southern),
        _ => Err(PyValueError::new_err(
            "zenith must be 'northern' or 'southern'",
        )),
    }
}

fn parse_manifold_direction(value: &str) -> PyResult<Cr3bpManifoldDirection> {
    match value.to_ascii_lowercase().as_str() {
        "positive" => Ok(Cr3bpManifoldDirection::Positive),
        "negative" => Ok(Cr3bpManifoldDirection::Negative),
        _ => Err(PyValueError::new_err(
            "direction must be 'positive' or 'negative'",
        )),
    }
}

fn parse_section_coord(value: &str) -> PyResult<CenterSectionCoord> {
    match value.to_ascii_lowercase().as_str() {
        "q2" => Ok(CenterSectionCoord::Q2),
        "p2" => Ok(CenterSectionCoord::P2),
        "q3" => Ok(CenterSectionCoord::Q3),
        "p3" => Ok(CenterSectionCoord::P3),
        _ => Err(PyValueError::new_err(
            "section_coord must be one of q2, p2, q3, p3",
        )),
    }
}

fn parse_seeding_strategy(
    value: &str,
    section_coord: CenterSectionCoord,
) -> PyResult<CenterManifoldSeedingStrategy> {
    match value.to_ascii_lowercase().as_str() {
        "axis_aligned" => Ok(CenterManifoldSeedingStrategy::AxisAligned),
        "single_axis" => Ok(CenterManifoldSeedingStrategy::SingleAxis {
            axis: first_plane_axis(section_coord),
        }),
        "level_sets" => Ok(CenterManifoldSeedingStrategy::LevelSets),
        "radial" => Ok(CenterManifoldSeedingStrategy::Radial),
        "random" => Ok(CenterManifoldSeedingStrategy::Random { seed: None }),
        _ => Err(PyValueError::new_err(
            "seeding_strategy must be one of axis_aligned, single_axis, level_sets, radial, random",
        )),
    }
}

fn first_plane_axis(section_coord: CenterSectionCoord) -> CenterSectionCoord {
    match section_coord {
        CenterSectionCoord::Q3 | CenterSectionCoord::P3 => CenterSectionCoord::Q2,
        CenterSectionCoord::Q2 | CenterSectionCoord::P2 => CenterSectionCoord::Q3,
    }
}

fn section_coord_label(coord: CenterSectionCoord) -> &'static str {
    match coord {
        CenterSectionCoord::Q2 => "q2",
        CenterSectionCoord::P2 => "p2",
        CenterSectionCoord::Q3 => "q3",
        CenterSectionCoord::P3 => "p3",
    }
}

fn valid_axes_for_section(coord: CenterSectionCoord) -> Vec<String> {
    match coord {
        CenterSectionCoord::Q2 | CenterSectionCoord::P2 => vec!["q3".to_string(), "p3".to_string()],
        CenterSectionCoord::Q3 | CenterSectionCoord::P3 => vec!["q2".to_string(), "p2".to_string()],
    }
}

fn continuation_axis(family: Cr3bpPeriodicOrbitFamily, target_axis: &str) -> PyResult<usize> {
    match (family, target_axis.to_ascii_lowercase().as_str()) {
        (Cr3bpPeriodicOrbitFamily::Halo, "auto" | "z") => Ok(2),
        (Cr3bpPeriodicOrbitFamily::Lyapunov, "auto" | "x") => Ok(0),
        (Cr3bpPeriodicOrbitFamily::Lyapunov, "y") => Ok(1),
        (Cr3bpPeriodicOrbitFamily::Vertical, "auto" | "z") => Ok(2),
        (Cr3bpPeriodicOrbitFamily::Vertical, "x") => Ok(0),
        (Cr3bpPeriodicOrbitFamily::Vertical, "y") => Ok(1),
        _ => Err(PyValueError::new_err("invalid target axis for family")),
    }
}

fn propagate_periodic_orbit(
    mu: f64,
    initial_state: &[f64],
    period: f64,
    propagation_steps: usize,
) -> LeibnizResult<Vec<[f64; 6]>> {
    let t_eval: Vec<f64> = (0..=propagation_steps)
        .map(|idx| period * idx as f64 / propagation_steps as f64)
        .collect();
    let request = PropagationRequest::from_model_spec(
        dynamics::ModelSpec::Cr3bp { mu, scaling: None },
        initial_state.to_vec(),
        t_eval,
        integrator_config(),
        Vec::new(),
        dynamics::providers::ProviderBundleSpec::default(),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )?;
    let response = PropagationService::run(request)?;
    unpack_states(&response.result.states_flat)
}

fn integrator_config() -> integrators::IntegratorConfig {
    integrators::IntegratorConfig {
        method: integrators::IntegratorMethod::Dop853,
        order: 8,
        rtol: 1.0e-10,
        atol: 1.0e-10,
        max_step: 1.0e-2,
        min_step: 1.0e-12,
        max_steps: native_core::propagation::MAX_INTEGRATOR_STEPS,
    }
}

fn unpack_states(flat: &[f64]) -> LeibnizResult<Vec<[f64; 6]>> {
    if flat.len() % 6 != 0 {
        return Err(native_core::errors::LeibnizError::Runtime(
            "state history is not 6D".into(),
        ));
    }
    Ok(flat
        .chunks_exact(6)
        .map(|chunk| {
            let mut out = [0.0; 6];
            out.copy_from_slice(chunk);
            out
        })
        .collect())
}

fn trajectory_overlay<'py>(
    py: Python<'py>,
    id: &str,
    states_nd: Vec<[f64; 6]>,
    distance_scale_km: f64,
    period_nd: Option<f64>,
    jacobi: Option<f64>,
) -> PyResult<Bound<'py, PyDict>> {
    let row = PyDict::new(py);
    row.set_item("id", id)?;
    row.set_item(
        "states_rot_km",
        states_nd
            .iter()
            .map(|state| {
                vec![
                    state[0] * distance_scale_km,
                    state[1] * distance_scale_km,
                    state[2] * distance_scale_km,
                    state[3] * distance_scale_km,
                    state[4] * distance_scale_km,
                    state[5] * distance_scale_km,
                ]
            })
            .collect::<Vec<_>>(),
    )?;
    row.set_item("period_nd", period_nd)?;
    row.set_item("jacobi", jacobi)?;
    Ok(row)
}

fn coefficients_to_rows<'py>(
    py: Python<'py>,
    poly: &native_core::polynomial::Poly,
    tables: &native_core::polynomial::IndexTables,
) -> PyResult<Bound<'py, PyList>> {
    let rows = PyList::empty(py);
    for (degree, coeffs) in poly.iter().enumerate() {
        for (idx, coeff) in coeffs.iter().enumerate() {
            if coeff.re.abs() <= 1.0e-12 && coeff.im.abs() <= 1.0e-12 {
                continue;
            }
            let exps =
                native_core::polynomial::base::decode_multiindex(tables.clmo[degree][idx], degree);
            let labels = ["q1", "q2", "q3", "p1", "p2", "p3"];
            let term = exps
                .iter()
                .enumerate()
                .filter(|(_, exp)| **exp > 0)
                .map(|(var_idx, exp)| {
                    if *exp == 1 {
                        labels[var_idx].to_string()
                    } else {
                        format!("{}^{}", labels[var_idx], exp)
                    }
                })
                .collect::<Vec<_>>()
                .join("*");
            let row = PyDict::new(py);
            row.set_item("term", if term.is_empty() { "1" } else { &term })?;
            row.set_item("value", coeff.re.to_string())?;
            rows.append(row)?;
        }
    }
    Ok(rows)
}

fn reduced_to_synodic(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    reduced: [f64; 4],
    degree: usize,
) -> LeibnizResult<[f64; 6]> {
    let point = native_core::cr3bp::equilibria::collinear_point_data(mu, libration_point, degree)?;
    let local = [0.0, reduced[0], reduced[2], 0.0, reduced[1], reduced[3]];
    Ok(native_core::hamiltonian::transforms::local_to_synodic_collinear(&point, &local))
}

fn slice6(values: &[f64]) -> LeibnizResult<[f64; 6]> {
    let mut out = [0.0; 6];
    out.copy_from_slice(&values[..6]);
    Ok(out)
}

fn body_radius_km(name: &str) -> Option<f64> {
    match name {
        "sun" => Some(695700.0),
        "mercury" => Some(2439.7),
        "venus" => Some(6051.8),
        "earth" => Some(6378.137),
        "moon" => Some(1737.4),
        "mars" => Some(3396.19),
        "jupiter" => Some(69911.0),
        "io" => Some(1821.5),
        "europa" => Some(1560.8),
        "ganymede" => Some(2631.2),
        "callisto" => Some(2410.3),
        "saturn" => Some(58232.0),
        "titan" => Some(2574.8),
        "enceladus" => Some(252.1),
        "pluto" => Some(1188.3),
        _ => None,
    }
}

fn coord_component(axis: &str) -> PyResult<usize> {
    match axis.to_ascii_lowercase().as_str() {
        "x" => Ok(0),
        "y" => Ok(1),
        "z" => Ok(2),
        "vx" => Ok(3),
        "vy" => Ok(4),
        "vz" => Ok(5),
        _ => Err(PyValueError::new_err(
            "coordinate must be one of x, y, z, vx, vy, vz",
        )),
    }
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let _ = list_named_systems();
    m.add_function(wrap_pyfunction!(cr3bp_mu_for_system, m)?)?;
    m.add_function(wrap_pyfunction!(cr3bp_system_info, m)?)?;
    m.add_function(wrap_pyfunction!(cr3bp_state_geometry, m)?)?;
    m.add_function(wrap_pyfunction!(convert_cr3bp_output, m)?)?;
    m.add_function(wrap_pyfunction!(generate_cr3bp_libration_points, m)?)?;
    m.add_function(wrap_pyfunction!(generate_cr3bp_initial_condition, m)?)?;
    m.add_function(wrap_pyfunction!(generate_cr3bp_orbit_family, m)?)?;
    m.add_function(wrap_pyfunction!(generate_cr3bp_manifold, m)?)?;
    m.add_function(wrap_pyfunction!(generate_cr3bp_center_manifold, m)?)?;
    m.add_function(wrap_pyfunction!(generate_cr3bp_center_manifold_map, m)?)?;
    m.add_function(wrap_pyfunction!(lift_cr3bp_center_manifold_map_point, m)?)?;
    m.add_function(wrap_pyfunction!(
        generate_cr3bp_heteroclinic_connections,
        m
    )?)?;
    Ok(())
}
