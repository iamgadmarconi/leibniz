use native_core::{
    center_manifold::types::{CenterManifoldSeedingStrategy, CenterSectionCoord},
    coordinates::cr3bp::{
        crtbp_energy, energy_to_jacobi, primary_distance, rotating_to_inertial, secondary_distance,
    },
    cr3bp::{
        Cr3bpCenterManifoldLiftRequest, Cr3bpCenterManifoldMapRequest, Cr3bpCenterManifoldRequest,
        Cr3bpHeteroclinicConnectionsRequest, Cr3bpLibrationPointId, Cr3bpManifoldDirection,
        Cr3bpManifoldRequest, Cr3bpOrbitFamilyRequest, Cr3bpOrbitFamilyTarget,
        Cr3bpPeriodicOrbitFamily, Cr3bpService, Cr3bpZenith, OrbitFamilySeedRequest,
        libration_points, list_named_systems, named_system,
    },
    frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    transfers::TransferKind,
};
use numpy::PyReadonlyArray1;
use pyo3::{exceptions::PyValueError, prelude::*, types::PyModule};

use crate::{
    bindings::common::to_py_err,
    types::{
        context::PyContext,
        cr3bp::{HeteroclinicSectionConfig, ManifoldConfig, OrbitSeed},
        cr3bp_results::{
            Cr3bpCenterManifoldMapResult, Cr3bpCenterManifoldResult, Cr3bpCoefficientTerm,
            Cr3bpConnectionCandidate, Cr3bpConvertedOutput, Cr3bpHeteroclinicConnectionsResult,
            Cr3bpInitialConditionResult, Cr3bpLibrationPoint, Cr3bpLibrationPointSet,
            Cr3bpLiftPointResult, Cr3bpManifoldResult, Cr3bpOrbitFamilyResult, Cr3bpStateGeometry,
            Cr3bpSystemInfo,
        },
        trajectory::Trajectory,
    },
};

#[pyfunction]
fn cr3bp_mu_for_system(system_id: &str) -> PyResult<f64> {
    Ok(named_system(system_id).map_err(to_py_err)?.mu)
}

#[pyfunction]
fn cr3bp_system_info(system_id: &str) -> PyResult<Cr3bpSystemInfo> {
    let system = named_system(system_id).map_err(to_py_err)?;
    Ok(Cr3bpSystemInfo {
        key: system.id.as_str().to_string(),
        primary: system.primary.to_string(),
        secondary: system.secondary.to_string(),
        mu_primary: system.mu_primary,
        mu_secondary: system.mu_secondary,
        mu_total: system.mu_total(),
        mu: system.mu,
        distance_scale_km: system.distance_scale_km,
        time_scale_s: system.time_scale_s(),
        velocity_scale_km_s: system.velocity_scale_km_s(),
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, state, ctx))]
fn cr3bp_state_geometry<'py>(
    _py: Python<'py>,
    system_id: &str,
    state: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
) -> PyResult<Cr3bpStateGeometry> {
    let ctx = ctx.inner;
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
    let r1 = primary_distance(&full, system.mu);
    let r2 = secondary_distance(&full, system.mu);
    let (primary_surface_radius, secondary_surface_radius, inside_primary, inside_secondary) =
        if let (Some(primary_radius), Some(secondary_radius)) = (
            body_radius_km(system.primary, ctx.bodies()),
            body_radius_km(system.secondary, ctx.bodies()),
        ) {
            let primary_surface = primary_radius / system.distance_scale_km;
            let secondary_surface = secondary_radius / system.distance_scale_km;
            (
                Some(primary_surface),
                Some(secondary_surface),
                Some(r1 <= primary_surface),
                Some(r2 <= secondary_surface),
            )
        } else {
            (None, None, None, None)
        };
    Ok(Cr3bpStateGeometry {
        x: full[0],
        y: full[1],
        z: full[2],
        r1,
        r2,
        mu: system.mu,
        primary_surface_radius,
        secondary_surface_radius,
        inside_primary,
        inside_secondary,
    })
}

#[pyfunction]
fn convert_cr3bp_output(
    system_id: &str,
    output_times: Vec<f64>,
    output_states: Vec<Vec<f64>>,
) -> PyResult<Cr3bpConvertedOutput> {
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

    let frame = Frame {
        origin: FrameOrigin::SystemBarycenter {
            primary: system.primary.to_string(),
            secondary: system.secondary.to_string(),
        },
        axes: FrameAxes::Inertial(InertialAxes::J2000),
    };

    Ok(Cr3bpConvertedOutput {
        times_s: output_times_s,
        states_km: converted_states,
        frame,
        primary_name: system.primary.to_string(),
        secondary_name: system.secondary.to_string(),
        primary_positions_km: primary_positions,
        secondary_positions_km: secondary_positions,
    })
}

#[pyfunction]
fn generate_cr3bp_libration_points(system_id: &str) -> PyResult<Cr3bpLibrationPointSet> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let points = libration_points(system.mu).map_err(to_py_err)?;
    let typed_points = points
        .into_iter()
        .map(|point| Cr3bpLibrationPoint {
            id: point.id.index(),
            index: point.id.index(),
            position_rot_km: point
                .position_rot_nd
                .iter()
                .map(|value| value * system.distance_scale_km)
                .collect(),
            position_rot_nd: point.position_rot_nd.to_vec(),
            jacobi: Some(point.jacobi),
        })
        .collect();
    Ok(Cr3bpLibrationPointSet {
        system: system.id.as_str().to_string(),
        primary: system.primary.to_string(),
        secondary: system.secondary.to_string(),
        mu: system.mu,
        points: typed_points,
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, family, libration_point, amplitude_x=None, amplitude_y=None, amplitude_z=None, zenith="northern", target_jacobi=None, phi=0.0, psi=0.0))]
fn generate_cr3bp_initial_condition(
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
) -> PyResult<Cr3bpInitialConditionResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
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
        return Ok(Cr3bpInitialConditionResult {
            system: system.id.as_str().to_string(),
            family: "lissajous".to_string(),
            libration_point: libration_point.index(),
            mu: system.mu,
            initial_state: state.to_vec(),
            period_nd: None,
            jacobi: Some(energy_to_jacobi(crtbp_energy(&state, system.mu))),
        });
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
    Ok(Cr3bpInitialConditionResult {
        system: system.id.as_str().to_string(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        mu: system.mu,
        initial_state: result.initial_state.to_vec(),
        period_nd: Some(result.period_nd),
        jacobi: Some(result.jacobi),
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, seed, ctx, target_axis="auto", target_parameter=None, step_size=0.01, max_members=30, propagation_steps=1000))]
fn generate_cr3bp_orbit_family(
    py: Python<'_>,
    system_id: &str,
    seed: &OrbitSeed,
    ctx: &PyContext,
    target_axis: &str,
    target_parameter: Option<f64>,
    step_size: f64,
    max_members: usize,
    propagation_steps: usize,
) -> PyResult<Cr3bpOrbitFamilyResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let seed_request = seed.to_seed_request(system.mu)?;
    let family = seed_request.family;
    let libration_point = seed_request.libration_point;
    let request = Cr3bpOrbitFamilyRequest {
        system,
        seed: seed_request,
        target: parse_orbit_family_target(target_axis)?,
        target_parameter,
        step_size,
        max_members,
        propagation_steps,
    };
    let result = py
        .detach(move || Cr3bpService::generate_orbit_family(request, ctx.inner))
        .map_err(to_py_err)?;
    let trajectories = result
        .members
        .iter()
        .map(|member| Trajectory {
            inner: member.trajectory.clone(),
        })
        .collect();
    Ok(Cr3bpOrbitFamilyResult {
        system: system.id.as_str().to_string(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        accepted_count: result.continuation.accepted_count,
        rejected_count: result.continuation.rejected_count,
        success_rate: result.continuation.success_rate,
        iterations: result.continuation.iterations,
        trajectories,
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, seed, config))]
fn generate_cr3bp_manifold(
    py: Python<'_>,
    system_id: &str,
    seed: &OrbitSeed,
    config: &ManifoldConfig,
) -> PyResult<Cr3bpManifoldResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let seed_request = seed.to_seed_request(system.mu)?;
    let family = seed_request.family;
    let libration_point = seed_request.libration_point;
    let direction = config.parse_direction()?;
    let stable = config.stable;
    let direction_str = direction.as_str().to_string();
    let request = Cr3bpManifoldRequest {
        mu: system.mu,
        family,
        libration_point,
        amplitude_x: seed_request.amplitude_x,
        amplitude_z: seed_request.amplitude_z,
        zenith: seed_request.zenith,
        target_jacobi: seed_request.target_jacobi,
        stable,
        direction,
        step: config.step,
        integration_fraction: config.integration_fraction,
        eigenvector_index: config.eigenvector_index,
        displacement: config.displacement,
        dt: config.dt,
        method: config.method_str(),
        order: config.order,
        propagation_steps: config.propagation_steps,
    };
    let result = py
        .detach(move || Cr3bpService::run_manifold(request))
        .map_err(to_py_err)?;
    let trajectories = result
        .trajectories
        .iter()
        .cloned()
        .map(|inner| Trajectory { inner })
        .collect();
    Ok(Cr3bpManifoldResult {
        system: system.id.as_str().to_string(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        stable,
        direction: direction_str,
        success_rate: result.success_rate,
        trajectories,
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, libration_point, degree=6, energy=0.7, section_coord="q3"))]
fn generate_cr3bp_center_manifold(
    py: Python<'_>,
    system_id: &str,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
) -> PyResult<Cr3bpCenterManifoldResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let request = Cr3bpCenterManifoldRequest {
        system,
        libration_point,
        degree,
        energy,
        section_coord,
    };
    let result = py
        .detach(move || Cr3bpService::generate_center_manifold(request))
        .map_err(to_py_err)?;
    let coefficients = coefficients_to_rows(
        result.prepared.runtime.energy_polynomial(),
        result.prepared.runtime.tables(),
    );
    Ok(Cr3bpCenterManifoldResult {
        system: system.id.as_str().to_string(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord_label(section_coord).to_string(),
        seed_state: result.seed_state.to_vec(),
        coefficients,
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, libration_point, degree=6, energy=0.7, section_coord="q3", axis_x="p2", axis_y="q3", seeding_strategy=None, n_seeds=None, iterations=None))]
fn generate_cr3bp_center_manifold_map(
    py: Python<'_>,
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
) -> PyResult<Cr3bpCenterManifoldMapResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let request = Cr3bpCenterManifoldMapRequest {
        system,
        libration_point,
        degree,
        energy,
        section_coord,
        seeding_strategy: seeding_strategy
            .map(|value| parse_seeding_strategy(value, section_coord))
            .transpose()?,
        n_seeds,
        iterations,
    };
    let axis_x = axis_x.to_string();
    let axis_y = axis_y.to_string();
    let result = py
        .detach(move || Cr3bpService::generate_center_manifold_map(request))
        .map_err(to_py_err)?;
    let valid_axes = valid_axes_for_section(section_coord);
    let coefficients = coefficients_to_rows(
        result.prepared.runtime.energy_polynomial(),
        result.prepared.runtime.tables(),
    );
    if !valid_axes.contains(&axis_x) || !valid_axes.contains(&axis_y) {
        return Err(PyValueError::new_err(format!(
            "Axis selection must be in {:?}",
            valid_axes
        )));
    }
    let idx_x = valid_axes
        .iter()
        .position(|label| label == &axis_x)
        .unwrap_or(0);
    let idx_y = valid_axes
        .iter()
        .position(|label| label == &axis_y)
        .unwrap_or(1);
    let points = result
        .map
        .points
        .iter()
        .map(|point| vec![point.plane_point[idx_x], point.plane_point[idx_y]])
        .collect::<Vec<_>>();
    Ok(Cr3bpCenterManifoldMapResult {
        system: system.id.as_str().to_string(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord_label(section_coord).to_string(),
        axis_x,
        axis_y,
        valid_axes,
        points,
        coefficients,
    })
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
) -> PyResult<Cr3bpLiftPointResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let plane = point.as_slice()?;
    if plane.len() < 2 {
        return Err(PyValueError::new_err("point must contain two values"));
    }
    let plane_point = [plane[0], plane[1]];
    let request = Cr3bpCenterManifoldLiftRequest {
        system,
        libration_point,
        degree,
        energy,
        section_coord,
        point: plane_point,
    };
    let result = py
        .detach(move || Cr3bpService::lift_center_manifold_point(request))
        .map_err(to_py_err)?;
    Ok(Cr3bpLiftPointResult {
        system: system.id.as_str().to_string(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord_label(section_coord).to_string(),
        point: vec![plane_point[0], plane_point[1]],
        seed_state: result.seed_state.to_vec(),
    })
}

#[pyfunction]
#[pyo3(signature = (system_id, source_seed, target_seed, source_stable, source_direction, target_stable, target_direction, config, section))]
fn generate_cr3bp_heteroclinic_connections(
    py: Python<'_>,
    system_id: &str,
    source_seed: &OrbitSeed,
    target_seed: &OrbitSeed,
    source_stable: bool,
    source_direction: &str,
    target_stable: bool,
    target_direction: &str,
    config: &ManifoldConfig,
    section: &HeteroclinicSectionConfig,
) -> PyResult<Cr3bpHeteroclinicConnectionsResult> {
    let system = named_system(system_id).map_err(to_py_err)?;
    let source_seed_request = source_seed.to_seed_request(system.mu)?;
    let target_seed_request = target_seed.to_seed_request(system.mu)?;

    // Extract all data from borrowed Python types before releasing the GIL
    let source_request = Cr3bpManifoldRequest {
        mu: system.mu,
        family: source_seed_request.family,
        libration_point: source_seed_request.libration_point,
        amplitude_x: source_seed_request.amplitude_x,
        amplitude_z: source_seed_request.amplitude_z,
        zenith: source_seed_request.zenith,
        target_jacobi: source_seed_request.target_jacobi,
        stable: source_stable,
        direction: parse_manifold_direction(source_direction)?,
        step: config.step,
        integration_fraction: config.integration_fraction,
        eigenvector_index: config.eigenvector_index,
        displacement: config.displacement,
        dt: config.dt,
        method: config.method_str(),
        order: config.order,
        propagation_steps: config.propagation_steps,
    };
    let target_request = Cr3bpManifoldRequest {
        mu: system.mu,
        family: target_seed_request.family,
        libration_point: target_seed_request.libration_point,
        amplitude_x: target_seed_request.amplitude_x,
        amplitude_z: target_seed_request.amplitude_z,
        zenith: target_seed_request.zenith,
        target_jacobi: target_seed_request.target_jacobi,
        stable: target_stable,
        direction: parse_manifold_direction(target_direction)?,
        step: config.step,
        integration_fraction: config.integration_fraction,
        eigenvector_index: config.eigenvector_index,
        displacement: config.displacement,
        dt: config.dt,
        method: config.method_str(),
        order: config.order,
        propagation_steps: config.propagation_steps,
    };

    let section_axis = section.section_axis.clone();
    let plane_coord0 = section.plane_coord0.clone();
    let plane_coord1 = section.plane_coord1.clone();
    let section_component = coord_component(&section.section_axis)?;
    let projection = [
        coord_component(&section.plane_coord0)?,
        coord_component(&section.plane_coord1)?,
    ];
    let section_offset = section.section_offset.unwrap_or(1.0 - system.mu);
    let section_direction = section.section_direction;
    let delta_v_tol = section.delta_v_tol;
    let ballistic_tol = section.ballistic_tol;
    let eps2d = section.eps2d;
    // Clone for the result fields; originals move into the closure.
    let plane_coords_result = vec![plane_coord0.clone(), plane_coord1.clone()];
    let labels_for_closure = (plane_coord0, plane_coord1);

    let request = Cr3bpHeteroclinicConnectionsRequest {
        source: source_request,
        target: target_request,
        section_component,
        projection,
        section_offset,
        section_direction,
        labels: labels_for_closure,
        delta_v_tol,
        ballistic_tol,
        eps2d,
    };
    let result = py
        .detach(move || Cr3bpService::generate_heteroclinic_connections(request))
        .map_err(to_py_err)?;

    let connections: Vec<Cr3bpConnectionCandidate> = result
        .candidates
        .iter()
        .enumerate()
        .map(|(idx, candidate)| Cr3bpConnectionCandidate {
            id: format!("C{}", idx + 1),
            kind: match candidate.kind {
                TransferKind::Ballistic => "ballistic".to_string(),
                TransferKind::Impulsive => "impulsive".to_string(),
            },
            delta_v: candidate.delta_v,
            point2d: candidate.point2d.unwrap_or([0.0, 0.0]).to_vec(),
            state_u: candidate.source.state.clone(),
            state_s: candidate.target.state.clone(),
            index_u: candidate.source.sample_index.unwrap_or(0),
            index_s: candidate.target.sample_index.unwrap_or(0),
            trajectory_index_u: candidate.source.trajectory_index,
            trajectory_index_s: candidate.target.trajectory_index,
        })
        .collect();
    let ballistic_count = result
        .candidates
        .iter()
        .filter(|candidate| matches!(candidate.kind, TransferKind::Ballistic))
        .count();
    let impulsive_count = result
        .candidates
        .iter()
        .filter(|candidate| matches!(candidate.kind, TransferKind::Impulsive))
        .count();
    Ok(Cr3bpHeteroclinicConnectionsResult {
        system: system.id.as_str().to_string(),
        section_axis,
        section_offset,
        plane_coords: plane_coords_result.clone(),
        direction: section_direction,
        points_src: result
            .source_points2d
            .iter()
            .map(|point| point.to_vec())
            .collect(),
        points_tgt: result
            .target_points2d
            .iter()
            .map(|point| point.to_vec())
            .collect(),
        labels: plane_coords_result,
        connection_count: result.candidates.len(),
        ballistic_count,
        impulsive_count,
        best_delta_v: result.candidates.first().map(|candidate| candidate.delta_v),
        connections,
    })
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

fn parse_orbit_family_target(value: &str) -> PyResult<Cr3bpOrbitFamilyTarget> {
    match value.to_ascii_lowercase().as_str() {
        "auto" => Ok(Cr3bpOrbitFamilyTarget::Auto),
        "x" => Ok(Cr3bpOrbitFamilyTarget::X),
        "y" => Ok(Cr3bpOrbitFamilyTarget::Y),
        "z" => Ok(Cr3bpOrbitFamilyTarget::Z),
        "jacobi" => Ok(Cr3bpOrbitFamilyTarget::Jacobi),
        _ => Err(PyValueError::new_err(
            "target_axis must be one of auto, x, y, z, jacobi",
        )),
    }
}

fn coefficients_to_rows(
    poly: &native_core::polynomial::Poly,
    tables: &native_core::polynomial::IndexTables,
) -> Vec<Cr3bpCoefficientTerm> {
    let mut rows = Vec::new();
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
            rows.push(Cr3bpCoefficientTerm {
                term: if term.is_empty() {
                    "1".to_string()
                } else {
                    term
                },
                value: coeff.re.to_string(),
            });
        }
    }
    rows
}

fn body_radius_km(name: &str, registry: &native_core::bodies::BodyRegistry) -> Option<f64> {
    registry.get(name).map(|b| b.radius_km)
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

#[cfg(test)]
mod tests {
    use native_core::{
        bodies::global_body_registry,
        context::Context,
        coordinates::cr3bp::rotating_to_inertial,
        cr3bp::{
            Cr3bpCenterManifoldMapRequest as CoreCenterManifoldMapRequest,
            Cr3bpOrbitFamilyRequest as CoreOrbitFamilyRequest,
            Cr3bpOrbitFamilyTarget as CoreOrbitFamilyTarget, Cr3bpService, named_system,
        },
        dynamics::context::{Cr3bpScaling, StateLayout, UnitSystem},
        errors::{LeibnizError, LeibnizResult},
        spice::SpiceBackend,
    };

    use super::*;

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
        let bodies = global_body_registry();
        PyContext {
            inner: Context::new(spice, bodies),
        }
    }

    #[test]
    fn generate_cr3bp_orbit_family_matches_core_service() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let seed = OrbitSeed {
                family: crate::types::cr3bp::OrbitFamily::Lyapunov,
                libration_point: 1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: crate::types::cr3bp::Zenith::Northern,
                target_jacobi: None,
            };

            let binding_result = generate_cr3bp_orbit_family(
                py,
                "earth_moon",
                &seed,
                &ctx,
                "auto",
                None,
                0.02,
                2,
                32,
            )
            .expect("binding orbit-family call should succeed");

            let system = named_system("earth_moon").expect("earth_moon should resolve");
            let core_result = Cr3bpService::generate_orbit_family(
                CoreOrbitFamilyRequest {
                    system,
                    seed: seed
                        .to_seed_request(system.mu)
                        .expect("seed should convert to core request"),
                    target: CoreOrbitFamilyTarget::Auto,
                    target_parameter: None,
                    step_size: 0.02,
                    max_members: 2,
                    propagation_steps: 32,
                },
                ctx.inner,
            )
            .expect("core orbit-family service should succeed");

            assert_eq!(
                binding_result.accepted_count,
                core_result.continuation.accepted_count
            );
            assert_eq!(binding_result.trajectories.len(), core_result.members.len());
            assert_eq!(
                binding_result.trajectories[0].inner.units(),
                UnitSystem::Nondimensional
            );
            assert_eq!(
                binding_result.trajectories[0].inner.metadata().state_layout,
                StateLayout::Translational6
            );
            assert!(matches!(
                binding_result.trajectories[0].inner.frame().origin,
                FrameOrigin::SystemBarycenter { .. }
            ));
        });
    }

    #[test]
    fn generate_cr3bp_manifold_returns_canonical_history_with_distinct_scaling() {
        Python::initialize();
        Python::attach(|py| {
            let seed = OrbitSeed {
                family: crate::types::cr3bp::OrbitFamily::Lyapunov,
                libration_point: 1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: crate::types::cr3bp::Zenith::Northern,
                target_jacobi: None,
            };
            let config = ManifoldConfig {
                stable: false,
                direction: "positive".to_string(),
                step: 0.5,
                integration_fraction: 0.1,
                eigenvector_index: 1,
                displacement: 1.0e-6,
                dt: 1.0e-2,
                method: "adaptive".to_string(),
                order: 8,
                propagation_steps: 200,
            };

            let binding_result = generate_cr3bp_manifold(py, "earth_moon", &seed, &config)
                .expect("binding manifold call should succeed");
            let system = named_system("earth_moon").expect("earth_moon should resolve");
            let trajectory = &binding_result.trajectories[0].inner;

            assert_eq!(trajectory.units(), UnitSystem::Nondimensional);
            assert_eq!(
                trajectory.metadata().state_layout,
                StateLayout::Translational6
            );
            assert!(trajectory.frame().is_synodic());

            let state: [f64; 6] = trajectory
                .state_at_index(0)
                .expect("trajectory should expose first state")
                .try_into()
                .expect("trajectory state should stay 6D");
            let inertial = rotating_to_inertial(&state, trajectory.times()[0]);
            let dimensionalized = trajectory
                .dimensionalize(&Cr3bpScaling {
                    l_star: system.distance_scale_km,
                    t_star: system.time_scale_s(),
                })
                .expect("canonical trajectory should dimensionalize");
            let dim_state = dimensionalized
                .state_at_index(0)
                .expect("dimensionalized trajectory should expose first state");

            assert!((dim_state[0] - inertial[0] * system.distance_scale_km).abs() < 1.0e-9);
            assert!((dim_state[1] - inertial[1] * system.distance_scale_km).abs() < 1.0e-9);
            assert!((dim_state[2] - inertial[2] * system.distance_scale_km).abs() < 1.0e-9);
            assert!((dim_state[3] - inertial[3] * system.velocity_scale_km_s()).abs() < 1.0e-9);
            assert!((dim_state[4] - inertial[4] * system.velocity_scale_km_s()).abs() < 1.0e-9);
            assert!((dim_state[5] - inertial[5] * system.velocity_scale_km_s()).abs() < 1.0e-9);
        });
    }

    #[test]
    fn generate_cr3bp_center_manifold_map_matches_core_service() {
        Python::initialize();
        Python::attach(|py| {
            let binding_result = generate_cr3bp_center_manifold_map(
                py,
                "earth_moon",
                1,
                4,
                0.7,
                "q3",
                "q2",
                "p2",
                Some("axis_aligned"),
                Some(6),
                Some(2),
            )
            .expect("binding center-manifold map call should succeed");

            let core_result =
                Cr3bpService::generate_center_manifold_map(CoreCenterManifoldMapRequest {
                    system: named_system("earth_moon").expect("earth_moon should resolve"),
                    libration_point: Cr3bpLibrationPointId::L1,
                    degree: 4,
                    energy: 0.7,
                    section_coord: CenterSectionCoord::Q3,
                    seeding_strategy: Some(CenterManifoldSeedingStrategy::AxisAligned),
                    n_seeds: Some(6),
                    iterations: Some(2),
                })
                .expect("core center-manifold service should succeed");

            assert_eq!(binding_result.points.len(), core_result.map.points.len());
            assert_eq!(
                binding_result.valid_axes,
                vec!["q2".to_string(), "p2".to_string()]
            );
        });
    }
}
