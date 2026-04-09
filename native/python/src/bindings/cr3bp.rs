use native_core::{
    center_manifold::{
        map::lift_plane_to_center_manifold,
        request::CenterManifoldMapRequest,
        service::CenterManifoldService,
        types::{CenterManifoldMapSpec, CenterManifoldSeedingStrategy, CenterSectionCoord},
    },
    continuation::{
        ContinuationParameterSelector, ContinuationRequest, ContinuationService, ContinuationSpec,
        Cr3bpPeriodicOrbitContinuationSpec,
    },
    coordinates::cr3bp::{
        crtbp_energy, energy_to_jacobi, primary_distance, rotating_to_inertial, secondary_distance,
    },
    cr3bp::{
        Cr3bpLibrationPointId, Cr3bpManifoldDirection, Cr3bpManifoldRequest,
        Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest, generate_manifold,
        libration_points, list_named_systems, named_system, prepare_center_manifold_runtime,
    },
    errors::{LeibnizError, LeibnizResult},
    events::SurfaceEvent,
    frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    integrators,
    propagation::{
        NativeEventConfig, PropagationOptions, diagnostics::DiagnosticsOptions,
        events::EventOptions, request::PropagationRequest, service::PropagationService,
    },
    scenario::{DynamicsSpec, ScenarioSpec},
    spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    transfers::{
        ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions, ManifoldConnectionsSectionSpec,
        ManifoldConnectionsSpec, TransferKind, TransferRequest, TransferService, TransferSpec,
    },
    units::GravParam,
    validation::Validatable,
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
            Cr3bpSystemInfo, Cr3bpTrajectoryOverlay,
        },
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
#[pyo3(signature = (system_id, seed, target_axis="auto", target_parameter=None, step_size=0.01, max_members=30, propagation_steps=1000))]
fn generate_cr3bp_orbit_family(
    py: Python<'_>,
    system_id: &str,
    seed: &OrbitSeed,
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
    let corrected =
        native_core::cr3bp::corrected_initial_condition(seed_request.clone()).map_err(to_py_err)?;
    let use_jacobi_continuation = target_axis.trim().eq_ignore_ascii_case("jacobi");
    let (selector, target_bounds) = if use_jacobi_continuation {
        let step_sign = if step_size == 0.0 {
            1.0
        } else {
            step_size.signum()
        };
        let default_target = corrected.jacobi + 0.05 * step_sign;
        let target = match target_parameter {
            Some(t) if (t - corrected.jacobi).abs() > 1.0e-8 => t,
            _ => default_target,
        };
        (
            ContinuationParameterSelector::TargetJacobi,
            [corrected.jacobi, target],
        )
    } else {
        let axis = continuation_axis(family, target_axis)?;
        let seed_value = corrected.initial_state[axis];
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
    let initial_seed =
        native_core::cr3bp::families::initial_seed(seed_request.clone()).map_err(to_py_err)?;
    let mut spec = Cr3bpPeriodicOrbitContinuationSpec::natural(
        native_core::cr3bp::families::correction_spec(seed_request, initial_seed)
            .map_err(to_py_err)?,
        selector,
        target_bounds,
        step_size,
    );
    spec.max_members = max_members;
    spec.max_retries_per_step = 20;
    let continuation_request =
        ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .map_err(to_py_err)?;
    let validated = Validatable::validate(continuation_request).map_err(to_py_err)?;
    let (result, trajectories) = py
        .detach(move || -> LeibnizResult<_> {
            let result = ContinuationService::run(validated)?;
            let mut trajectories = Vec::new();
            for (idx, point) in result.points.iter().enumerate() {
                trajectories.push(trajectory_overlay(
                    &format!("F{}", idx + 1),
                    propagate_periodic_orbit(
                        system.mu,
                        &point.corrected_state,
                        point.full_period,
                        propagation_steps,
                    )?,
                    system.distance_scale_km,
                    system.primary,
                    system.secondary,
                    Some(point.full_period),
                    Some(energy_to_jacobi(crtbp_energy(
                        &slice6(&point.corrected_state)?,
                        system.mu,
                    ))),
                ));
            }
            Ok((result, trajectories))
        })
        .map_err(to_py_err)?;
    Ok(Cr3bpOrbitFamilyResult {
        system: system.id.as_str().to_string(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        accepted_count: result.accepted_count,
        rejected_count: result.rejected_count,
        success_rate: result.success_rate,
        iterations: result.iterations,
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
    let (success_rate, trajectories) = py
        .detach(move || -> LeibnizResult<_> {
            let result = generate_manifold(request)?;
            let trajectories: Vec<_> = result
                .trajectories
                .iter()
                .map(|traj| {
                    trajectory_overlay(
                        &traj.id,
                        traj.samples.states.clone(),
                        system.distance_scale_km,
                        system.primary,
                        system.secondary,
                        None,
                        Some(result.corrected_orbit.jacobi),
                    )
                })
                .collect();
            Ok((result.success_rate, trajectories))
        })
        .map_err(to_py_err)?;
    Ok(Cr3bpManifoldResult {
        system: system.id.as_str().to_string(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        stable,
        direction: direction_str,
        success_rate,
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
    let mu = system.mu;
    let (seed_state, coefficients) = py
        .detach(move || -> LeibnizResult<_> {
            let prepared = prepare_center_manifold_runtime(mu, libration_point, degree)?;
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
            .ok_or_else(|| {
                LeibnizError::ValueError("failed to lift center-manifold seed".into())
            })?;
            let seed_state = reduced_to_synodic(mu, libration_point, reduced, degree)?;
            let coefficients = coefficients_to_rows(
                prepared.runtime.energy_polynomial(),
                prepared.runtime.tables(),
            );
            Ok((seed_state.to_vec(), coefficients))
        })
        .map_err(to_py_err)?;
    Ok(Cr3bpCenterManifoldResult {
        system: system.id.as_str().to_string(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord_label(section_coord).to_string(),
        seed_state,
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
    let cm_request = CenterManifoldMapRequest::from_spec(spec).map_err(to_py_err)?;
    let validated = Validatable::validate(cm_request).map_err(to_py_err)?;
    let axis_x = axis_x.to_string();
    let axis_y = axis_y.to_string();
    let (result, valid_axes, coefficients) = py
        .detach(move || -> LeibnizResult<_> {
            let result = CenterManifoldService::run(validated)?;
            let valid_axes = valid_axes_for_section(section_coord);
            let coefficients = coefficients_to_rows(
                prepared.runtime.energy_polynomial(),
                prepared.runtime.tables(),
            );
            Ok((result, valid_axes, coefficients))
        })
        .map_err(to_py_err)?;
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
    let mu = system.mu;
    let seed_state = py
        .detach(move || -> LeibnizResult<_> {
            let prepared = prepare_center_manifold_runtime(mu, libration_point, degree)?;
            let reduced = lift_plane_to_center_manifold(
                plane_point,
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
            .ok_or_else(|| {
                LeibnizError::ValueError("failed to lift center-manifold point".into())
            })?;
            let seed_state = reduced_to_synodic(mu, libration_point, reduced, degree)?;
            Ok(seed_state.to_vec())
        })
        .map_err(to_py_err)?;
    Ok(Cr3bpLiftPointResult {
        system: system.id.as_str().to_string(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord_label(section_coord).to_string(),
        point: vec![plane_point[0], plane_point[1]],
        seed_state,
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

    let result = py
        .detach(move || -> LeibnizResult<_> {
            let source = generate_manifold(source_request)?;
            let target = generate_manifold(target_request)?;

            let surface = SurfaceEvent::Plane {
                component: section_component,
                value: section_offset,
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
                    labels: labels_for_closure,
                    detection,
                },
                options: ManifoldConnectionsOptions {
                    delta_v_tol,
                    ballistic_tol,
                    eps2d,
                    n_workers: Some(1),
                },
            };
            TransferService::run(TransferRequest::from_spec(
                TransferSpec::manifold_connections(spec),
            )?)
        })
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
    let spacecraft = Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0)?)?;
    let state = SpacecraftState::from_state_vector(
        TimeTag::Nondimensional(0.0),
        FrameSpec::rotating_nondimensional("CR3BP_ROT"),
        initial_state.to_vec(),
    )?;
    let scenario = ScenarioSpec::new(
        DynamicsSpec::Cr3bp {
            system: None,
            mu: Some(GravParam::new(mu)),
        },
        "CR3BP_ROT",
        None,
        None,
        Vec::new(),
        Vec::new(),
    )?;
    let options = PropagationOptions::new(
        t_eval,
        integrator_config(),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )?;
    let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
        scenario,
        spacecraft,
        state,
        options,
        native_core::maneuvers::types::ManeuverPlan::default(),
        native_core::maneuvers::event_conditions::EventContext::default(),
    )?;
    let prepared = PropagationService::prepare(request)?;
    let response = PropagationService::run(prepared)?;
    unpack_states(response.trajectory.states_flat())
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

fn trajectory_overlay(
    id: &str,
    states_nd: Vec<[f64; 6]>,
    distance_scale_km: f64,
    primary: &str,
    secondary: &str,
    period_nd: Option<f64>,
    jacobi: Option<f64>,
) -> Cr3bpTrajectoryOverlay {
    Cr3bpTrajectoryOverlay {
        id: id.to_string(),
        states_rot_km: states_nd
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
            .collect(),
        frame: Frame::cr3bp_synodic(primary, secondary),
        period_nd,
        jacobi,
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
