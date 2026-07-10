use native_core::dynamics::{
    center_manifold::types::{CenterManifoldSeedingStrategy, CenterSectionCoord},
    cr3bp::{
        Cr3bpCenterManifoldLiftRequest, Cr3bpCenterManifoldMapRequest, Cr3bpCenterManifoldRequest,
        Cr3bpDynamicSystem, Cr3bpHeteroclinicConnectionsRequest, Cr3bpLibrationPointId,
        Cr3bpLibrationPointsRequest, Cr3bpManifoldRequest, Cr3bpOrbitFamilyRequest,
        Cr3bpOrbitFamilyTarget, Cr3bpService, Cr3bpStateGeometryRequest, Cr3bpZenith,
        NormalFormDegree, OrbitFamilySeedRequest, list_named_systems,
        service::{Cr3bpInitialConditionFamily, Cr3bpInitialConditionRequest},
    },
};
use numpy::PyReadonlyArray1;
use pyo3::{
    exceptions::{PyRuntimeError, PyValueError},
    prelude::*,
    types::PyModule,
};

use crate::{
    support::{
        py_arrays::{parse_fixed_array, parse_state_vector_6},
        py_errors::to_py_err,
    },
    types::{
        dynamics::{
            cr3bp::{HeteroclinicSectionConfig, ManifoldConfig, OrbitSeed, PyCr3bpSystemInput},
            cr3bp_results::{
                Cr3bpCenterManifoldMapResult, Cr3bpCenterManifoldResult, Cr3bpCoefficientTerm,
                Cr3bpInitialConditionResult, Cr3bpLibrationPoint, Cr3bpLibrationPointSet,
                Cr3bpLiftPointResult, Cr3bpManifoldResult, Cr3bpOrbitFamilyResult,
                Cr3bpStateGeometry, Cr3bpSystemInfo,
            },
            trajectory::Trajectory,
            transfer::PyTransferResult,
        },
        mission::spacecraft::PySpacecraftState,
        runtime::context::PyContext,
    },
};

#[pyfunction]
fn cr3bp_mu_for_system(system: PyCr3bpSystemInput) -> PyResult<f64> {
    Ok(system.to_core()?.mu.raw())
}

#[pyfunction]
fn cr3bp_system_info(system: PyCr3bpSystemInput) -> PyResult<Cr3bpSystemInfo> {
    let system = system.to_core()?;
    Ok(Cr3bpSystemInfo {
        key: system.key(),
        primary: system.primary.to_string(),
        secondary: system.secondary.to_string(),
        mu_primary: system.mu_primary.raw(),
        mu_secondary: system.mu_secondary.raw(),
        mu_total: system.mu_total(),
        mu: system.mu.raw(),
        distance_scale_km: system.distance_scale_km,
        time_scale_s: system.time_scale_s(),
        velocity_scale_km_s: system.velocity_scale_km_s(),
    })
}

#[pyfunction]
#[pyo3(signature = (system, state, ctx))]
fn cr3bp_state_geometry<'py>(
    py: Python<'py>,
    system: PyCr3bpSystemInput,
    state: PyReadonlyArray1<'py, f64>,
    ctx: &PyContext,
) -> PyResult<Cr3bpStateGeometry> {
    let system = system.to_core()?;
    let full = parse_state_vector_6("state", state)?;
    let request = Cr3bpStateGeometryRequest {
        system,
        state: full,
    };
    let geometry = py
        .detach(move || Cr3bpService::state_geometry(request, ctx.get()))
        .map_err(to_py_err)?;
    Ok(Cr3bpStateGeometry {
        x: geometry.x,
        y: geometry.y,
        z: geometry.z,
        r1: geometry.r1,
        r2: geometry.r2,
        mu: geometry.mu,
        primary_surface_radius: geometry.primary_surface_radius,
        secondary_surface_radius: geometry.secondary_surface_radius,
        inside_primary: geometry.inside_primary,
        inside_secondary: geometry.inside_secondary,
    })
}

#[pyfunction]
fn generate_cr3bp_libration_points(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
) -> PyResult<Cr3bpLibrationPointSet> {
    let system = system.to_core()?;
    let request = Cr3bpLibrationPointsRequest {
        system: system.clone(),
    };
    let result = py
        .detach(move || Cr3bpService::generate_libration_points(request))
        .map_err(to_py_err)?;
    let typed_points = result
        .points
        .into_iter()
        .map(|point| {
            let pos_km = point.position_rot_km(system.distance_scale_km);
            Cr3bpLibrationPoint {
                id: point.id.index(),
                index: point.id.index(),
                position_rot_km: pos_km.to_vec(),
                position_rot_nd: point.position_rot_nd.to_vec(),
                jacobi: Some(point.jacobi),
            }
        })
        .collect();
    Ok(Cr3bpLibrationPointSet {
        system: system.key(),
        primary: system.primary.to_string(),
        secondary: system.secondary.to_string(),
        mu: system.mu.raw(),
        points: typed_points,
    })
}

#[pyfunction]
#[pyo3(signature = (system, family, libration_point, amplitude_x=None, amplitude_y=None, amplitude_z=None, zenith="northern", target_jacobi=None, phi=0.0, psi=0.0))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn generate_cr3bp_initial_condition(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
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
    let system = system.to_core()?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let family = parse_initial_condition_family(family).map_err(to_py_err)?;
    let zenith = parse_zenith(zenith)?;
    let family_name = family.as_str().to_string();
    let request = Cr3bpInitialConditionRequest {
        system: system.clone(),
        family,
        libration_point,
        amplitude_x,
        amplitude_y,
        amplitude_z,
        zenith,
        target_jacobi,
        phi,
        psi,
    };
    let result = py
        .detach(move || Cr3bpService::generate_initial_condition(request))
        .map_err(to_py_err)?;
    Ok(Cr3bpInitialConditionResult {
        system: system.key(),
        family: family_name,
        libration_point: libration_point.index(),
        mu: system.mu.raw(),
        initial_state: PySpacecraftState::from_core(result.initial_state),
        period_nd: result.period_nd,
        jacobi: Some(result.jacobi),
    })
}

#[pyfunction]
#[pyo3(signature = (system, seed, ctx, target_axis="auto", target_parameter=None, step_size=0.01, max_members=30, propagation_steps=1000))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn generate_cr3bp_orbit_family(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
    seed: &OrbitSeed,
    ctx: &PyContext,
    target_axis: &str,
    target_parameter: Option<f64>,
    step_size: f64,
    max_members: usize,
    propagation_steps: usize,
) -> PyResult<Cr3bpOrbitFamilyResult> {
    let system = system.to_core()?;
    let seed_request = seed.to_seed_request(&system)?;
    let family = seed_request.family;
    let libration_point = seed_request.libration_point;
    let request = Cr3bpOrbitFamilyRequest {
        system: system.clone(),
        seed: seed_request,
        target: parse_orbit_family_target(target_axis)?,
        target_parameter,
        step_size,
        max_members,
        propagation_steps,
    };
    let result = py
        .detach(move || Cr3bpService::generate_orbit_family(request, ctx.get()))
        .map_err(to_py_err)?;
    let trajectories = result
        .members
        .iter()
        .map(|member| Trajectory::from_core(member.trajectory.clone()))
        .collect::<PyResult<Vec<_>>>()?;
    let member_convergence = result
        .continuation
        .points
        .iter()
        .map(|point| point.convergence().stable_tag().to_string())
        .collect::<Vec<_>>();
    if trajectories.len() != member_convergence.len() {
        return Err(PyRuntimeError::new_err(format!(
            "CR3BP orbit-family result has {} trajectories for {} accepted continuation points",
            trajectories.len(),
            member_convergence.len()
        )));
    }
    Ok(Cr3bpOrbitFamilyResult {
        system: system.key(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        accepted_count: result.continuation.accepted_count,
        rejected_count: result.continuation.rejected_count,
        success_rate: result.continuation.success_rate,
        iterations: result.continuation.iterations,
        termination: result.continuation.termination().stable_tag().to_string(),
        member_convergence,
        trajectories,
    })
}

/// Assemble a [`Cr3bpManifoldRequest`] from a resolved seed request and its
/// manifold configuration.
///
/// This is the single source of truth for the seed+config -> request mapping,
/// shared by the standalone manifold generator and both endpoints of the
/// heteroclinic-connection solver.
fn manifold_request(
    system: &Cr3bpDynamicSystem,
    seed_request: &OrbitFamilySeedRequest,
    config: &ManifoldConfig,
) -> PyResult<Cr3bpManifoldRequest> {
    Ok(Cr3bpManifoldRequest {
        system: system.clone(),
        family: seed_request.family,
        libration_point: seed_request.libration_point,
        amplitude_x: seed_request.amplitude_x,
        amplitude_z: seed_request.amplitude_z,
        zenith: seed_request.zenith,
        target_jacobi: seed_request.target_jacobi,
        stable: config.stable,
        direction: config.parse_direction()?,
        step: config.step,
        integration_fraction: config.integration_fraction,
        eigenvector_index: config.eigenvector_index,
        displacement: config.displacement,
        dt: config.dt,
        method: config.manifold_integrator()?,
        order: config.order,
        propagation_steps: config.propagation_steps,
    })
}

#[pyfunction]
#[pyo3(signature = (system, seed, config))]
fn generate_cr3bp_manifold(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
    seed: &OrbitSeed,
    config: &ManifoldConfig,
) -> PyResult<Cr3bpManifoldResult> {
    let system = system.to_core()?;
    let seed_request = seed.to_seed_request(&system)?;
    let family = seed_request.family;
    let libration_point = seed_request.libration_point;
    let direction = config.parse_direction()?;
    let stable = config.stable;
    let direction_str = direction.as_str().to_string();
    let request = manifold_request(&system, &seed_request, config)?;
    let result = py
        .detach(move || Cr3bpService::run_manifold(request))
        .map_err(to_py_err)?;
    let trajectories = result
        .trajectories
        .iter()
        .cloned()
        .map(Trajectory::from_core)
        .collect::<PyResult<Vec<_>>>()?;
    Ok(Cr3bpManifoldResult {
        system: system.key(),
        family: family.as_str().to_string(),
        libration_point: libration_point.index(),
        stable,
        direction: direction_str,
        integrator: result.integrator.as_str().to_string(),
        success_rate: result.success_rate,
        trajectories,
    })
}

#[pyfunction]
#[pyo3(signature = (system, libration_point, degree=6, energy=0.7, section_coord="q3"))]
fn generate_cr3bp_center_manifold(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
) -> PyResult<Cr3bpCenterManifoldResult> {
    let system = system.to_core()?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let normal_form_degree = NormalFormDegree::new(degree).map_err(to_py_err)?;
    let request = Cr3bpCenterManifoldRequest {
        system: system.clone(),
        libration_point,
        degree: normal_form_degree,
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
        system: system.key(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord.section_label().to_string(),
        seed_state: PySpacecraftState::from_core(result.seed_state),
        coefficients,
    })
}

#[pyfunction]
#[pyo3(signature = (system, libration_point, degree=6, energy=0.7, section_coord="q3", seeding_strategy=None, n_seeds=None, iterations=None))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn generate_cr3bp_center_manifold_map(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
    seeding_strategy: Option<&str>,
    n_seeds: Option<usize>,
    iterations: Option<usize>,
) -> PyResult<Cr3bpCenterManifoldMapResult> {
    let system = system.to_core()?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let normal_form_degree = NormalFormDegree::new(degree).map_err(to_py_err)?;
    let request = Cr3bpCenterManifoldMapRequest {
        system: system.clone(),
        libration_point,
        degree: normal_form_degree,
        energy,
        section_coord,
        seeding_strategy: seeding_strategy
            .map(|value| parse_seeding_strategy(value, section_coord))
            .transpose()?,
        n_seeds,
        iterations,
    };
    let result = py
        .detach(move || Cr3bpService::generate_center_manifold_map(request))
        .map_err(to_py_err)?;
    let coefficients = coefficients_to_rows(
        result.prepared.runtime.energy_polynomial(),
        result.prepared.runtime.tables(),
    );
    let labels = result.map.labels.to_vec();
    let points = result
        .map
        .points
        .iter()
        .map(|point| point.plane_point.to_vec())
        .collect::<Vec<_>>();
    Ok(Cr3bpCenterManifoldMapResult {
        system: system.key(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord.section_label().to_string(),
        labels,
        points,
        coefficients,
    })
}

#[pyfunction]
fn lift_cr3bp_center_manifold_map_point<'py>(
    py: Python<'py>,
    system: PyCr3bpSystemInput,
    libration_point: usize,
    degree: usize,
    energy: f64,
    section_coord: &str,
    point: PyReadonlyArray1<'py, f64>,
) -> PyResult<Cr3bpLiftPointResult> {
    let system = system.to_core()?;
    let libration_point = Cr3bpLibrationPointId::parse(libration_point).map_err(to_py_err)?;
    let section_coord = parse_section_coord(section_coord)?;
    let plane_point: [f64; 2] = parse_fixed_array("point", point)?;
    let normal_form_degree = NormalFormDegree::new(degree).map_err(to_py_err)?;
    let request = Cr3bpCenterManifoldLiftRequest {
        system: system.clone(),
        libration_point,
        degree: normal_form_degree,
        energy,
        section_coord,
        point: plane_point,
    };
    let result = py
        .detach(move || Cr3bpService::lift_center_manifold_point(request))
        .map_err(to_py_err)?;
    Ok(Cr3bpLiftPointResult {
        system: system.key(),
        libration_point: libration_point.index(),
        degree,
        energy,
        section_coord: section_coord.section_label().to_string(),
        point: vec![plane_point[0], plane_point[1]],
        seed_state: PySpacecraftState::from_core(result.seed_state),
    })
}

#[pyfunction]
#[pyo3(signature = (system, source_seed, target_seed, source_config, target_config, section, ctx))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn generate_cr3bp_heteroclinic_connections(
    py: Python<'_>,
    system: PyCr3bpSystemInput,
    source_seed: &OrbitSeed,
    target_seed: &OrbitSeed,
    source_config: &ManifoldConfig,
    target_config: &ManifoldConfig,
    section: &HeteroclinicSectionConfig,
    ctx: &PyContext,
) -> PyResult<PyTransferResult> {
    let system = system.to_core()?;
    let source_seed_request = source_seed.to_seed_request(&system)?;
    let target_seed_request = target_seed.to_seed_request(&system)?;

    // Extract all data from borrowed Python types before releasing the GIL
    let source_request = manifold_request(&system, &source_seed_request, source_config)?;
    let target_request = manifold_request(&system, &target_seed_request, target_config)?;

    let section_component = section.section_component;
    let projection = section.projection;
    let section_offset = section.section_offset.unwrap_or(1.0 - system.mu.raw());
    let section_direction = section.section_direction;
    let delta_v_tol = section.delta_v_tol;
    let ballistic_tol = section.ballistic_tol;
    let eps2d = section.eps2d;
    let projection_labels = section.projection_labels.clone();

    let request = Cr3bpHeteroclinicConnectionsRequest {
        source: source_request,
        target: target_request,
        section_component,
        projection,
        section_offset,
        section_direction,
        projection_labels,
        delta_v_tol,
        ballistic_tol,
        eps2d,
    };
    let result = py
        .detach(move || Cr3bpService::generate_heteroclinic_connections(request, ctx.get()))
        .map_err(to_py_err)?;
    Ok(PyTransferResult::from_core(result))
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

fn parse_initial_condition_family(
    value: &str,
) -> native_core::runtime::errors::LeibnizResult<Cr3bpInitialConditionFamily> {
    if value.trim().eq_ignore_ascii_case("lissajous") {
        return Ok(Cr3bpInitialConditionFamily::Lissajous);
    }
    Ok(Cr3bpInitialConditionFamily::Periodic(
        native_core::dynamics::cr3bp::Cr3bpPeriodicOrbitFamily::parse(value)?,
    ))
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
            axis: section_coord.plane_axis(0),
        }),
        "level_sets" => Ok(CenterManifoldSeedingStrategy::LevelSets),
        "radial" => Ok(CenterManifoldSeedingStrategy::Radial),
        "random" => Ok(CenterManifoldSeedingStrategy::Random { seed: None }),
        _ => Err(PyValueError::new_err(
            "seeding_strategy must be one of axis_aligned, single_axis, level_sets, radial, random",
        )),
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
    poly: &native_core::math::polynomial::Poly,
    tables: &native_core::math::polynomial::IndexTables,
) -> Vec<Cr3bpCoefficientTerm> {
    let mut rows = Vec::new();
    for (degree, coeffs) in poly.iter().enumerate() {
        for (idx, coeff) in coeffs.iter().enumerate() {
            if coeff.re.abs() <= 1.0e-12 && coeff.im.abs() <= 1.0e-12 {
                continue;
            }
            let exps = native_core::math::polynomial::base::decode_multiindex(
                tables.clmo[degree][idx],
                degree,
            );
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

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let _ = list_named_systems();
    m.add_function(wrap_pyfunction!(cr3bp_mu_for_system, m)?)?;
    m.add_function(wrap_pyfunction!(cr3bp_system_info, m)?)?;
    m.add_function(wrap_pyfunction!(cr3bp_state_geometry, m)?)?;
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
        dynamics::{
            cr3bp::{
                Cr3bpCenterManifoldMapRequest as CoreCenterManifoldMapRequest, Cr3bpDynamicSystem,
                Cr3bpLibrationPointId, Cr3bpOrbitFamilyRequest as CoreOrbitFamilyRequest,
                Cr3bpOrbitFamilyTarget as CoreOrbitFamilyTarget, Cr3bpPeriodicOrbitFamily,
                Cr3bpService, Cr3bpZenith, named_system,
                service::{Cr3bpInitialConditionFamily, Cr3bpInitialConditionRequest},
            },
            dynamics::context::{Cr3bpScaling, StateLayout, UnitSystem},
        },
        environment::{
            bodies::global_body_registry, coordinates::cr3bp::rotating_to_inertial,
            frames::FrameOrigin, spice::SpiceBackend,
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            units::GravitationalParameterKm3S2,
        },
    };
    use numpy::PyArrayMethods;

    use super::*;

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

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
        PyContext::from_context(Context::new(spice, bodies))
    }

    #[test]
    fn register_omits_legacy_cr3bp_converter_export() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_cr3bp_exports").unwrap();
            register(&module.as_borrowed()).unwrap();
            let legacy_export = ["convert", "cr3bp", "output"].join("_");
            assert!(
                module.getattr(&legacy_export).is_err(),
                "legacy converter export should be removed from the public CR3BP module"
            );
        });
    }

    #[test]
    fn generate_cr3bp_libration_points_uses_service_boundary_and_releases_gil() {
        let source = include_str!("cr3bp.rs");
        let start = source
            .find("fn generate_cr3bp_libration_points")
            .expect("generate_cr3bp_libration_points should exist");
        let end = source[start..]
            .find("fn generate_cr3bp_initial_condition")
            .map(|offset| start + offset)
            .expect("generate_cr3bp_initial_condition should delimit libration-point binding");
        let body = &source[start..end];

        assert!(
            body.contains("Cr3bpService::generate_libration_points"),
            "libration-point binding should execute through the canonical CR3BP service boundary"
        );
        assert!(
            body.contains(".detach("),
            "libration-point binding must release the GIL before native execution"
        );
        assert!(
            !body.contains("libration_points(system.mu)"),
            "bindings must not expose the deep libration-point helper as the public CR3BP path"
        );
    }

    #[test]
    fn generate_cr3bp_initial_condition_releases_gil_before_service_execution() {
        let source = include_str!("cr3bp.rs");
        let start = source
            .find("fn generate_cr3bp_initial_condition")
            .expect("generate_cr3bp_initial_condition should exist");
        let end = source[start..]
            .find("fn generate_cr3bp_orbit_family")
            .map(|offset| start + offset)
            .expect("generate_cr3bp_orbit_family should delimit initial-condition binding");
        let body = &source[start..end];

        assert!(
            body.contains("Cr3bpService::generate_initial_condition"),
            "initial-condition binding should dispatch through the canonical CR3BP service"
        );
        assert!(
            body.contains(".detach("),
            "initial-condition binding must release the GIL before native execution"
        );
    }

    #[test]
    fn generate_cr3bp_initial_condition_matches_core_service() {
        Python::initialize();
        Python::attach(|py| {
            let binding_result = generate_cr3bp_initial_condition(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                "halo",
                1,
                None,
                None,
                Some(0.01),
                "northern",
                None,
                0.0,
                0.0,
            )
            .expect("binding initial-condition call should succeed");

            let system = Cr3bpDynamicSystem::from_static(
                &named_system("earth_moon").expect("earth_moon should resolve"),
            )
            .expect("registered CR3BP system should validate");
            let core_result =
                Cr3bpService::generate_initial_condition(Cr3bpInitialConditionRequest {
                    system: system.clone(),
                    family: Cr3bpInitialConditionFamily::Periodic(Cr3bpPeriodicOrbitFamily::Halo),
                    libration_point: Cr3bpLibrationPointId::L1,
                    amplitude_x: None,
                    amplitude_y: None,
                    amplitude_z: Some(0.01),
                    zenith: Cr3bpZenith::Northern,
                    target_jacobi: None,
                    phi: 0.0,
                    psi: 0.0,
                })
                .expect("core initial-condition service should succeed");

            assert_eq!(binding_result.family, "halo");
            assert_eq!(binding_result.libration_point, 1);
            assert_eq!(
                binding_result.initial_state.state_vector(),
                core_result.initial_state.to_state_vector()
            );
            assert_eq!(
                binding_result.initial_state.state_layout_id(),
                "translational6"
            );
            assert_eq!(
                binding_result.initial_state.frame_semantics_id(),
                "rotating_nondimensional"
            );
            assert_eq!(binding_result.initial_state.time_tag_id(), "nondimensional");
            assert_eq!(binding_result.initial_state.epoch_value(), 0.0);
            assert_eq!(
                binding_result.initial_state.frame_name(),
                system.frame_name()
            );
            assert_eq!(binding_result.period_nd, core_result.period_nd);
            assert_eq!(binding_result.jacobi, Some(core_result.jacobi));
        });
    }

    #[test]
    fn generate_cr3bp_initial_condition_accepts_typed_dynamic_system_input() {
        Python::initialize();
        Python::attach(|py| {
            let system = crate::types::dynamics::cr3bp::PyCr3bpSystem {
                inner: Cr3bpDynamicSystem::new(
                    "mars".into(),
                    "phobos".into(),
                    grav(42828.375816),
                    grav(0.0007112),
                    9376.0,
                )
                .expect("dynamic system should build"),
            };

            let result = generate_cr3bp_initial_condition(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Typed(system),
                "halo",
                1,
                None,
                None,
                Some(0.01),
                "northern",
                None,
                0.0,
                0.0,
            )
            .expect("binding initial-condition call should accept typed dynamic systems");

            assert_eq!(result.system, "mars_phobos");
            assert_eq!(result.initial_state.state_layout_id(), "translational6");
            assert_eq!(
                result.initial_state.frame_semantics_id(),
                "rotating_nondimensional"
            );
            assert_eq!(result.initial_state.time_tag_id(), "nondimensional");
            assert_eq!(result.initial_state.epoch_value(), 0.0);
            assert_eq!(result.initial_state.frame_name(), "MARS_PHOBOS_ROT");
            assert!(
                result
                    .initial_state
                    .state_vector()
                    .iter()
                    .all(|value| value.is_finite())
            );
            assert_eq!(result.mu, 0.0007112 / (42828.375816 + 0.0007112));
        });
    }

    #[test]
    fn generate_cr3bp_orbit_family_matches_core_service() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let seed = OrbitSeed {
                family: crate::types::dynamics::cr3bp::OrbitFamily::Lyapunov,
                libration_point: 1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: crate::types::dynamics::cr3bp::Zenith::Northern,
                target_jacobi: None,
            };

            let binding_result = generate_cr3bp_orbit_family(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                &seed,
                &ctx,
                "auto",
                None,
                0.02,
                2,
                32,
            )
            .expect("binding orbit-family call should succeed");

            let system = Cr3bpDynamicSystem::from_static(
                &named_system("earth_moon").expect("earth_moon should resolve"),
            )
            .expect("registered CR3BP system should validate");
            let core_result = Cr3bpService::generate_orbit_family(
                CoreOrbitFamilyRequest {
                    system: system.clone(),
                    seed: seed
                        .to_seed_request(&system)
                        .expect("seed should convert to core request"),
                    target: CoreOrbitFamilyTarget::Auto,
                    target_parameter: None,
                    step_size: 0.02,
                    max_members: 2,
                    propagation_steps: 32,
                },
                ctx.get(),
            )
            .expect("core orbit-family service should succeed");

            assert_eq!(
                binding_result.accepted_count,
                core_result.continuation.accepted_count
            );
            assert_eq!(
                binding_result.termination,
                core_result.continuation.termination().stable_tag()
            );
            assert_eq!(
                binding_result.member_convergence,
                core_result
                    .continuation
                    .points
                    .iter()
                    .map(|point| point.convergence().stable_tag().to_string())
                    .collect::<Vec<_>>()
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
                family: crate::types::dynamics::cr3bp::OrbitFamily::Lyapunov,
                libration_point: 1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: crate::types::dynamics::cr3bp::Zenith::Northern,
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
                propagation_steps: 1_000,
            };

            let binding_result = generate_cr3bp_manifold(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                &seed,
                &config,
            )
            .expect("binding manifold call should succeed");
            let system = Cr3bpDynamicSystem::from_static(
                &named_system("earth_moon").expect("earth_moon should resolve"),
            )
            .expect("registered CR3BP system should validate");
            let trajectory = &binding_result.trajectories[0].inner;

            assert_eq!(trajectory.units(), UnitSystem::Nondimensional);
            assert_eq!(
                trajectory.metadata().state_layout,
                StateLayout::Translational6
            );
            assert!(trajectory.frame().is_synodic());
            assert_eq!(binding_result.integrator, "dop853");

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
    fn generate_cr3bp_orbit_family_to_dict_serializes_embedded_trajectories() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let seed = OrbitSeed {
                family: crate::types::dynamics::cr3bp::OrbitFamily::Lyapunov,
                libration_point: 1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: crate::types::dynamics::cr3bp::Zenith::Northern,
                target_jacobi: None,
            };

            let binding_result = generate_cr3bp_orbit_family(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                &seed,
                &ctx,
                "auto",
                None,
                0.02,
                2,
                32,
            )
            .expect("binding orbit-family call should succeed");

            let payload = Py::new(py, binding_result)
                .expect("orbit-family result should allocate")
                .bind(py)
                .call_method0("to_dict")
                .expect("orbit-family result should serialize");
            let trajectories = payload
                .get_item("trajectories")
                .expect("serialized result should include trajectories")
                .cast_into::<pyo3::types::PyList>()
                .expect("trajectories should serialize as a Python list");
            let termination = payload
                .get_item("termination")
                .expect("serialized result should include termination")
                .extract::<String>()
                .expect("termination should be a stable string tag");
            let member_convergence = payload
                .get_item("member_convergence")
                .expect("serialized result should include member convergence")
                .extract::<Vec<String>>()
                .expect("member convergence should be aligned string tags");
            let first = trajectories
                .get_item(0)
                .expect("serialized trajectories should be non-empty");

            assert!(
                first.get_item("times").is_ok(),
                "embedded trajectories should serialize to canonical payload dicts"
            );
            assert!(matches!(
                termination.as_str(),
                "target_reached" | "member_budget_exhausted" | "corrector_failure"
            ));
            assert_eq!(member_convergence.len(), trajectories.len());
            assert!(
                member_convergence
                    .iter()
                    .all(|convergence| convergence == "corrector_converged")
            );
        });
    }

    #[test]
    fn generate_cr3bp_manifold_to_dict_serializes_embedded_trajectories() {
        Python::initialize();
        Python::attach(|py| {
            let seed = OrbitSeed {
                family: crate::types::dynamics::cr3bp::OrbitFamily::Lyapunov,
                libration_point: 1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: crate::types::dynamics::cr3bp::Zenith::Northern,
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
                propagation_steps: 1_000,
            };

            let binding_result = generate_cr3bp_manifold(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                &seed,
                &config,
            )
            .expect("binding manifold call should succeed");

            let payload = Py::new(py, binding_result)
                .expect("manifold result should allocate")
                .bind(py)
                .call_method0("to_dict")
                .expect("manifold result should serialize");
            let trajectories = payload
                .get_item("trajectories")
                .expect("serialized result should include trajectories")
                .cast_into::<pyo3::types::PyList>()
                .expect("trajectories should serialize as a Python list");
            let integrator = payload
                .get_item("integrator")
                .expect("serialized result should include exact integrator provenance")
                .extract::<String>()
                .expect("integrator provenance should be a stable string");
            let first = trajectories
                .get_item(0)
                .expect("serialized trajectories should be non-empty");

            assert!(
                first.get_item("times").is_ok(),
                "embedded trajectories should serialize to canonical payload dicts"
            );
            assert_eq!(integrator, "dop853");
        });
    }

    #[test]
    fn generate_cr3bp_center_manifold_map_matches_core_service_with_core_default_seeding() {
        Python::initialize();
        Python::attach(|py| {
            let binding_result = generate_cr3bp_center_manifold_map(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                1,
                4,
                0.7,
                "q3",
                None,
                Some(6),
                Some(2),
            )
            .expect("binding center-manifold map call should succeed");

            let core_result =
                Cr3bpService::generate_center_manifold_map(CoreCenterManifoldMapRequest {
                    system: Cr3bpDynamicSystem::from_static(
                        &named_system("earth_moon").expect("earth_moon should resolve"),
                    )
                    .expect("registered CR3BP system should validate"),
                    libration_point: Cr3bpLibrationPointId::L1,
                    degree: NormalFormDegree::new(4).unwrap(),
                    energy: 0.7,
                    section_coord: CenterSectionCoord::Q3,
                    seeding_strategy: None,
                    n_seeds: Some(6),
                    iterations: Some(2),
                })
                .expect("core center-manifold service should succeed");

            let expected_points = core_result
                .map
                .points
                .iter()
                .map(|point| point.plane_point.to_vec())
                .collect::<Vec<_>>();

            assert_eq!(binding_result.labels, core_result.map.labels.to_vec());
            assert_eq!(binding_result.points, expected_points);
        });
    }

    #[test]
    fn generate_cr3bp_center_manifold_returns_typed_seed_state_surface() {
        Python::initialize();
        Python::attach(|py| {
            let binding_result = generate_cr3bp_center_manifold(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                1,
                4,
                0.7,
                "q3",
            )
            .expect("binding center-manifold call should succeed");

            assert_eq!(
                binding_result.seed_state.state_layout_id(),
                "translational6"
            );
            assert_eq!(
                binding_result.seed_state.frame_semantics_id(),
                "rotating_nondimensional"
            );
            assert_eq!(binding_result.seed_state.time_tag_id(), "nondimensional");
            assert_eq!(binding_result.seed_state.epoch_value(), 0.0);
            assert_eq!(binding_result.seed_state.frame_name(), "EARTH_MOON_ROT");
            assert!(
                binding_result
                    .seed_state
                    .state_vector()
                    .iter()
                    .all(|value| value.is_finite())
            );
        });
    }

    #[test]
    fn cr3bp_state_geometry_matches_core_service_boundary() {
        Python::initialize();
        Python::attach(|py| {
            let ctx = test_context();
            let system =
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into());
            let state = vec![1.0, 0.0, 0.0, 0.0, 0.1, 0.0];
            let state_array = numpy::PyArray1::from_vec(py, state.clone());

            let binding_result =
                cr3bp_state_geometry(py, system.clone(), state_array.readonly(), &ctx)
                    .expect("binding state-geometry call should succeed");

            let core_result = Cr3bpService::state_geometry(
                native_core::dynamics::cr3bp::Cr3bpStateGeometryRequest {
                    system: system.to_core().expect("system should resolve"),
                    state: state
                        .try_into()
                        .expect("geometry test state should stay 6D"),
                },
                ctx.get(),
            )
            .expect("core state-geometry service should succeed");

            assert_eq!(binding_result.x, core_result.x);
            assert_eq!(binding_result.y, core_result.y);
            assert_eq!(binding_result.z, core_result.z);
            assert_eq!(binding_result.r1, core_result.r1);
            assert_eq!(binding_result.r2, core_result.r2);
            assert_eq!(binding_result.mu, core_result.mu);
            assert_eq!(
                binding_result.primary_surface_radius,
                core_result.primary_surface_radius
            );
            assert_eq!(
                binding_result.secondary_surface_radius,
                core_result.secondary_surface_radius
            );
            assert_eq!(binding_result.inside_primary, core_result.inside_primary);
            assert_eq!(
                binding_result.inside_secondary,
                core_result.inside_secondary
            );
        });
    }

    #[test]
    fn cr3bp_state_geometry_accepts_exact_position_cardinality() {
        Python::initialize();
        Python::attach(|py| {
            let state = numpy::PyArray1::from_vec(py, vec![1.0, 0.1, -0.2]);
            let result = cr3bp_state_geometry(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                state.readonly(),
                &test_context(),
            )
            .expect("an exact three-component position should be accepted");

            assert_eq!([result.x, result.y, result.z], [1.0, 0.1, -0.2]);
        });
    }

    #[test]
    fn cr3bp_state_geometry_rejects_ambiguous_or_overlong_cardinality() {
        Python::initialize();
        Python::attach(|py| {
            for length in [4, 5, 7] {
                let state = numpy::PyArray1::from_vec(py, vec![0.0; length]);
                let Err(error) = cr3bp_state_geometry(
                    py,
                    crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                    state.readonly(),
                    &test_context(),
                ) else {
                    panic!("only exact position or state cardinality should be accepted");
                };

                assert!(
                    error
                        .to_string()
                        .contains("exactly 3 position components or exactly 6"),
                    "unexpected error for length {length}: {error}"
                );
            }
        });
    }

    #[test]
    fn lift_cr3bp_center_manifold_map_point_returns_typed_seed_state_surface() {
        Python::initialize();
        Python::attach(|py| {
            let map_result = generate_cr3bp_center_manifold_map(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                1,
                4,
                0.7,
                "q3",
                Some("axis_aligned"),
                Some(6),
                Some(2),
            )
            .expect("binding center-manifold map call should succeed");
            let plane_point = map_result
                .points
                .first()
                .expect("center-manifold map should return at least one point")
                .clone();
            let point = numpy::PyArray1::from_vec(py, plane_point);

            let lifted = lift_cr3bp_center_manifold_map_point(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                1,
                4,
                0.7,
                "q3",
                point.readonly(),
            )
            .expect("binding lift-point call should succeed");

            assert_eq!(lifted.seed_state.state_layout_id(), "translational6");
            assert_eq!(
                lifted.seed_state.frame_semantics_id(),
                "rotating_nondimensional"
            );
            assert_eq!(lifted.seed_state.time_tag_id(), "nondimensional");
            assert_eq!(lifted.seed_state.epoch_value(), 0.0);
            assert_eq!(lifted.seed_state.frame_name(), "EARTH_MOON_ROT");
            assert!(
                lifted
                    .seed_state
                    .state_vector()
                    .iter()
                    .all(|value| value.is_finite())
            );
        });
    }

    #[test]
    fn lift_cr3bp_center_manifold_map_point_rejects_overlong_point() {
        Python::initialize();
        Python::attach(|py| {
            let point = numpy::PyArray1::from_vec(py, vec![0.1, 0.2, 0.3]);
            let Err(error) = lift_cr3bp_center_manifold_map_point(
                py,
                crate::types::dynamics::cr3bp::PyCr3bpSystemInput::Named("earth_moon".into()),
                1,
                4,
                0.7,
                "q3",
                point.readonly(),
            ) else {
                panic!("a center-manifold map point must be exactly two-dimensional");
            };

            assert!(
                error.to_string().contains("exactly 2 components"),
                "unexpected error: {error}"
            );
        });
    }
}
