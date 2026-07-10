use super::{
    Cr3bpDynamicSystem, Cr3bpEquilibriumPoint, Cr3bpLibrationPointId, Cr3bpManifoldRequest,
    Cr3bpManifoldResult, Cr3bpPeriodicOrbitFamily, Cr3bpZenith, NormalFormDegree,
    OrbitFamilySeedRequest, PreparedCr3bpCenterManifold, budget::Cr3bpWorkBudget, equilibria,
    families, manifolds, normal_form::prepare_center_manifold_runtime,
};
use crate::{
    dynamics::{
        center_manifold::{
            request::CenterManifoldMapRequest as PreparedCenterManifoldMapRequest,
            service::CenterManifoldService,
            types::{
                CenterEnergySolveOptions, CenterManifoldMapResult as CoreCenterManifoldMapResult,
                CenterManifoldMapSpec, CenterManifoldSeedingStrategy, CenterSectionCoord,
                DEFAULT_CENTER_MANIFOLD_MAP_ITERATIONS, DEFAULT_CENTER_MANIFOLD_SEEDS,
            },
        },
        events::{CrossingDirection, StateProjection2, SurfaceEvent},
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            PropagationRequest, PropagationService,
        },
        trajectory::Trajectory,
        transfers::{
            ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions,
            ManifoldConnectionsSectionSpec, ManifoldConnectionsSpec, TransferResult,
            TransferService, TransferSpec,
        },
    },
    environment::{
        bodies::BodyRegistryKey,
        coordinates::cr3bp::{primary_distance, secondary_distance},
    },
    mission::{
        scenario::{DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::Validatable,
    },
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpOrbitFamilyTarget {
    Auto,
    X,
    Y,
    Z,
    Jacobi,
}

#[derive(Debug, Clone, Copy)]
pub enum Cr3bpInitialConditionFamily {
    Lissajous,
    Periodic(Cr3bpPeriodicOrbitFamily),
}

impl Cr3bpInitialConditionFamily {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Lissajous => "lissajous",
            Self::Periodic(family) => family.as_str(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Cr3bpLibrationPointsRequest {
    pub system: Cr3bpDynamicSystem,
}

#[derive(Debug, Clone)]
pub struct Cr3bpLibrationPointsResult {
    pub points: Vec<Cr3bpEquilibriumPoint>,
}

#[derive(Debug, Clone)]
pub struct Cr3bpInitialConditionRequest {
    pub system: Cr3bpDynamicSystem,
    pub family: Cr3bpInitialConditionFamily,
    pub libration_point: Cr3bpLibrationPointId,
    pub amplitude_x: Option<f64>,
    pub amplitude_y: Option<f64>,
    pub amplitude_z: Option<f64>,
    pub zenith: Cr3bpZenith,
    pub target_jacobi: Option<f64>,
    pub phi: f64,
    pub psi: f64,
}

#[derive(Debug, Clone)]
pub struct Cr3bpInitialConditionResult {
    pub initial_state: SpacecraftState,
    pub period_nd: Option<f64>,
    pub jacobi: f64,
}

#[derive(Debug, Clone)]
pub struct Cr3bpOrbitFamilyRequest {
    pub system: Cr3bpDynamicSystem,
    pub seed: OrbitFamilySeedRequest,
    pub target: Cr3bpOrbitFamilyTarget,
    pub target_parameter: Option<f64>,
    pub step_size: f64,
    pub max_members: usize,
    pub propagation_steps: usize,
}

#[derive(Debug, Clone)]
pub struct Cr3bpOrbitFamilyMember {
    pub id: String,
    pub trajectory: Trajectory,
    pub period_nd: f64,
    pub jacobi: f64,
}

#[derive(Debug, Clone)]
pub struct Cr3bpOrbitFamilyResult {
    pub continuation: crate::dynamics::continuation::ContinuationResult,
    pub members: Vec<Cr3bpOrbitFamilyMember>,
}

#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldRequest {
    pub system: Cr3bpDynamicSystem,
    pub libration_point: Cr3bpLibrationPointId,
    pub degree: NormalFormDegree,
    pub energy: f64,
    pub section_coord: CenterSectionCoord,
}

#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldResult {
    pub prepared: PreparedCr3bpCenterManifold,
    pub seed_state: SpacecraftState,
}

#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldMapRequest {
    pub system: Cr3bpDynamicSystem,
    pub libration_point: Cr3bpLibrationPointId,
    pub degree: NormalFormDegree,
    pub energy: f64,
    pub section_coord: CenterSectionCoord,
    pub seeding_strategy: Option<CenterManifoldSeedingStrategy>,
    pub n_seeds: Option<usize>,
    pub iterations: Option<usize>,
}

#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldMapResult {
    pub prepared: PreparedCr3bpCenterManifold,
    pub map: CoreCenterManifoldMapResult,
}

#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldLiftRequest {
    pub system: Cr3bpDynamicSystem,
    pub libration_point: Cr3bpLibrationPointId,
    pub degree: NormalFormDegree,
    pub energy: f64,
    pub section_coord: CenterSectionCoord,
    pub point: [f64; 2],
}

#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldLiftResult {
    pub seed_state: SpacecraftState,
}

#[derive(Debug, Clone)]
pub struct Cr3bpStateGeometryRequest {
    pub system: Cr3bpDynamicSystem,
    pub state: [f64; 6],
}

#[derive(Debug, Clone, Copy)]
pub struct Cr3bpStateGeometryResult {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub r1: f64,
    pub r2: f64,
    pub mu: f64,
    pub primary_surface_radius: Option<f64>,
    pub secondary_surface_radius: Option<f64>,
    pub inside_primary: Option<bool>,
    pub inside_secondary: Option<bool>,
}

#[derive(Debug, Clone)]
pub struct Cr3bpHeteroclinicConnectionsRequest {
    pub source: Cr3bpManifoldRequest,
    pub target: Cr3bpManifoldRequest,
    pub section_component: usize,
    pub projection: StateProjection2,
    pub section_offset: f64,
    pub section_direction: CrossingDirection,
    pub projection_labels: (String, String),
    pub delta_v_tol: f64,
    pub ballistic_tol: f64,
    pub eps2d: f64,
}

pub struct Cr3bpService;

impl Cr3bpService {
    pub fn generate_libration_points(
        request: Cr3bpLibrationPointsRequest,
    ) -> LeibnizResult<Cr3bpLibrationPointsResult> {
        Ok(Cr3bpLibrationPointsResult {
            points: equilibria::libration_points(request.system.mu.raw())?,
        })
    }

    pub fn generate_initial_condition(
        request: Cr3bpInitialConditionRequest,
    ) -> LeibnizResult<Cr3bpInitialConditionResult> {
        match request.family {
            Cr3bpInitialConditionFamily::Lissajous => {
                if request.target_jacobi.is_some() {
                    return Err(LeibnizError::validation(
                        "target_jacobi is not supported for lissajous seeds",
                    ));
                }
                let state = families::lissajous_seed(
                    request.system.mu.raw(),
                    request.libration_point,
                    request.amplitude_y.ok_or_else(|| {
                        LeibnizError::validation("lissajous seeds require amplitude_y")
                    })?,
                    request.amplitude_z.ok_or_else(|| {
                        LeibnizError::validation("lissajous seeds require amplitude_z")
                    })?,
                    request.phi,
                    request.psi,
                )?;
                Ok(Cr3bpInitialConditionResult {
                    initial_state: cr3bp_point_state(&request.system, state)?,
                    period_nd: None,
                    jacobi: crate::environment::coordinates::cr3bp::energy_to_jacobi(
                        crate::environment::coordinates::cr3bp::crtbp_energy(
                            &state,
                            request.system.mu.raw(),
                        ),
                    ),
                })
            }
            Cr3bpInitialConditionFamily::Periodic(family) => {
                let corrected = families::corrected_initial_condition(OrbitFamilySeedRequest {
                    mu: request.system.mu.raw(),
                    family,
                    libration_point: request.libration_point,
                    amplitude_x: request.amplitude_x,
                    amplitude_y: None,
                    amplitude_z: request.amplitude_z,
                    zenith: request.zenith,
                    target_jacobi: request.target_jacobi,
                })?;
                Ok(Cr3bpInitialConditionResult {
                    initial_state: cr3bp_point_state(&request.system, corrected.initial_state)?,
                    period_nd: Some(corrected.period_nd),
                    jacobi: corrected.jacobi,
                })
            }
        }
    }

    pub fn generate_orbit_family(
        request: Cr3bpOrbitFamilyRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<Cr3bpOrbitFamilyResult> {
        const MAX_RETRIES_PER_STEP: usize = 20;
        let budget = Cr3bpWorkBudget::default();
        budget.validate_continuation_step(request.step_size)?;
        budget.preflight_orbit_family_operation(
            request.max_members,
            request.propagation_steps,
            MAX_RETRIES_PER_STEP,
            crate::dynamics::correctors::types::ConvergenceOptions::default().max_attempts,
        )?;

        let corrected = families::corrected_initial_condition(request.seed)?;
        let selector = continuation_selector(request.seed.family, request.target)?;
        let target_bounds = continuation_target_bounds(
            request.seed.family,
            request.target,
            corrected.initial_state,
            corrected.jacobi,
            request.target_parameter,
            request.step_size,
        )?;
        let initial_seed = families::initial_seed(request.seed)?;
        let mut spec = crate::dynamics::continuation::Cr3bpPeriodicOrbitContinuationSpec::natural(
            families::correction_spec(request.seed, initial_seed)?,
            selector,
            target_bounds,
            request.step_size,
        );
        spec.max_members = request.max_members;
        spec.max_retries_per_step = MAX_RETRIES_PER_STEP;
        let continuation_request = crate::dynamics::continuation::ContinuationRequest::from_spec(
            crate::dynamics::continuation::ContinuationSpec::Cr3bpPeriodicOrbit(spec),
        )?;
        let validated = Validatable::validate(continuation_request)?;
        let continuation = crate::dynamics::continuation::ContinuationService::run(validated)?;
        let system = request.system.clone();
        let propagation_steps = request.propagation_steps;
        let mut members = Vec::with_capacity(continuation.points.len());
        for (idx, point) in continuation.points.iter().enumerate() {
            members.push(Cr3bpOrbitFamilyMember {
                id: format!("F{}", idx + 1),
                trajectory: propagate_orbit_member(
                    system.clone(),
                    &point.corrected_state,
                    point.full_period,
                    propagation_steps,
                    ctx.clone(),
                )?,
                period_nd: point.full_period,
                jacobi: point
                    .corrected_state
                    .as_slice()
                    .try_into()
                    .map(|state: &[f64; 6]| {
                        crate::environment::coordinates::cr3bp::energy_to_jacobi(
                            crate::environment::coordinates::cr3bp::crtbp_energy(
                                state,
                                system.mu.raw(),
                            ),
                        )
                    })
                    .unwrap_or(corrected.jacobi),
            });
        }

        Ok(Cr3bpOrbitFamilyResult {
            continuation,
            members,
        })
    }

    pub fn run_manifold(request: Cr3bpManifoldRequest) -> LeibnizResult<Cr3bpManifoldResult> {
        manifolds::generate_manifold(request)
    }

    pub fn generate_center_manifold(
        request: Cr3bpCenterManifoldRequest,
    ) -> LeibnizResult<Cr3bpCenterManifoldResult> {
        let prepared = prepare_center_manifold_runtime(
            request.system.mu.raw(),
            request.libration_point,
            request.degree,
        )?;
        let solve_opts = CenterEnergySolveOptions::default();
        let origin = [0.0, 0.0];
        let reduced = crate::dynamics::center_manifold::map::lift_plane_to_center_manifold(
            &crate::dynamics::center_manifold::map::LiftContext {
                plane: &origin,
                section_coord: request.section_coord,
                h0: request.energy,
                poly_h: prepared.runtime.energy_polynomial(),
                tables: prepared.runtime.tables(),
                initial_guess: solve_opts.initial_guess,
                expand_factor: solve_opts.expand_factor,
                max_expand: solve_opts.max_expand,
                symmetric: solve_opts.symmetric,
                xtol: solve_opts.xtol,
            },
        )
        .ok_or_else(|| LeibnizError::ValueError("failed to lift center-manifold seed".into()))?;
        let seed_state = reduced_to_synodic(
            request.system.mu.raw(),
            request.libration_point,
            reduced,
            request.degree,
        )?;
        Ok(Cr3bpCenterManifoldResult {
            prepared,
            seed_state: cr3bp_point_state(&request.system, seed_state)?,
        })
    }

    pub fn generate_center_manifold_map(
        request: Cr3bpCenterManifoldMapRequest,
    ) -> LeibnizResult<Cr3bpCenterManifoldMapResult> {
        Cr3bpWorkBudget::default().preflight_center_map(
            request.n_seeds.unwrap_or(DEFAULT_CENTER_MANIFOLD_SEEDS),
            request
                .iterations
                .unwrap_or(DEFAULT_CENTER_MANIFOLD_MAP_ITERATIONS),
        )?;
        let prepared = prepare_center_manifold_runtime(
            request.system.mu.raw(),
            request.libration_point,
            request.degree,
        )?;
        let mut spec = CenterManifoldMapSpec::new(
            prepared.runtime.clone(),
            request.energy,
            request.section_coord,
        );
        if let Some(seeding_strategy) = request.seeding_strategy {
            spec.seeding.strategy = seeding_strategy;
        }
        if let Some(n_seeds) = request.n_seeds {
            spec.seeding.n_seeds = n_seeds;
        }
        if let Some(iterations) = request.iterations {
            spec.iterations = iterations;
        }
        let cm_request = PreparedCenterManifoldMapRequest::from_spec(spec)?;
        let validated = Validatable::validate(cm_request)?;
        let map = CenterManifoldService::run(validated)?;
        Ok(Cr3bpCenterManifoldMapResult { prepared, map })
    }

    pub fn lift_center_manifold_point(
        request: Cr3bpCenterManifoldLiftRequest,
    ) -> LeibnizResult<Cr3bpCenterManifoldLiftResult> {
        let prepared = prepare_center_manifold_runtime(
            request.system.mu.raw(),
            request.libration_point,
            request.degree,
        )?;
        let solve_opts = CenterEnergySolveOptions::default();
        let reduced = crate::dynamics::center_manifold::map::lift_plane_to_center_manifold(
            &crate::dynamics::center_manifold::map::LiftContext {
                plane: &request.point,
                section_coord: request.section_coord,
                h0: request.energy,
                poly_h: prepared.runtime.energy_polynomial(),
                tables: prepared.runtime.tables(),
                initial_guess: solve_opts.initial_guess,
                expand_factor: solve_opts.expand_factor,
                max_expand: solve_opts.max_expand,
                symmetric: solve_opts.symmetric,
                xtol: solve_opts.xtol,
            },
        )
        .ok_or_else(|| LeibnizError::ValueError("failed to lift center-manifold point".into()))?;
        Ok(Cr3bpCenterManifoldLiftResult {
            seed_state: cr3bp_point_state(
                &request.system,
                reduced_to_synodic(
                    request.system.mu.raw(),
                    request.libration_point,
                    reduced,
                    request.degree,
                )?,
            )?,
        })
    }

    pub fn state_geometry(
        request: Cr3bpStateGeometryRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<Cr3bpStateGeometryResult> {
        let r1 = primary_distance(&request.state, request.system.mu.raw());
        let r2 = secondary_distance(&request.state, request.system.mu.raw());
        let (primary_surface_radius, secondary_surface_radius, inside_primary, inside_secondary) =
            if let (Some(primary_radius), Some(secondary_radius)) = (
                body_radius_km(&request.system.primary, &ctx),
                body_radius_km(&request.system.secondary, &ctx),
            ) {
                let primary_surface = primary_radius / request.system.distance_scale_km;
                let secondary_surface = secondary_radius / request.system.distance_scale_km;
                (
                    Some(primary_surface),
                    Some(secondary_surface),
                    Some(r1 <= primary_surface),
                    Some(r2 <= secondary_surface),
                )
            } else {
                (None, None, None, None)
            };

        Ok(Cr3bpStateGeometryResult {
            x: request.state[0],
            y: request.state[1],
            z: request.state[2],
            r1,
            r2,
            mu: request.system.mu.raw(),
            primary_surface_radius,
            secondary_surface_radius,
            inside_primary,
            inside_secondary,
        })
    }

    pub fn generate_heteroclinic_connections(
        request: Cr3bpHeteroclinicConnectionsRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<TransferResult> {
        if request.projection.expected_dim() != 6 {
            return Err(LeibnizError::dimension_mismatch(
                "CR3BP heteroclinic projection",
                6,
                request.projection.expected_dim(),
            ));
        }
        let surface = SurfaceEvent::plane(6, request.section_component, request.section_offset)?
            .with_direction(request.section_direction);
        let mut detection =
            crate::dynamics::poincare::synodic::SynodicDetectionSpec::new(request.projection)?;
        detection.interpolation = crate::dynamics::poincare::synodic::SampleInterpolation::Cubic;
        detection.segment_refine = 4;
        let section =
            ManifoldConnectionsSectionSpec::new(surface, request.projection_labels, detection)?;
        let options = ManifoldConnectionsOptions::new(
            request.delta_v_tol,
            request.ballistic_tol,
            request.eps2d,
        )?;

        let source_work = manifolds::preflight_manifold_request(&request.source)?;
        let target_work = manifolds::preflight_manifold_request(&request.target)?;
        Cr3bpWorkBudget::default().preflight_manifold_pair(source_work, target_work)?;

        let source = Self::run_manifold(request.source)?;
        let target = Self::run_manifold(request.target)?;
        let spec = ManifoldConnectionsSpec {
            source: ManifoldConnectionsBranchSpec {
                trajectories: source.trajectories.clone(),
                time_direction: source.time_direction,
            },
            target: ManifoldConnectionsBranchSpec {
                trajectories: target.trajectories.clone(),
                time_direction: target.time_direction,
            },
            section,
            options,
        };
        let prepared = TransferService::prepare_with_context(
            crate::dynamics::transfers::TransferRequest::from_spec(
                TransferSpec::manifold_connections(spec),
            )?,
            ctx,
        )?;
        TransferService::run(prepared)
    }
}

fn continuation_selector(
    family: Cr3bpPeriodicOrbitFamily,
    target: Cr3bpOrbitFamilyTarget,
) -> LeibnizResult<crate::dynamics::continuation::ContinuationParameterSelector> {
    match target {
        Cr3bpOrbitFamilyTarget::Jacobi => {
            Ok(crate::dynamics::continuation::ContinuationParameterSelector::TargetJacobi)
        }
        Cr3bpOrbitFamilyTarget::Auto => Ok(
            crate::dynamics::continuation::ContinuationParameterSelector::state_index(
                continuation_axis(family, target)?,
            ),
        ),
        Cr3bpOrbitFamilyTarget::X | Cr3bpOrbitFamilyTarget::Y | Cr3bpOrbitFamilyTarget::Z => Ok(
            crate::dynamics::continuation::ContinuationParameterSelector::state_index(
                continuation_axis(family, target)?,
            ),
        ),
    }
}

fn continuation_target_bounds(
    family: Cr3bpPeriodicOrbitFamily,
    target: Cr3bpOrbitFamilyTarget,
    corrected_state: [f64; 6],
    corrected_jacobi: f64,
    target_parameter: Option<f64>,
    step_size: f64,
) -> LeibnizResult<[f64; 2]> {
    if matches!(target, Cr3bpOrbitFamilyTarget::Jacobi) {
        let step_sign = if step_size == 0.0 {
            1.0
        } else {
            step_size.signum()
        };
        let default_target = corrected_jacobi + 0.05 * step_sign;
        let target = match target_parameter {
            Some(target) if (target - corrected_jacobi).abs() > 1.0e-8 => target,
            _ => default_target,
        };
        return Ok([corrected_jacobi, target]);
    }

    let axis = continuation_axis(family, target)?;
    let seed_value = corrected_state[axis];
    let default_target = seed_value + 0.1;
    let target = match target_parameter {
        Some(target) if (target - seed_value).abs() > 1.0e-8 => target,
        _ => default_target,
    };
    Ok([seed_value, target])
}

fn continuation_axis(
    family: Cr3bpPeriodicOrbitFamily,
    target: Cr3bpOrbitFamilyTarget,
) -> LeibnizResult<usize> {
    match (family, target) {
        (
            Cr3bpPeriodicOrbitFamily::Halo,
            Cr3bpOrbitFamilyTarget::Auto | Cr3bpOrbitFamilyTarget::Z,
        ) => Ok(2),
        (
            Cr3bpPeriodicOrbitFamily::Lyapunov,
            Cr3bpOrbitFamilyTarget::Auto | Cr3bpOrbitFamilyTarget::X,
        ) => Ok(0),
        (Cr3bpPeriodicOrbitFamily::Lyapunov, Cr3bpOrbitFamilyTarget::Y) => Ok(1),
        (
            Cr3bpPeriodicOrbitFamily::Vertical,
            Cr3bpOrbitFamilyTarget::Auto | Cr3bpOrbitFamilyTarget::Z,
        ) => Ok(2),
        (Cr3bpPeriodicOrbitFamily::Vertical, Cr3bpOrbitFamilyTarget::X) => Ok(0),
        (Cr3bpPeriodicOrbitFamily::Vertical, Cr3bpOrbitFamilyTarget::Y) => Ok(1),
        _ => Err(LeibnizError::validation(
            "invalid target axis for family continuation",
        )),
    }
}

fn propagate_orbit_member(
    system: Cr3bpDynamicSystem,
    corrected_state: &[f64],
    period_nd: f64,
    propagation_steps: usize,
    ctx: Context<'_>,
) -> LeibnizResult<Trajectory> {
    let sample_count = propagation_steps.checked_add(1).ok_or_else(|| {
        LeibnizError::validation("CR3BP orbit-family sample-count arithmetic overflow")
    })?;
    let mut t_eval = Vec::new();
    t_eval.try_reserve_exact(sample_count).map_err(|error| {
        LeibnizError::runtime(format!(
            "failed to reserve {sample_count} validated CR3BP orbit-family samples: {error}"
        ))
    })?;
    t_eval.extend((0..sample_count).map(|idx| period_nd * idx as f64 / propagation_steps as f64));
    let frame_name = system.frame_name();
    let scenario = ScenarioSpec::new(
        DynamicsSpec::Cr3bp {
            system: system.clone(),
        },
        frame_name.clone(),
        None,
        None,
        vec![system.primary.clone(), system.secondary.clone()],
        Vec::new(),
    )?;
    let spacecraft = Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0)?)?;
    let state = SpacecraftState::from_state_vector(
        TimeTag::Nondimensional(0.0),
        FrameSpec::rotating_nondimensional(frame_name),
        StateLayout::Translational6,
        corrected_state.to_vec(),
    )?;
    let request = PropagationRequest::new(
        spacecraft,
        state,
        scenario,
        PropagationOptions::new(
            t_eval,
            periodic_orbit_integrator_config(propagation_steps),
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )?,
    )?;
    let response = PropagationService::propagate(request, ctx)?;
    Ok(response.trajectory)
}

fn periodic_orbit_integrator_config(
    propagation_steps: usize,
) -> crate::dynamics::integrators::IntegratorConfig {
    crate::dynamics::integrators::IntegratorConfig {
        method: crate::dynamics::integrators::IntegratorMethod::Dop853,
        order: 8,
        rtol: 1.0e-10,
        atol: 1.0e-10,
        max_step: f64::INFINITY,
        min_step: 1.0e-12,
        max_steps: propagation_steps,
    }
}

fn reduced_to_synodic(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    reduced: [f64; 4],
    degree: NormalFormDegree,
) -> LeibnizResult<[f64; 6]> {
    let point = super::equilibria::collinear_point_data(mu, libration_point, degree.get())?;
    let local = [0.0, reduced[0], reduced[2], 0.0, reduced[1], reduced[3]];
    Ok(crate::dynamics::hamiltonian::transforms::local_to_synodic_collinear(&point, &local))
}

fn cr3bp_point_state(
    system: &Cr3bpDynamicSystem,
    state: [f64; 6],
) -> LeibnizResult<SpacecraftState> {
    SpacecraftState::from_state_vector(
        TimeTag::Nondimensional(0.0),
        FrameSpec::rotating_nondimensional(system.frame_name()),
        StateLayout::Translational6,
        state.to_vec(),
    )
}

fn body_radius_km(name: &BodyRegistryKey, ctx: &Context<'_>) -> Option<f64> {
    ctx.bodies().get_by_key(name).map(|body| body.radius_km)
}

#[cfg(test)]
mod tests {
    use super::{
        Cr3bpHeteroclinicConnectionsRequest, Cr3bpInitialConditionFamily,
        Cr3bpInitialConditionRequest, Cr3bpService, Cr3bpStateGeometryRequest,
        periodic_orbit_integrator_config,
    };
    use crate::{
        dynamics::{
            cr3bp::{
                Cr3bpDynamicSystem, Cr3bpLibrationPointId, Cr3bpManifoldDirection,
                Cr3bpManifoldIntegrator, Cr3bpManifoldRequest, Cr3bpPeriodicOrbitFamily,
                Cr3bpWorkBudget, Cr3bpZenith, MAX_CR3BP_AXIS_SAMPLES, named_system,
            },
            events::{CrossingDirection, StateProjection2},
        },
        environment::{bodies::global_body_registry, spice::SpiceBackend},
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct NullSpice;

    impl SpiceBackend for NullSpice {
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
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    #[test]
    fn cr3bp_work_budget_rejects_unbounded_or_nonprogressing_grids_before_allocation() {
        let budget = Cr3bpWorkBudget::default();

        assert_eq!(
            budget
                .preflight_orbit_family(4, MAX_CR3BP_AXIS_SAMPLES - 1)
                .expect("the exact aggregate sample-row ceiling must remain valid"),
            budget.max_sample_rows()
        );
        assert!(
            budget
                .preflight_orbit_family(5, MAX_CR3BP_AXIS_SAMPLES - 1)
                .expect_err("limit+1 aggregate rows must fail")
                .to_string()
                .contains("sample rows")
        );
        assert!(
            budget
                .preflight_orbit_family(1, usize::MAX)
                .expect_err("usize overflow must fail before a grid allocation")
                .to_string()
                .contains("arithmetic overflow")
        );
        assert!(
            budget
                .preflight_manifold(f64::from_bits(1), 1.0, 1.0, 1)
                .expect_err("a sub-ULP seed step must not enter an accumulation loop")
                .to_string()
                .contains("not finite and representable")
        );
        assert!(
            budget
                .validate_continuation_step(f64::from_bits(1))
                .expect_err("a non-progressing continuation step must fail before correction")
                .to_string()
                .contains("continuation step")
        );
        assert!(
            budget
                .preflight_manifold(1.0, MAX_CR3BP_AXIS_SAMPLES as f64, 1.0, 1)
                .expect_err("a branch grid at axis limit+1 must fail before allocation")
                .to_string()
                .contains("exceeds the supported limit")
        );
        assert!(
            budget
                .preflight_center_map(100_000, 10_000)
                .expect_err("bounded axes with excessive aggregate work must fail")
                .to_string()
                .contains("sample rows")
        );
        assert_eq!(
            periodic_orbit_integrator_config(37).max_steps,
            37,
            "the caller's propagation_steps must bound actual per-member integration work"
        );
    }

    #[test]
    fn generate_initial_condition_service_supports_lissajous_and_periodic_seeds() {
        let system = Cr3bpDynamicSystem::from_static(
            &named_system("earth_moon").expect("earth_moon should resolve"),
        )
        .expect("registered CR3BP system should validate");

        let lissajous = Cr3bpService::generate_initial_condition(Cr3bpInitialConditionRequest {
            system: system.clone(),
            family: Cr3bpInitialConditionFamily::Lissajous,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: None,
            amplitude_y: Some(0.01),
            amplitude_z: Some(0.01),
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
            phi: 0.0,
            psi: 0.0,
        })
        .expect("lissajous request should run through the service boundary");
        assert!(
            lissajous
                .initial_state
                .to_state_vector()
                .iter()
                .all(|value| value.is_finite())
        );
        assert!(lissajous.period_nd.is_none());
        assert!(lissajous.jacobi.is_finite());

        let halo = Cr3bpService::generate_initial_condition(Cr3bpInitialConditionRequest {
            system,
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
        .expect("periodic request should run through the service boundary");
        assert!(
            halo.initial_state
                .to_state_vector()
                .iter()
                .all(|value| value.is_finite())
        );
        assert!(halo.period_nd.is_some());
        assert!(halo.jacobi.is_finite());
    }

    #[test]
    fn state_geometry_service_reports_body_surface_crossings() {
        let system = Cr3bpDynamicSystem::from_static(
            &named_system("earth_moon").expect("earth_moon should resolve"),
        )
        .expect("registered CR3BP system should validate");
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(NullSpice));
        let ctx = Context::new(spice, global_body_registry());
        let secondary_center_state = [1.0 - system.mu.raw(), 0.0, 0.0, 0.0, 0.0, 0.0];

        let geometry = Cr3bpService::state_geometry(
            Cr3bpStateGeometryRequest {
                system: system.clone(),
                state: secondary_center_state,
            },
            ctx,
        )
        .expect("state geometry should run through native-core ownership");

        assert_eq!(geometry.x, secondary_center_state[0]);
        assert_eq!(geometry.y, secondary_center_state[1]);
        assert_eq!(geometry.z, secondary_center_state[2]);
        assert!(geometry.r2.abs() < 1.0e-12);
        assert_eq!(geometry.inside_secondary, Some(true));
        assert!(geometry.secondary_surface_radius.is_some());
    }

    #[test]
    fn heteroclinic_section_is_validated_before_manifold_execution() {
        let system = Cr3bpDynamicSystem::from_static(
            &named_system("earth_moon").expect("earth_moon should resolve"),
        )
        .expect("registered CR3BP system should validate");
        let invalid_branch = Cr3bpManifoldRequest {
            system,
            family: Cr3bpPeriodicOrbitFamily::Halo,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: None,
            amplitude_z: Some(0.01),
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
            stable: false,
            direction: Cr3bpManifoldDirection::Positive,
            step: f64::NAN,
            integration_fraction: 0.5,
            eigenvector_index: 1,
            displacement: 1.0e-6,
            dt: 1.0e-3,
            method: Cr3bpManifoldIntegrator::Adaptive,
            order: 8,
            propagation_steps: 10,
        };
        let request = Cr3bpHeteroclinicConnectionsRequest {
            source: invalid_branch.clone(),
            target: invalid_branch,
            section_component: 0,
            projection: StateProjection2::new(5, [0, 3]).unwrap(),
            section_offset: 0.0,
            section_direction: CrossingDirection::Either,
            projection_labels: ("x".into(), "vx".into()),
            delta_v_tol: 1.0e-3,
            ballistic_tol: 1.0e-6,
            eps2d: 1.0e-2,
        };
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(NullSpice));
        let context = Context::new(spice, global_body_registry());

        let error = Cr3bpService::generate_heteroclinic_connections(request, context)
            .expect_err("wrong projection dimension must fail before invalid manifold input");

        assert!(error.to_string().contains("expected 6, got 5"));
    }
}
