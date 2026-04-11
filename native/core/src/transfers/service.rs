use std::collections::HashMap;

use super::{
    flyby::unpowered_flyby,
    lambert::{
        LambertPorkchopRequest, LambertRequest, LambertService, LambertSpec, solve_porkchop,
    },
    manifold::run_manifold_connections,
    mga::{
        BodyEphemerisTable, MgaAlgorithmOptions, MgaConstraintDefinition, MgaOptimizeOptions,
        MgaProblemDefinition, MgaVariableBounds, SequenceSpec, optimize_problem_with_provider,
    },
    request::{
        FlybyBodyLookupRequest, LambertBodyLookupRequest, LambertPorkchopBodyLookupRequest,
        LambertTrajectoryLookupRequest, MgaNamedSequenceRequest, PreparedTransferRequest,
        TisserandBodyLookupRequest, TransferRequest,
    },
    tisserand::{TisserandBodySpec, compute_multi_body_grids},
    types::TransferResult,
};
use crate::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
};

pub struct TransferService;

impl TransferService {
    pub fn run(request: TransferRequest) -> LeibnizResult<TransferResult> {
        let prepared = Self::prepare(request)?;
        prepared.run()
    }

    pub fn run_with_context(
        request: TransferRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<TransferResult> {
        let prepared = Self::prepare_with_context(request, ctx)?;
        prepared.run()
    }

    pub fn prepare(request: TransferRequest) -> LeibnizResult<PreparedTransfer> {
        request.validate()?;
        let strategy = match request.strategy {
            PreparedTransferRequest::ManifoldConnections(request) => {
                PreparedTransferStrategy::ManifoldConnections(request)
            }
            PreparedTransferRequest::LambertTrajectoryLookup(request) => {
                PreparedTransferStrategy::LambertTrajectoryLookup(
                    prepare_lambert_trajectory_lookup(request)?,
                )
            }
            PreparedTransferRequest::LambertBodyLookup(_)
            | PreparedTransferRequest::LambertPorkchopBodyLookup(_)
            | PreparedTransferRequest::FlybyBodyLookup(_)
            | PreparedTransferRequest::TisserandBodyLookup(_)
            | PreparedTransferRequest::MgaNamedSequence(_) => {
                return Err(LeibnizError::validation(
                    "transfer preparation for named-body, epoch, or context-backed workflows requires Context at the service boundary",
                ));
            }
        };
        Ok(PreparedTransfer { strategy })
    }

    pub fn prepare_with_context(
        request: TransferRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PreparedTransfer> {
        request.validate()?;
        let strategy = match request.strategy {
            PreparedTransferRequest::ManifoldConnections(request) => {
                PreparedTransferStrategy::ManifoldConnections(request)
            }
            PreparedTransferRequest::LambertTrajectoryLookup(request) => {
                PreparedTransferStrategy::LambertTrajectoryLookup(
                    prepare_lambert_trajectory_lookup(request)?,
                )
            }
            PreparedTransferRequest::LambertBodyLookup(request) => {
                PreparedTransferStrategy::LambertBodyLookup(prepare_lambert_body_lookup(
                    request, ctx,
                )?)
            }
            PreparedTransferRequest::LambertPorkchopBodyLookup(request) => {
                PreparedTransferStrategy::LambertPorkchopBodyLookup(
                    prepare_lambert_porkchop_body_lookup(request, ctx)?,
                )
            }
            PreparedTransferRequest::FlybyBodyLookup(request) => {
                PreparedTransferStrategy::FlybyBodyLookup(prepare_flyby_body_lookup(request, ctx)?)
            }
            PreparedTransferRequest::TisserandBodyLookup(request) => {
                PreparedTransferStrategy::TisserandBodyLookup(prepare_tisserand_body_lookup(
                    request, ctx,
                )?)
            }
            PreparedTransferRequest::MgaNamedSequence(request) => {
                PreparedTransferStrategy::MgaNamedSequence(prepare_mga_named_sequence(
                    request, ctx,
                )?)
            }
        };
        Ok(PreparedTransfer { strategy })
    }
}

pub struct PreparedTransfer {
    strategy: PreparedTransferStrategy,
}

enum PreparedTransferStrategy {
    ManifoldConnections(super::manifold::ManifoldConnectionsRequest),
    LambertBodyLookup(PreparedLambertBodyLookup),
    LambertTrajectoryLookup(PreparedLambertTrajectoryLookup),
    LambertPorkchopBodyLookup(PreparedLambertPorkchopBodyLookup),
    FlybyBodyLookup(PreparedFlybyBodyLookup),
    TisserandBodyLookup(PreparedTisserandBodyLookup),
    MgaNamedSequence(PreparedMgaNamedSequence),
}

#[derive(Debug)]
struct PreparedLambertBodyLookup {
    request: LambertRequest,
    central_body: String,
    mu: f64,
    departure_state: [f64; 6],
    arrival_state: [f64; 6],
}

#[derive(Debug)]
struct PreparedLambertTrajectoryLookup {
    request: LambertRequest,
    mu: f64,
    departure_state: [f64; 6],
    arrival_state: [f64; 6],
}

#[derive(Debug)]
struct PreparedLambertPorkchopBodyLookup {
    request: LambertPorkchopRequest,
    central_body: String,
    mu: f64,
}

#[derive(Debug)]
struct PreparedFlybyBodyLookup {
    v_inf_in: [f64; 3],
    periapsis_radius_km: f64,
    beta: f64,
    mu: f64,
}

#[derive(Debug)]
struct PreparedTisserandBodyLookup {
    body_specs: Vec<TisserandBodySpec>,
    v_inf_range: [f64; 2],
    n_vinf: usize,
    n_points: usize,
}

#[derive(Clone)]
struct PreparedMgaNamedSequence {
    problem: MgaProblemDefinition,
    algorithm: MgaAlgorithmOptions,
    ephemeris_tables: Vec<BodyEphemerisTable>,
    sequence_body_ids: Vec<String>,
    central_body: String,
    mu: f64,
}

impl std::fmt::Debug for PreparedTransfer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("PreparedTransfer(..)")
    }
}

impl PreparedTransfer {
    fn run(self) -> LeibnizResult<TransferResult> {
        match self.strategy {
            PreparedTransferStrategy::ManifoldConnections(request) => {
                run_manifold_connections(&request)
            }
            PreparedTransferStrategy::LambertBodyLookup(prepared) => {
                let solution = LambertService::solve(prepared.request)?;
                Ok(TransferResult::with_lambert_body_lookup(
                    solution,
                    prepared.central_body,
                    prepared.mu,
                    prepared.departure_state,
                    prepared.arrival_state,
                ))
            }
            PreparedTransferStrategy::LambertTrajectoryLookup(prepared) => {
                let solution = LambertService::solve(prepared.request)?;
                Ok(TransferResult::with_lambert_trajectory_lookup(
                    solution,
                    prepared.mu,
                    prepared.departure_state,
                    prepared.arrival_state,
                ))
            }
            PreparedTransferStrategy::LambertPorkchopBodyLookup(prepared) => {
                let solution = solve_porkchop(prepared.request)?;
                Ok(TransferResult::with_lambert_porkchop_body_lookup(
                    solution,
                    prepared.central_body,
                    prepared.mu,
                ))
            }
            PreparedTransferStrategy::FlybyBodyLookup(prepared) => {
                let result = unpowered_flyby(
                    prepared.v_inf_in,
                    prepared.periapsis_radius_km,
                    prepared.beta,
                    prepared.mu,
                )?;
                Ok(TransferResult::with_flyby_body_lookup(result))
            }
            PreparedTransferStrategy::TisserandBodyLookup(prepared) => Ok(
                TransferResult::with_tisserand_body_lookup(compute_multi_body_grids(
                    &prepared.body_specs,
                    prepared.v_inf_range,
                    prepared.n_vinf,
                    prepared.n_points,
                )),
            ),
            PreparedTransferStrategy::MgaNamedSequence(prepared) => {
                Ok(TransferResult::with_mga_named_sequence(
                    optimize_problem_with_provider(&prepared.problem, &prepared.algorithm),
                    prepared.ephemeris_tables,
                    prepared.sequence_body_ids,
                    prepared.central_body,
                    prepared.mu,
                ))
            }
        }
    }
}

fn resolve_body<'a>(
    registry: &'a crate::bodies::BodyRegistry,
    body_id: &str,
) -> LeibnizResult<&'a crate::bodies::CelestialBody> {
    registry
        .get(body_id)
        .ok_or_else(|| LeibnizError::validation(format!("body '{body_id}' not found in registry")))
}

fn resolve_central_body(
    request_central_body: Option<String>,
    departure_body: &str,
    arrival_body: &str,
    ctx: Context<'_>,
) -> LeibnizResult<String> {
    let registry = ctx.bodies();
    let central_body = request_central_body
        .unwrap_or_else(|| registry.infer_central_body(departure_body, arrival_body));
    resolve_body(registry, &central_body)?;
    Ok(central_body)
}

fn trajectory_relative_time(
    trajectory: &crate::trajectory::Trajectory,
    epoch_et: f64,
) -> LeibnizResult<f64> {
    let origin_epoch = trajectory.metadata().epoch_et.ok_or_else(|| {
        LeibnizError::validation("trajectory-backed Lambert requires trajectory metadata.epoch_et")
    })?;
    Ok(epoch_et - origin_epoch)
}

fn translational_state_at_epoch(
    trajectory: &crate::trajectory::Trajectory,
    epoch_et: f64,
    label: &str,
) -> LeibnizResult<[f64; 6]> {
    let relative_time = trajectory_relative_time(trajectory, epoch_et)?;
    let state = trajectory.state_at(relative_time).map_err(|error| {
        LeibnizError::validation(format!(
            "{label} could not materialize a trajectory state at epoch {epoch_et}: {error}"
        ))
    })?;
    let (position, velocity) = state.translational_components()?;
    Ok([
        position[0],
        position[1],
        position[2],
        velocity[0],
        velocity[1],
        velocity[2],
    ])
}

fn prepare_lambert_body_lookup(
    request: LambertBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedLambertBodyLookup> {
    let registry = ctx.bodies();
    let central_body = resolve_central_body(
        request.central_body,
        &request.departure_body,
        &request.arrival_body,
        ctx,
    )?;
    let departure = resolve_body(registry, &request.departure_body)?;
    let arrival = resolve_body(registry, &request.arrival_body)?;
    let central = resolve_body(registry, &central_body)?;

    let departure_state = departure.state_at(request.departure_et, central, "ECLIPJ2000", &ctx)?;
    let arrival_state = arrival.state_at(request.arrival_et, central, "ECLIPJ2000", &ctx)?;
    let lambert_request = LambertRequest::from_spec(LambertSpec {
        r1: [departure_state[0], departure_state[1], departure_state[2]],
        r2: [arrival_state[0], arrival_state[1], arrival_state[2]],
        tof_seconds: request.arrival_et - request.departure_et,
        revolutions: request.revolutions,
        mu: central.mu_km3_s2,
        prograde: request.prograde,
        path: request.path,
        branch: request.branch,
    })?;

    Ok(PreparedLambertBodyLookup {
        request: lambert_request,
        central_body,
        mu: central.mu_km3_s2,
        departure_state,
        arrival_state,
    })
}

fn prepare_lambert_trajectory_lookup(
    request: LambertTrajectoryLookupRequest,
) -> LeibnizResult<PreparedLambertTrajectoryLookup> {
    let departure_state = translational_state_at_epoch(
        &request.departure_trajectory,
        request.departure_epoch_et,
        "departure_trajectory",
    )?;
    let arrival_state = translational_state_at_epoch(
        &request.arrival_trajectory,
        request.arrival_epoch_et,
        "arrival_trajectory",
    )?;
    let lambert_request = LambertRequest::from_spec(LambertSpec {
        r1: [departure_state[0], departure_state[1], departure_state[2]],
        r2: [arrival_state[0], arrival_state[1], arrival_state[2]],
        tof_seconds: request.arrival_epoch_et - request.departure_epoch_et,
        revolutions: request.revolutions,
        mu: request.mu,
        prograde: request.prograde,
        path: request.path,
        branch: request.branch,
    })?;

    Ok(PreparedLambertTrajectoryLookup {
        request: lambert_request,
        mu: request.mu,
        departure_state,
        arrival_state,
    })
}

fn prepare_lambert_porkchop_body_lookup(
    request: LambertPorkchopBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedLambertPorkchopBodyLookup> {
    let registry = ctx.bodies();
    let central_body = resolve_central_body(
        request.central_body,
        &request.departure_body,
        &request.arrival_body,
        ctx,
    )?;
    let departure = resolve_body(registry, &request.departure_body)?;
    let arrival = resolve_body(registry, &request.arrival_body)?;
    let central = resolve_body(registry, &central_body)?;

    Ok(PreparedLambertPorkchopBodyLookup {
        request: LambertPorkchopRequest {
            departure_states: departure.states_at(
                &request.departure_epochs,
                central,
                "ECLIPJ2000",
                &ctx,
            )?,
            arrival_states: arrival.states_at(
                &request.arrival_epochs,
                central,
                "ECLIPJ2000",
                &ctx,
            )?,
            departures: request.departure_epochs,
            arrivals: request.arrival_epochs,
            mu: central.mu_km3_s2,
            revolutions: request.revolutions,
            prograde: request.prograde,
            path: request.path,
            branch: request.branch,
        },
        central_body,
        mu: central.mu_km3_s2,
    })
}

fn prepare_flyby_body_lookup(
    request: FlybyBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedFlybyBodyLookup> {
    let body = resolve_body(ctx.bodies(), &request.body)?;
    Ok(PreparedFlybyBodyLookup {
        v_inf_in: request.v_inf_in,
        periapsis_radius_km: request
            .periapsis_radius_km
            .unwrap_or_else(|| body.min_flyby_radius_km()),
        beta: request.beta,
        mu: body.mu_km3_s2,
    })
}

fn prepare_tisserand_body_lookup(
    request: TisserandBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedTisserandBodyLookup> {
    let mut body_specs = Vec::with_capacity(request.body_names.len());
    for body_name in request.body_names {
        let body = resolve_body(ctx.bodies(), &body_name)?;
        if body.physical.semi_major_axis_km <= 0.0 {
            continue;
        }
        body_specs.push(TisserandBodySpec {
            body_id: body.key.clone(),
            semi_major_axis_km: body.physical.semi_major_axis_km,
            mu_body: body.mu_km3_s2,
            radius_km: body.radius_km,
        });
    }

    Ok(PreparedTisserandBodyLookup {
        body_specs,
        v_inf_range: request.v_inf_range,
        n_vinf: request.n_vinf,
        n_points: request.n_points,
    })
}

fn seconds_bounds_from_days(bounds_days: [f64; 2]) -> [f64; 2] {
    [bounds_days[0] * 86_400.0, bounds_days[1] * 86_400.0]
}

fn sequence_from_names(
    sequence: &[String],
    ephemeris: &[BodyEphemerisTable],
    custom_target_body_id: Option<&str>,
) -> LeibnizResult<(SequenceSpec, Vec<String>)> {
    let mut index_by_body = HashMap::with_capacity(ephemeris.len() + 1);
    for (idx, table) in ephemeris.iter().enumerate() {
        index_by_body.insert(table.body_id.to_ascii_lowercase(), idx);
    }
    if let Some(custom_target_body_id) = custom_target_body_id {
        index_by_body.insert(custom_target_body_id.to_ascii_lowercase(), ephemeris.len());
        index_by_body.insert("custom_target".to_string(), ephemeris.len());
    }

    let mut body_indices = Vec::with_capacity(sequence.len());
    let mut sequence_body_ids = Vec::with_capacity(sequence.len());
    for body in sequence {
        let idx = index_by_body.get(body).copied().ok_or_else(|| {
            LeibnizError::validation(format!(
                "sequence body '{body}' missing from prepared ephemeris tables"
            ))
        })?;
        body_indices.push(idx);
        sequence_body_ids.push(body.clone());
    }

    Ok((SequenceSpec { body_indices }, sequence_body_ids))
}

fn prepare_mga_named_sequence(
    request: MgaNamedSequenceRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedMgaNamedSequence> {
    let registry = ctx.bodies();
    let central_body = request.central_body.clone().unwrap_or_else(|| {
        registry.infer_central_body(
            &request.sequence[0],
            request
                .sequence
                .last()
                .expect("validated named-body MGA sequence must be non-empty"),
        )
    });
    let central = resolve_body(registry, &central_body)?;
    let mu_central = request.mu_central.unwrap_or(central.mu_km3_s2);

    let t_start = request.t0_bounds[0];
    let t_end = request.t0_bounds[0].max(request.t0_bounds[1]) + request.total_tof_upper_seconds;
    let n_samples = request.ephemeris_n_samples.max(2);
    let sample_times: Vec<f64> = (0..n_samples)
        .map(|idx| t_start + (t_end - t_start) * (idx as f64) / ((n_samples - 1) as f64))
        .collect();

    let custom_target_body_id = request
        .custom_target
        .as_ref()
        .map(|target| target.body_id.as_str());
    let mut unique_bodies = Vec::new();
    for name in &request.sequence {
        if custom_target_body_id.is_some_and(|target| name == target || name == "custom_target") {
            continue;
        }
        if !unique_bodies
            .iter()
            .any(|existing: &&str| *existing == name.as_str())
        {
            unique_bodies.push(name.as_str());
        }
    }

    let ephemeris_tables = registry.build_ephemeris_tables(
        &unique_bodies,
        &sample_times,
        &central_body,
        "ECLIPJ2000",
        &ctx,
    )?;
    let (sequence_spec, sequence_body_ids) =
        sequence_from_names(&request.sequence, &ephemeris_tables, custom_target_body_id)?;

    let tof_bounds = seconds_bounds_from_days(request.tof_bounds_days);
    let tof_bounds_per_leg = request.tof_bounds_per_leg_days.as_ref().map(|bounds| {
        bounds
            .iter()
            .copied()
            .map(seconds_bounds_from_days)
            .collect::<Vec<_>>()
    });
    let total_tof_bounds = request.total_tof_bounds_days.map(seconds_bounds_from_days);
    let variable_bounds = MgaVariableBounds::for_sequence(
        request.trajectory_model,
        &sequence_spec,
        &ephemeris_tables,
        request.t0_bounds,
        request.launch_vinf_bounds,
        request.launch_dir_u_bounds,
        request.launch_dir_v_bounds,
        tof_bounds,
        tof_bounds_per_leg.as_deref(),
        request.alpha_bounds_per_leg.as_deref(),
        request.rp_bounds_per_flyby.as_deref(),
        request.gamma_bounds_per_flyby.as_deref(),
    )?;
    let problem = MgaProblemDefinition::from_explicit_ephemeris(
        sequence_spec,
        MgaOptimizeOptions {
            trajectory_model: request.trajectory_model,
            mission_mode: request.mission_mode,
            departure_altitude_km: crate::units::AltitudeKm::new(request.departure_altitude_km),
            arrival_altitude_km: crate::units::AltitudeKm::new(request.arrival_altitude_km),
            arrival_eccentricity: request.arrival_eccentricity,
            mu_central,
        },
        variable_bounds,
        MgaConstraintDefinition {
            total_tof_bounds,
            max_c3: request.max_c3,
            max_arrival_vinf: request.max_arrival_vinf,
        },
        ephemeris_tables.clone(),
        request.custom_target.clone(),
    )?;

    Ok(PreparedMgaNamedSequence {
        problem,
        algorithm: request.algorithm,
        ephemeris_tables,
        sequence_body_ids,
        central_body,
        mu: mu_central,
    })
}

#[cfg(test)]
mod tests {
    use super::TransferService;
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        dynamics::context::{StateLayout, UnitSystem},
        errors::LeibnizResult,
        events::SurfaceEvent,
        poincare::synodic::SynodicDetectionSpec,
        spice::SpiceBackend,
        trajectory::{Frame, Trajectory, TrajectoryMetadata},
        transfers::{
            ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions,
            ManifoldConnectionsSectionSpec, ManifoldConnectionsSpec, MultiRevBranch,
            TrajectoryTimeDirection, TransferPath,
            registry::TransferStrategyId,
            request::TransferRequest,
            types::{TransferKind, TransferOutcome, TransferSpec},
        },
    };

    fn trajectory(times: [f64; 2], states: [[f64; 6]; 2]) -> Trajectory {
        let mut flat = Vec::with_capacity(12);
        for state in states {
            flat.extend_from_slice(&state);
        }
        Trajectory::new(
            times.to_vec(),
            flat,
            6,
            Frame::cr3bp_synodic("earth", "moon"),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("test trajectory should build")
    }

    fn inertial_trajectory(epoch_et: f64, times: [f64; 2], states: [[f64; 6]; 2]) -> Trajectory {
        let mut flat = Vec::with_capacity(12);
        for state in states {
            flat.extend_from_slice(&state);
        }
        Trajectory::new(
            times.to_vec(),
            flat,
            6,
            Frame::sun_eclipj2000(),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(epoch_et),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("test inertial trajectory should build")
    }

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
                    other => Err(crate::errors::LeibnizError::validation(format!(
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

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    #[test]
    fn dispatches_manifold_connections_through_generic_service() {
        let spec = TransferSpec::manifold_connections(ManifoldConnectionsSpec {
            source: ManifoldConnectionsBranchSpec {
                trajectories: vec![trajectory(
                    [0.0, 1.0],
                    [
                        [-1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
                        [1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
                    ],
                )],
                time_direction: TrajectoryTimeDirection::Forward,
            },
            target: ManifoldConnectionsBranchSpec {
                trajectories: vec![trajectory(
                    [0.0, 1.0],
                    [
                        [1.0, 2.05, 0.0, 0.0, 3.0 + 1.0e-9, 0.0],
                        [-1.0, 4.05, 0.0, 0.0, 5.0 + 1.0e-9, 0.0],
                    ],
                )],
                time_direction: TrajectoryTimeDirection::Backward,
            },
            section: ManifoldConnectionsSectionSpec {
                surface: SurfaceEvent::AffinePlane {
                    normal: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    offset: 0.0,
                    direction: Some(1),
                },
                labels: ("y".into(), "vy".into()),
                detection: SynodicDetectionSpec {
                    projection: [1, 4],
                    ..Default::default()
                },
            },
            options: ManifoldConnectionsOptions {
                delta_v_tol: 1.0e-3,
                ballistic_tol: 1.0e-6,
                eps2d: 0.1,
                n_workers: Some(1),
            },
        });

        let result = TransferService::run(TransferRequest::from_spec(spec).unwrap()).unwrap();
        assert_eq!(result.strategy, TransferStrategyId::ManifoldConnections);
        assert_eq!(result.candidates.len(), 1);
        assert_eq!(result.candidates[0].kind, TransferKind::Ballistic);
    }

    #[test]
    fn named_body_lambert_requires_context_at_prepare_boundary() {
        let request = TransferRequest::from_spec(TransferSpec::lambert_body_lookup(
            "earth".into(),
            "mars".into(),
            0.0,
            86_400.0,
            None,
            0,
            true,
            TransferPath::ShortWay,
            MultiRevBranch::Right,
        ))
        .expect("named-body request should validate");

        let err = TransferService::prepare(request).expect_err(
            "named-body Lambert preparation should require Context at the service boundary",
        );
        assert!(
            err.to_string().contains("Context"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn dispatches_named_body_lambert_through_transfer_service() {
        let request = TransferRequest::from_spec(TransferSpec::lambert_body_lookup(
            "earth".into(),
            "mars".into(),
            0.0,
            86_400.0,
            None,
            0,
            true,
            TransferPath::ShortWay,
            MultiRevBranch::Right,
        ))
        .expect("named-body request should validate");

        let result = TransferService::run_with_context(request, test_context())
            .expect("named-body Lambert should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::LambertBodyLookup);
        match result.outcome() {
            TransferOutcome::LambertBodyLookup(payload) => {
                assert_eq!(payload.central_body, "sun");
                assert!(payload.mu.is_finite());
                assert!(payload.solution.v1.iter().all(|value| value.is_finite()));
                assert!(
                    payload
                        .departure_state
                        .iter()
                        .all(|value| value.is_finite())
                );
                assert!(payload.arrival_state.iter().all(|value| value.is_finite()));
            }
            other => panic!("expected named-body Lambert outcome, got {other:?}"),
        }
    }

    #[test]
    fn dispatches_trajectory_backed_lambert_through_transfer_service() {
        let departure = inertial_trajectory(
            0.0,
            [0.0, 86_400.0],
            [
                [100_000.0, 5_000.0, 0.0, 0.0, 30.0, 0.0],
                [186_400.0, 5_000.0, 0.0, 0.0, 30.0, 0.0],
            ],
        );
        let arrival = inertial_trajectory(
            0.0,
            [0.0, 86_400.0],
            [
                [10_000.0, 150_000.0, 0.0, -20.0, 0.0, 0.0],
                [10_000.0, 193_200.0, 0.0, -20.0, 0.0, 0.0],
            ],
        );
        let request = TransferRequest::from_spec(TransferSpec::lambert_trajectory_lookup(
            departure,
            arrival,
            0.0,
            86_400.0,
            1.327_124_400_18e11,
            0,
            true,
            TransferPath::ShortWay,
            MultiRevBranch::Right,
        ))
        .expect("trajectory-backed Lambert request should validate");

        let result = TransferService::run(request)
            .expect("trajectory-backed Lambert should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::LambertTrajectoryLookup);
        match result.outcome() {
            TransferOutcome::LambertTrajectoryLookup(payload) => {
                assert!(payload.mu.is_finite());
                assert_eq!(payload.departure_state[..3], [100_000.0, 5_000.0, 0.0]);
                assert_eq!(payload.arrival_state[..3], [10_000.0, 193_200.0, 0.0]);
            }
            other => panic!("expected trajectory-backed Lambert outcome, got {other:?}"),
        }
    }
}
