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
    dynamics::providers::ResolvedEnvironment,
    errors::{LeibnizError, LeibnizResult},
    scenario::{BodyId, DynamicsSpec, ScenarioSpec},
    spacecraft::{FrameSpec, SpacecraftState, TimeTag},
};

pub struct TransferService;

impl TransferService {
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

    pub fn run(prepared: PreparedTransfer) -> LeibnizResult<TransferResult> {
        prepared.run()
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
    departure_state: SpacecraftState,
    arrival_state: SpacecraftState,
}

#[derive(Debug)]
struct PreparedLambertTrajectoryLookup {
    request: LambertRequest,
    mu: f64,
    departure_state: SpacecraftState,
    arrival_state: SpacecraftState,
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
    body_radius_km: f64,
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
                Ok(TransferResult::with_flyby_body_lookup(
                    result,
                    prepared.body_radius_km,
                ))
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
                    prepared.sequence_body_ids,
                    prepared.central_body,
                    prepared.mu,
                ))
            }
        }
    }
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
    registry.get(&central_body).ok_or_else(|| {
        LeibnizError::validation(format!("body '{central_body}' not found in registry"))
    })?;
    Ok(central_body)
}

fn resolved_body_from_environment<'a>(
    environment: &'a ResolvedEnvironment,
    body_id: &str,
) -> LeibnizResult<&'a crate::bodies::CelestialBody> {
    environment.resolved_body_by_name(body_id).ok_or_else(|| {
        LeibnizError::validation(format!(
            "body '{body_id}' is missing resolved environment metadata"
        ))
    })
}

fn state_from_environment(
    environment: &ResolvedEnvironment,
    time_origin_epoch: f64,
    body_id: &str,
    epoch_et: f64,
) -> LeibnizResult<[f64; 6]> {
    let provider = environment.body_provider_by_name(body_id).ok_or_else(|| {
        LeibnizError::validation(format!(
            "body '{body_id}' is missing a resolved ephemeris provider"
        ))
    })?;
    Ok(provider.state_at(epoch_et - time_origin_epoch))
}

fn states_from_environment(
    environment: &ResolvedEnvironment,
    time_origin_epoch: f64,
    body_id: &str,
    epochs: &[f64],
) -> LeibnizResult<Vec<[f64; 6]>> {
    epochs
        .iter()
        .map(|&epoch| state_from_environment(environment, time_origin_epoch, body_id, epoch))
        .collect()
}

fn resolve_span(
    start_epoch_et: f64,
    end_epoch_et: f64,
    time_origin_epoch: f64,
) -> LeibnizResult<[f64; 2]> {
    if !start_epoch_et.is_finite() || !end_epoch_et.is_finite() {
        return Err(LeibnizError::validation(
            "transfer environment resolution requires finite epochs",
        ));
    }
    let mut start_rel = start_epoch_et - time_origin_epoch;
    let mut end_rel = end_epoch_et - time_origin_epoch;
    if end_rel < start_rel {
        std::mem::swap(&mut start_rel, &mut end_rel);
    }
    if (end_rel - start_rel).abs() <= f64::EPSILON {
        end_rel = start_rel + 1.0;
    }
    Ok([start_rel, end_rel])
}

fn resolve_transfer_environment(
    central_body: &str,
    body_ids: &[&str],
    time_origin_epoch: f64,
    start_epoch_et: f64,
    end_epoch_et: f64,
    ctx: Context<'_>,
) -> LeibnizResult<ResolvedEnvironment> {
    let mut scenario_body_ids = Vec::new();
    for body_id in body_ids
        .iter()
        .copied()
        .chain(std::iter::once(central_body))
    {
        let normalized = body_id.trim().to_ascii_lowercase();
        if scenario_body_ids
            .iter()
            .any(|existing: &BodyId| existing.as_str() == normalized)
        {
            continue;
        }
        scenario_body_ids.push(BodyId::new(normalized)?);
    }

    let scenario = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "ECLIPJ2000",
        Some(time_origin_epoch),
        Some(BodyId::new(central_body.to_ascii_lowercase())?),
        scenario_body_ids,
        Vec::new(),
    )?;
    let resolve_times = resolve_span(start_epoch_et, end_epoch_et, time_origin_epoch)?;
    ctx.resolve_environment(&scenario, &resolve_times)
}

fn build_ephemeris_tables_from_environment(
    environment: &ResolvedEnvironment,
    time_origin_epoch: f64,
    names: &[&str],
    sample_times: &[f64],
) -> LeibnizResult<Vec<BodyEphemerisTable>> {
    names
        .iter()
        .map(|&name| {
            let body = resolved_body_from_environment(environment, name)?;
            let states =
                states_from_environment(environment, time_origin_epoch, name, sample_times)?;
            let mut positions = Vec::with_capacity(states.len() * 3);
            let mut velocities = Vec::with_capacity(states.len() * 3);
            for state in &states {
                positions.extend_from_slice(&state[..3]);
                velocities.extend_from_slice(&state[3..]);
            }
            Ok(BodyEphemerisTable {
                body_id: body.key.clone(),
                mu: body.mu_km3_s2,
                radius_km: body.radius_km,
                soi_radius_km: environment.soi_radius_km_by_name(name).unwrap_or(0.0),
                min_flyby_altitude_km: body.physical.min_flyby_altitude_km,
                times: sample_times.to_vec(),
                positions,
                velocities,
            })
        })
        .collect()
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

fn inertial_ephemeris_state(epoch_et: f64, state: [f64; 6]) -> LeibnizResult<SpacecraftState> {
    SpacecraftState::translational(
        TimeTag::EphemerisTime(epoch_et),
        FrameSpec::physical("ECLIPJ2000"),
        [state[0], state[1], state[2]],
        [state[3], state[4], state[5]],
    )
}

fn translational_state_at_epoch(
    trajectory: &crate::trajectory::Trajectory,
    epoch_et: f64,
    label: &str,
) -> LeibnizResult<SpacecraftState> {
    let relative_time = trajectory_relative_time(trajectory, epoch_et)?;
    trajectory.state_at(relative_time).map_err(|error| {
        LeibnizError::validation(format!(
            "{label} could not materialize a trajectory state at epoch {epoch_et}: {error}"
        ))
    })
}

fn prepare_lambert_body_lookup(
    request: LambertBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedLambertBodyLookup> {
    let central_body = resolve_central_body(
        request.central_body,
        &request.departure_body,
        &request.arrival_body,
        ctx,
    )?;
    let time_origin_epoch = request.departure_et.min(request.arrival_et);
    let environment = resolve_transfer_environment(
        &central_body,
        &[&request.departure_body, &request.arrival_body],
        time_origin_epoch,
        request.departure_et,
        request.arrival_et,
        ctx,
    )?;
    let central = resolved_body_from_environment(&environment, &central_body)?;
    let departure_state = state_from_environment(
        &environment,
        time_origin_epoch,
        &request.departure_body,
        request.departure_et,
    )?;
    let arrival_state = state_from_environment(
        &environment,
        time_origin_epoch,
        &request.arrival_body,
        request.arrival_et,
    )?;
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
        departure_state: inertial_ephemeris_state(request.departure_et, departure_state)?,
        arrival_state: inertial_ephemeris_state(request.arrival_et, arrival_state)?,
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
    let (departure_position, _) = departure_state.translational_components()?;
    let (arrival_position, _) = arrival_state.translational_components()?;
    let lambert_request = LambertRequest::from_spec(LambertSpec {
        r1: departure_position,
        r2: arrival_position,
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
    let central_body = resolve_central_body(
        request.central_body,
        &request.departure_body,
        &request.arrival_body,
        ctx,
    )?;
    let departure_start = *request
        .departure_epochs
        .first()
        .ok_or_else(|| LeibnizError::validation("departure_epochs must be non-empty"))?;
    let arrival_end = *request
        .arrival_epochs
        .last()
        .ok_or_else(|| LeibnizError::validation("arrival_epochs must be non-empty"))?;
    let time_origin_epoch = departure_start.min(arrival_end);
    let environment = resolve_transfer_environment(
        &central_body,
        &[&request.departure_body, &request.arrival_body],
        time_origin_epoch,
        departure_start,
        arrival_end,
        ctx,
    )?;
    let central = resolved_body_from_environment(&environment, &central_body)?;

    Ok(PreparedLambertPorkchopBodyLookup {
        request: LambertPorkchopRequest {
            departure_states: states_from_environment(
                &environment,
                time_origin_epoch,
                &request.departure_body,
                &request.departure_epochs,
            )?,
            arrival_states: states_from_environment(
                &environment,
                time_origin_epoch,
                &request.arrival_body,
                &request.arrival_epochs,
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
    let environment =
        resolve_transfer_environment(&request.body, &[&request.body], 0.0, 0.0, 1.0, ctx)?;
    let body = resolved_body_from_environment(&environment, &request.body)?;
    Ok(PreparedFlybyBodyLookup {
        v_inf_in: request.v_inf_in,
        periapsis_radius_km: request
            .periapsis_radius_km
            .unwrap_or_else(|| body.min_flyby_radius_km()),
        beta: request.beta,
        mu: body.mu_km3_s2,
        body_radius_km: body.radius_km,
    })
}

fn prepare_tisserand_body_lookup(
    request: TisserandBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedTisserandBodyLookup> {
    let central_body = resolve_central_body(
        None,
        request.body_names.first().ok_or_else(|| {
            LeibnizError::validation("Tisserand body lookup requires at least one body")
        })?,
        request.body_names.last().ok_or_else(|| {
            LeibnizError::validation("Tisserand body lookup requires at least one body")
        })?,
        ctx,
    )?;
    let body_name_refs = request
        .body_names
        .iter()
        .map(String::as_str)
        .collect::<Vec<_>>();
    let environment =
        resolve_transfer_environment(&central_body, &body_name_refs, 0.0, 0.0, 1.0, ctx)?;
    let mut body_specs = Vec::with_capacity(request.body_names.len());
    for body_name in request.body_names {
        let body = resolved_body_from_environment(&environment, &body_name)?;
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
    let central_body = request.central_body.clone().unwrap_or_else(|| {
        ctx.bodies().infer_central_body(
            &request.sequence[0],
            request
                .sequence
                .last()
                .expect("validated named-body MGA sequence must be non-empty"),
        )
    });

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

    let environment =
        resolve_transfer_environment(&central_body, &unique_bodies, t_start, t_start, t_end, ctx)?;
    let central = resolved_body_from_environment(&environment, &central_body)?;
    let mu_central = request.mu_central.unwrap_or(central.mu_km3_s2);
    let ephemeris_tables = build_ephemeris_tables_from_environment(
        &environment,
        t_start,
        &unique_bodies,
        &sample_times,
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

    struct BatchOnlySpice;

    impl SpiceBackend for BatchOnlySpice {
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
            Err(crate::errors::LeibnizError::validation(
                "transfer preparation should consume resolved environment providers instead of direct spkezr lookups",
            ))
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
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

            ets.iter()
                .map(|&et| {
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
                })
                .collect()
        }
    }

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn batch_only_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(BatchOnlySpice));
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

        let prepared = TransferService::prepare_with_context(
            TransferRequest::from_spec(spec).unwrap(),
            test_context(),
        )
        .unwrap();
        let result = TransferService::run(prepared).unwrap();
        assert_eq!(result.strategy, TransferStrategyId::ManifoldConnections);
        assert_eq!(result.candidates.len(), 1);
        assert_eq!(result.candidates[0].kind, TransferKind::Ballistic);
        assert_eq!(
            result.candidates[0].source.state.state_layout(),
            StateLayout::Translational6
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

        let prepared = TransferService::prepare_with_context(request, test_context()).expect(
            "named-body Lambert should prepare through the canonical transfer service boundary",
        );
        let result = TransferService::run(prepared)
            .expect("named-body Lambert should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::LambertBodyLookup);
        match result.outcome() {
            TransferOutcome::LambertBodyLookup(payload) => {
                assert_eq!(payload.central_body, "sun");
                assert!(payload.mu.is_finite());
                assert!(payload.solution.v1.iter().all(|value| value.is_finite()));
                let (departure_position, departure_velocity) =
                    payload.departure_state.translational_components().unwrap();
                let (arrival_position, arrival_velocity) =
                    payload.arrival_state.translational_components().unwrap();
                assert_eq!(
                    payload.departure_state.state_layout(),
                    StateLayout::Translational6
                );
                assert_eq!(
                    payload.arrival_state.state_layout(),
                    StateLayout::Translational6
                );
                assert!(
                    payload
                        .departure_state
                        .to_state_vector()
                        .iter()
                        .all(|value| value.is_finite())
                );
                assert!(
                    payload
                        .arrival_state
                        .to_state_vector()
                        .iter()
                        .all(|value| value.is_finite())
                );
                assert_eq!(departure_position.len(), 3);
                assert_eq!(departure_velocity.len(), 3);
                assert_eq!(arrival_position.len(), 3);
                assert_eq!(arrival_velocity.len(), 3);
            }
            other => panic!("expected named-body Lambert outcome, got {other:?}"),
        }
    }

    #[test]
    fn dispatches_named_body_lambert_through_resolved_environment_handles() {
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

        let prepared = TransferService::prepare_with_context(request, batch_only_context())
            .expect("named-body Lambert should prepare through resolved-environment handles");
        let result = TransferService::run(prepared)
            .expect("named-body Lambert should materialize departure and arrival states from the resolved environment");

        assert_eq!(result.strategy, TransferStrategyId::LambertBodyLookup);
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

        let prepared = TransferService::prepare_with_context(request, test_context())
            .expect("trajectory-backed Lambert should prepare through the canonical transfer service boundary");
        let result = TransferService::run(prepared)
            .expect("trajectory-backed Lambert should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::LambertTrajectoryLookup);
        match result.outcome() {
            TransferOutcome::LambertTrajectoryLookup(payload) => {
                assert!(payload.mu.is_finite());
                let (departure_position, _) =
                    payload.departure_state.translational_components().unwrap();
                let (arrival_position, _) =
                    payload.arrival_state.translational_components().unwrap();
                assert_eq!(departure_position, [100_000.0, 5_000.0, 0.0]);
                assert_eq!(arrival_position, [10_000.0, 193_200.0, 0.0]);
            }
            other => panic!("expected trajectory-backed Lambert outcome, got {other:?}"),
        }
    }
}
