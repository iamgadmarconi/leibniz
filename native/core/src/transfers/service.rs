use std::collections::HashMap;

use super::{
    flyby::unpowered_flyby,
    lambert::{
        LambertPorkchopRequest, LambertRequest, LambertService, LambertSpec, solve_porkchop,
    },
    manifold::run_manifold_connections,
    mga::{
        BodyEphemerisTable, EnumerationConfig, MgaAlgorithmOptions, MgaConstraintDefinition,
        MgaOptimizeOptions, MgaProblemDefinition, MgaVariableBounds, SequenceSpec,
        enumerate_sequences, optimize_problem_with_provider, propagation::sample_two_body_segment,
    },
    request::{
        FlybyBodyLookupRequest, LambertBodyLookupRequest, LambertPorkchopBodyLookupRequest,
        LambertTrajectoryLookupRequest, MgaNamedSequenceRequest, MgaPropagationLegRequest,
        MgaSequenceEnumerationRequest, MgaSolutionPropagationRequest, PreparedTransferRequest,
        TisserandBodyLookupRequest, TransferRequest,
    },
    tisserand::{TisserandBodySpec, compute_multi_body_grids},
    types::{NamedTrajectory, TransferResult},
};
use crate::{
    context::Context,
    dynamics::{
        context::{StateLayout, UnitSystem},
        providers::ResolvedEnvironment,
    },
    errors::{LeibnizError, LeibnizResult},
    frames::Frame,
    scenario::{BodyId, DynamicsSpec, ScenarioSpec},
    spacecraft::{FrameSpec, SpacecraftState, TimeTag},
    trajectory::{Trajectory, TrajectoryMetadata},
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
            PreparedTransferRequest::MgaSequenceEnumeration(request) => {
                PreparedTransferStrategy::MgaSequenceEnumeration(prepare_mga_sequence_enumeration(
                    request, ctx,
                )?)
            }
            PreparedTransferRequest::MgaNamedSequence(request) => {
                PreparedTransferStrategy::MgaNamedSequence(prepare_mga_named_sequence(
                    request, ctx,
                )?)
            }
            PreparedTransferRequest::MgaSolutionPropagation(request) => {
                PreparedTransferStrategy::MgaSolutionPropagation(prepare_mga_solution_propagation(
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
    MgaSequenceEnumeration(PreparedMgaSequenceEnumeration),
    MgaNamedSequence(PreparedMgaNamedSequence),
    MgaSolutionPropagation(PreparedMgaSolutionPropagation),
}

fn propagate_mga_leg_data(
    launch_epoch: f64,
    legs: &[MgaPropagationLegRequest],
    samples_per_leg: usize,
    mu_central: f64,
) -> LeibnizResult<(Vec<f64>, Vec<[f64; 6]>)> {
    let mut all_times = Vec::<f64>::new();
    let mut all_states = Vec::<[f64; 6]>::new();

    for leg in legs {
        let pre_dt = leg
            .dsm_epoch
            .map(|epoch| (epoch - leg.departure_epoch).max(0.0))
            .unwrap_or(0.0);
        let post_dt = leg
            .dsm_epoch
            .map(|epoch| (leg.arrival_epoch - epoch).max(0.0))
            .unwrap_or(0.0);
        let total_dt = (leg.arrival_epoch - leg.departure_epoch).max(0.0);

        if let (Some(dsm_epoch), Some(dsm_state_post)) = (leg.dsm_epoch, leg.dsm_state_post) {
            let pre_samples = if total_dt > 0.0 {
                (((samples_per_leg as f64) * (pre_dt / total_dt)).round() as usize).max(2)
            } else {
                2
            };
            let post_samples = (samples_per_leg - pre_samples + 1).max(2);

            for (state0, dt, segment_start, n_samples) in [
                (
                    leg.departure_state,
                    pre_dt,
                    leg.departure_epoch,
                    pre_samples,
                ),
                (dsm_state_post, post_dt, dsm_epoch, post_samples),
            ] {
                if dt <= 0.0 {
                    continue;
                }
                let (times, states) = sample_two_body_segment(state0, dt, mu_central, n_samples)?;
                append_segment_samples(
                    &mut all_times,
                    &mut all_states,
                    launch_epoch,
                    segment_start,
                    &times,
                    &states,
                );
            }
        } else {
            let (times, states) = sample_two_body_segment(
                leg.departure_state,
                total_dt,
                mu_central,
                samples_per_leg,
            )?;
            append_segment_samples(
                &mut all_times,
                &mut all_states,
                launch_epoch,
                leg.departure_epoch,
                &times,
                &states,
            );
        }
    }

    Ok((all_times, all_states))
}

fn append_segment_samples(
    all_times: &mut Vec<f64>,
    all_states: &mut Vec<[f64; 6]>,
    launch_epoch: f64,
    segment_start: f64,
    local_times: &[f64],
    states: &[[f64; 6]],
) {
    for (sample_idx, (t_local, state)) in local_times.iter().zip(states.iter()).enumerate() {
        let absolute_offset = segment_start - launch_epoch + *t_local;
        if sample_idx == 0
            && all_times
                .last()
                .is_some_and(|last| (absolute_offset - *last).abs() < 1.0e-9)
        {
            continue;
        }
        all_times.push(absolute_offset);
        all_states.push(*state);
    }
}

fn make_translational_trajectory(
    times: Vec<f64>,
    states_flat: Vec<f64>,
    central_body: &str,
    epoch_et: f64,
) -> LeibnizResult<Trajectory> {
    Trajectory::new(
        times,
        states_flat,
        6,
        Frame::body_j2000(central_body),
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: Some(epoch_et),
            state_layout: StateLayout::Translational6,
            accepted_steps: 0,
            rejected_steps: 0,
        },
        None,
    )
}

fn materialize_body_ephemeris(
    environment: &ResolvedEnvironment,
    time_origin_epoch: f64,
    central_body: &str,
    sequence: &[String],
    sample_times: &[f64],
    launch_epoch: f64,
) -> LeibnizResult<Vec<NamedTrajectory>> {
    let absolute_epochs = sample_times
        .iter()
        .map(|offset| launch_epoch + *offset)
        .collect::<Vec<_>>();
    let mut render_bodies = Vec::<String>::new();
    for body in std::iter::once(central_body).chain(
        sequence
            .iter()
            .map(String::as_str)
            .filter(|body| *body != "custom_target"),
    ) {
        if !render_bodies.iter().any(|existing| existing == body) {
            render_bodies.push(body.to_string());
        }
    }

    render_bodies
        .into_iter()
        .map(|body| {
            let states_flat =
                states_from_environment(environment, time_origin_epoch, &body, &absolute_epochs)?
                    .into_iter()
                    .flat_map(|state| state.into_iter())
                    .collect::<Vec<_>>();
            Ok(NamedTrajectory {
                body_id: body,
                trajectory: make_translational_trajectory(
                    sample_times.to_vec(),
                    states_flat,
                    central_body,
                    launch_epoch,
                )?,
            })
        })
        .collect()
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

#[derive(Debug)]
struct PreparedMgaSequenceEnumeration {
    departure_body: String,
    arrival_body: String,
    flyby_candidates: Vec<String>,
    max_flybys: usize,
    allow_resonant: bool,
    unique_bodies: Vec<String>,
    config: EnumerationConfig,
}

#[derive(Clone)]
struct PreparedMgaNamedSequence {
    problem: MgaProblemDefinition,
    algorithm: MgaAlgorithmOptions,
    sequence_body_ids: Vec<String>,
    central_body: String,
    mu: f64,
}

#[derive(Clone)]
struct PreparedMgaSolutionPropagation {
    legs: Vec<MgaPropagationLegRequest>,
    sequence_body_ids: Vec<String>,
    launch_epoch: f64,
    total_tof_days: f64,
    samples_per_leg: usize,
    central_body: String,
    mu: f64,
    environment: ResolvedEnvironment,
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
            PreparedTransferStrategy::MgaSequenceEnumeration(prepared) => {
                let sequences = enumerate_sequences(&prepared.config)
                    .into_iter()
                    .map(|sequence| {
                        sequence
                            .body_indices
                            .into_iter()
                            .map(|index| prepared.unique_bodies[index].clone())
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                Ok(TransferResult::with_mga_sequence_enumeration(
                    prepared.departure_body,
                    prepared.arrival_body,
                    prepared.flyby_candidates,
                    prepared.max_flybys,
                    prepared.allow_resonant,
                    sequences,
                ))
            }
            PreparedTransferStrategy::MgaNamedSequence(prepared) => {
                Ok(TransferResult::with_mga_named_sequence(
                    optimize_problem_with_provider(&prepared.problem, &prepared.algorithm),
                    prepared.sequence_body_ids,
                    prepared.central_body,
                    prepared.mu,
                ))
            }
            PreparedTransferStrategy::MgaSolutionPropagation(prepared) => {
                let (all_times, all_states) = propagate_mga_leg_data(
                    prepared.launch_epoch,
                    &prepared.legs,
                    prepared.samples_per_leg,
                    prepared.mu,
                )?;
                let trajectory = make_translational_trajectory(
                    all_times.clone(),
                    all_states
                        .iter()
                        .flat_map(|state| state.iter().copied())
                        .collect::<Vec<_>>(),
                    &prepared.central_body,
                    prepared.launch_epoch,
                )?;
                let body_ephemeris = materialize_body_ephemeris(
                    &prepared.environment,
                    prepared.launch_epoch,
                    &prepared.central_body,
                    &prepared.sequence_body_ids,
                    &all_times,
                    prepared.launch_epoch,
                )?;
                Ok(TransferResult::with_mga_solution_propagation(
                    trajectory,
                    body_ephemeris,
                    prepared.sequence_body_ids,
                    prepared.launch_epoch,
                    prepared.total_tof_days,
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

fn build_transfer_scenario(
    central_body: &str,
    body_ids: &[&str],
    time_origin_epoch: f64,
) -> LeibnizResult<crate::validation::Validated<ScenarioSpec>> {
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

    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "ECLIPJ2000",
        Some(time_origin_epoch),
        Some(BodyId::new(central_body.to_ascii_lowercase())?),
        scenario_body_ids,
        Vec::new(),
    )
}

fn resolve_transfer_environment(
    scenario: &crate::validation::Validated<ScenarioSpec>,
    start_epoch_et: f64,
    end_epoch_et: f64,
    ctx: Context<'_>,
) -> LeibnizResult<ResolvedEnvironment> {
    let time_origin_epoch = scenario.epoch_et().ok_or_else(|| {
        LeibnizError::validation("transfer environment resolution requires scenario epoch_et")
    })?;
    let resolve_times = resolve_span(start_epoch_et, end_epoch_et, time_origin_epoch)?;
    ctx.resolve_environment(scenario.as_ref(), &resolve_times)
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
    let scenario = build_transfer_scenario(
        &central_body,
        &[&request.departure_body, &request.arrival_body],
        time_origin_epoch,
    )?;
    let environment =
        resolve_transfer_environment(&scenario, request.departure_et, request.arrival_et, ctx)?;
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
    let scenario = build_transfer_scenario(
        &central_body,
        &[&request.departure_body, &request.arrival_body],
        time_origin_epoch,
    )?;
    let environment = resolve_transfer_environment(&scenario, departure_start, arrival_end, ctx)?;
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
    let scenario = build_transfer_scenario(&request.body, &[&request.body], 0.0)?;
    let environment = resolve_transfer_environment(&scenario, 0.0, 1.0, ctx)?;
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
    let scenario = build_transfer_scenario(&central_body, &body_name_refs, 0.0)?;
    let environment = resolve_transfer_environment(&scenario, 0.0, 1.0, ctx)?;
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

fn prepare_mga_sequence_enumeration(
    request: MgaSequenceEnumerationRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedMgaSequenceEnumeration> {
    let registry = ctx.bodies();
    for body in std::iter::once(request.departure_body.as_str())
        .chain(std::iter::once(request.arrival_body.as_str()))
        .chain(request.flyby_candidates.iter().map(String::as_str))
    {
        registry.get(body).ok_or_else(|| {
            LeibnizError::validation(format!("body '{body}' not found in registry"))
        })?;
    }

    let mut unique_bodies = Vec::new();
    let mut body_indices = HashMap::new();
    for body in std::iter::once(&request.departure_body)
        .chain(std::iter::once(&request.arrival_body))
        .chain(request.flyby_candidates.iter())
    {
        if !body_indices.contains_key(body) {
            let index = unique_bodies.len();
            unique_bodies.push(body.clone());
            body_indices.insert(body.clone(), index);
        }
    }

    let config = EnumerationConfig {
        departure_idx: *body_indices
            .get(&request.departure_body)
            .expect("departure body must be indexed"),
        arrival_idx: *body_indices
            .get(&request.arrival_body)
            .expect("arrival body must be indexed"),
        flyby_candidates: request
            .flyby_candidates
            .iter()
            .map(|body| {
                body_indices
                    .get(body)
                    .copied()
                    .expect("validated flyby candidate must be indexed")
            })
            .collect(),
        max_flybys: request.max_flybys,
        allow_resonant: request.allow_resonant,
    };

    Ok(PreparedMgaSequenceEnumeration {
        departure_body: request.departure_body,
        arrival_body: request.arrival_body,
        flyby_candidates: request.flyby_candidates,
        max_flybys: request.max_flybys,
        allow_resonant: request.allow_resonant,
        unique_bodies,
        config,
    })
}

fn seconds_bounds_from_days(bounds_days: [f64; 2]) -> [f64; 2] {
    [bounds_days[0] * 86_400.0, bounds_days[1] * 86_400.0]
}

fn sequence_from_propagation_legs(legs: &[MgaPropagationLegRequest]) -> Vec<String> {
    std::iter::once(legs[0].departure_body.clone())
        .chain(legs.iter().map(|leg| leg.arrival_body.clone()))
        .collect()
}

fn prepare_mga_solution_propagation(
    request: MgaSolutionPropagationRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedMgaSolutionPropagation> {
    let sequence_body_ids = sequence_from_propagation_legs(&request.legs);
    let central_body = request.central_body.clone().unwrap_or_else(|| {
        ctx.bodies().infer_central_body(
            sequence_body_ids
                .first()
                .map(String::as_str)
                .unwrap_or("sun"),
            sequence_body_ids
                .last()
                .map(String::as_str)
                .unwrap_or("sun"),
        )
    });
    let end_epoch = request
        .legs
        .iter()
        .map(|leg| leg.arrival_epoch)
        .fold(request.launch_epoch, f64::max);

    let mut unique_bodies = Vec::<&str>::new();
    for body in sequence_body_ids
        .iter()
        .map(String::as_str)
        .filter(|body| *body != "custom_target")
    {
        if !unique_bodies.contains(&body) {
            unique_bodies.push(body);
        }
    }

    let scenario = build_transfer_scenario(&central_body, &unique_bodies, request.launch_epoch)?;
    let environment =
        resolve_transfer_environment(&scenario, request.launch_epoch, end_epoch, ctx)?;
    let central = resolved_body_from_environment(&environment, &central_body)?;
    let mu = request.mu_central.unwrap_or(central.mu_km3_s2);

    Ok(PreparedMgaSolutionPropagation {
        legs: request.legs,
        sequence_body_ids,
        launch_epoch: request.launch_epoch,
        total_tof_days: request.total_tof_days,
        samples_per_leg: request.samples_per_leg.max(20),
        central_body,
        mu,
        environment,
    })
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

    let scenario = build_transfer_scenario(&central_body, &unique_bodies, t_start)?;
    let environment = resolve_transfer_environment(&scenario, t_start, t_end, ctx)?;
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
        frames::Frame,
        poincare::synodic::SynodicDetectionSpec,
        spice::SpiceBackend,
        trajectory::{Trajectory, TrajectoryMetadata},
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

    #[test]
    fn dispatches_mga_sequence_enumeration_through_transfer_service() {
        let request = TransferRequest::from_spec(TransferSpec::mga_sequence_enumeration(
            "earth".into(),
            "mars".into(),
            vec!["venus".into()],
            1,
            false,
        ))
        .expect("named-body MGA enumeration should validate");

        let prepared = TransferService::prepare_with_context(request, test_context())
            .expect("named-body MGA enumeration should prepare through the transfer service");
        let result = TransferService::run(prepared)
            .expect("named-body MGA enumeration should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::MgaSequenceEnumeration);
        match result.outcome() {
            TransferOutcome::MgaSequenceEnumeration(payload) => {
                assert_eq!(payload.departure_body, "earth");
                assert_eq!(payload.arrival_body, "mars");
                assert_eq!(payload.flyby_candidates, vec!["venus".to_string()]);
                assert_eq!(payload.count, 2);
                assert_eq!(
                    payload.sequences,
                    vec![
                        vec!["earth".to_string(), "mars".to_string()],
                        vec!["earth".to_string(), "venus".to_string(), "mars".to_string()],
                    ]
                );
            }
            other => panic!("expected MGA enumeration outcome, got {other:?}"),
        }
    }

    #[test]
    fn dispatches_mga_solution_propagation_through_transfer_service() {
        let request = TransferRequest::from_spec(TransferSpec::mga_solution_propagation(
            vec![crate::transfers::MgaPropagationLegSpec {
                departure_body: "earth".into(),
                arrival_body: "mars".into(),
                departure_epoch: 0.0,
                arrival_epoch: 86_400.0,
                dsm_epoch: None,
                departure_state: [100_000.0, 5_000.0, 0.0, 0.0, 30.0, 0.0],
                dsm_state_post: None,
            }],
            0.0,
            1.0,
            None,
            None,
            32,
        ))
        .expect("MGA propagation request should validate");

        let prepared = TransferService::prepare_with_context(request, test_context())
            .expect("MGA propagation should prepare through the transfer service");
        let result = TransferService::run(prepared)
            .expect("MGA propagation should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::MgaSolutionPropagation);
        match result.outcome() {
            TransferOutcome::MgaSolutionPropagation(payload) => {
                assert_eq!(
                    payload.sequence_body_ids,
                    vec!["earth".to_string(), "mars".to_string()]
                );
                assert_eq!(payload.central_body, "sun");
                assert!(payload.mu.is_finite());
                assert_eq!(payload.trajectory.metadata().epoch_et, Some(0.0));
                assert!(
                    payload
                        .body_ephemeris
                        .iter()
                        .any(|entry| entry.body_id == "sun"),
                    "native transfer propagation should materialize central-body ephemeris"
                );
                assert!(
                    payload
                        .body_ephemeris
                        .iter()
                        .any(|entry| entry.body_id == "earth"),
                    "native transfer propagation should materialize departure-body ephemeris"
                );
                assert!(
                    payload
                        .body_ephemeris
                        .iter()
                        .any(|entry| entry.body_id == "mars"),
                    "native transfer propagation should materialize arrival-body ephemeris"
                );
            }
            other => panic!("expected MGA propagation outcome, got {other:?}"),
        }
    }
}
