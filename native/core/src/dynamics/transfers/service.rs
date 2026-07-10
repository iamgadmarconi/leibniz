use std::{collections::HashMap, sync::Arc};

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
        LambertPropagationBodyLookupRequest, LambertTrajectoryLookupRequest,
        MgaNamedSequenceRequest, MgaSequenceEnumerationRequest, MgaSolutionPropagationRequest,
        PreparedTransferRequest, TisserandBodyLookupRequest, TransferRequest,
    },
    tisserand::{TisserandBodySpec, compute_multi_body_grids},
    types::{
        MgaTransferLeg, MgaTransferSolution, NamedTrajectory, TRANSFER_FRAME_NAME, TransferResult,
    },
};
use crate::{
    dynamics::{
        dynamics::{
            context::{StateLayout, UnitSystem},
            providers::EnvironmentQuery,
        },
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{bodies::BodyRegistryKey, frames::Frame},
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{FrameSpec, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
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
            PreparedTransferRequest::LambertPropagationBodyLookup(request) => {
                PreparedTransferStrategy::LambertPropagationBodyLookup(
                    prepare_lambert_propagation_body_lookup(request, ctx)?,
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
    LambertPropagationBodyLookup(PreparedLambertPropagationBodyLookup),
    FlybyBodyLookup(PreparedFlybyBodyLookup),
    TisserandBodyLookup(PreparedTisserandBodyLookup),
    MgaSequenceEnumeration(PreparedMgaSequenceEnumeration),
    MgaNamedSequence(PreparedMgaNamedSequence),
    MgaSolutionPropagation(PreparedMgaSolutionPropagation),
}

fn propagate_mga_leg_data(
    launch_epoch: f64,
    legs: &[MgaTransferLeg],
    samples_per_leg: usize,
    mu_central: f64,
) -> LeibnizResult<(Vec<f64>, Vec<[f64; 6]>)> {
    let mut all_times = Vec::<f64>::new();
    let mut all_states = Vec::<[f64; 6]>::new();

    for leg in legs {
        let departure_state =
            translational_state_vector(&leg.departure_state, "MGA propagation departure_state")?;
        let pre_dt = leg
            .dsm_epoch
            .map(|epoch| (epoch - leg.departure_epoch).max(0.0))
            .unwrap_or(0.0);
        let post_dt = leg
            .dsm_epoch
            .map(|epoch| (leg.arrival_epoch - epoch).max(0.0))
            .unwrap_or(0.0);
        let total_dt = (leg.arrival_epoch - leg.departure_epoch).max(0.0);

        if let (Some(dsm_epoch), Some(dsm_state_post)) =
            (leg.dsm_epoch, leg.dsm_state_post.as_ref())
        {
            let dsm_state_post =
                translational_state_vector(dsm_state_post, "MGA propagation dsm_state_post")?;
            let pre_samples = if total_dt > 0.0 {
                (((samples_per_leg as f64) * (pre_dt / total_dt)).round() as usize).max(2)
            } else {
                2
            };
            let post_samples = (samples_per_leg - pre_samples + 1).max(2);

            for (state0, dt, segment_start, segment_end, n_samples) in [
                (
                    departure_state,
                    pre_dt,
                    leg.departure_epoch,
                    dsm_epoch,
                    pre_samples,
                ),
                (
                    dsm_state_post,
                    post_dt,
                    dsm_epoch,
                    leg.arrival_epoch,
                    post_samples,
                ),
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
                    segment_end,
                    &times,
                    &states,
                );
            }
        } else {
            let (times, states) =
                sample_two_body_segment(departure_state, total_dt, mu_central, samples_per_leg)?;
            append_segment_samples(
                &mut all_times,
                &mut all_states,
                launch_epoch,
                leg.departure_epoch,
                leg.arrival_epoch,
                &times,
                &states,
            );
        }
    }

    Ok((all_times, all_states))
}

fn translational_state_vector(state: &SpacecraftState, label: &str) -> LeibnizResult<[f64; 6]> {
    let (position, velocity) = state.translational_components().map_err(|error| {
        LeibnizError::validation(format!("{label} must be translational: {error}"))
    })?;
    Ok([
        position[0],
        position[1],
        position[2],
        velocity[0],
        velocity[1],
        velocity[2],
    ])
}

fn append_segment_samples(
    all_times: &mut Vec<f64>,
    all_states: &mut Vec<[f64; 6]>,
    launch_epoch: f64,
    segment_start: f64,
    segment_end: f64,
    local_times: &[f64],
    states: &[[f64; 6]],
) {
    for (sample_idx, (t_local, state)) in local_times.iter().zip(states.iter()).enumerate() {
        let absolute_offset = if sample_idx + 1 == local_times.len() {
            segment_end - launch_epoch
        } else {
            segment_start - launch_epoch + *t_local
        };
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
    central_body: &BodyRegistryKey,
    epoch_et: f64,
) -> LeibnizResult<Trajectory> {
    // Transfer states are computed in the ecliptic transfer convention frame
    // (TRANSFER_FRAME_NAME); tagging the trajectory with equatorial J2000 axes
    // would silently misrotate any downstream frame conversion.
    Trajectory::new(
        times,
        states_flat,
        6,
        Frame::body_eclipj2000(central_body),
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

fn materialize_body_ephemeris<E>(
    environment: &E,
    time_origin_epoch: f64,
    central_body: &BodyRegistryKey,
    sequence: &[BodyRegistryKey],
    sample_times: &[f64],
    launch_epoch: f64,
) -> LeibnizResult<Vec<NamedTrajectory>>
where
    E: EnvironmentQuery + ?Sized,
{
    let launch_time = launch_epoch - time_origin_epoch;
    let provider_times = if launch_epoch == time_origin_epoch {
        sample_times.to_vec()
    } else {
        sample_times
            .iter()
            .map(|offset| launch_time + *offset)
            .collect::<Vec<_>>()
    };
    let mut render_bodies = Vec::<BodyRegistryKey>::new();
    for body in std::iter::once(central_body).chain(sequence.iter()) {
        if !render_bodies.iter().any(|existing| existing == body) {
            render_bodies.push(body.clone());
        }
    }

    render_bodies
        .into_iter()
        .map(|body| {
            let provider = environment.body_provider(&body).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "body '{body}' is missing a resolved ephemeris provider"
                ))
            })?;
            let states_flat = provider_times
                .iter()
                .enumerate()
                .map(|(sample_index, time)| {
                    provider.try_state_at(*time).map_err(|error| {
                        LeibnizError::runtime(format!(
                            "transfer body '{body}' ephemeris sample {sample_index} at provider time {time} failed (launch epoch {launch_epoch}, environment origin {time_origin_epoch}): {error}"
                        ))
                    })
                })
                .collect::<LeibnizResult<Vec<_>>>()?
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

fn exact_body_ephemeris<E>(
    environment: &E,
    scenario: &Validated<ScenarioSpec>,
    central_body: &BodyRegistryKey,
    body_ids: &[BodyRegistryKey],
    sample_times: &[f64],
    launch_epoch: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<Vec<NamedTrajectory>>
where
    E: EnvironmentQuery + ?Sized,
{
    let absolute_epochs = sample_times
        .iter()
        .map(|offset| launch_epoch + *offset)
        .collect::<Vec<_>>();
    let mut render_bodies = Vec::<BodyRegistryKey>::new();
    for body in std::iter::once(central_body).chain(body_ids.iter()) {
        if !render_bodies.iter().any(|existing| existing == body) {
            render_bodies.push(body.clone());
        }
    }

    render_bodies
        .into_iter()
        .map(|body| {
            let states_flat =
                exact_body_states(environment, scenario, &body, &absolute_epochs, ctx)?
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

fn transfer_arc_sample_times(tof_seconds: f64, samples_per_arc: usize) -> Vec<f64> {
    let samples = samples_per_arc.max(2);
    let step = tof_seconds / (samples - 1) as f64;
    (0..samples).map(|index| index as f64 * step).collect()
}

fn scenario_central_body(scenario: &Validated<ScenarioSpec>) -> LeibnizResult<&BodyRegistryKey> {
    scenario
        .central_body()
        .ok_or_else(|| LeibnizError::validation("transfer scenario requires central_body"))
}

#[derive(Debug)]
struct PreparedLambertBodyLookup {
    request: LambertRequest,
    central_body: BodyRegistryKey,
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
    central_body: BodyRegistryKey,
    mu: f64,
}

#[derive(Clone)]
struct PreparedLambertPropagationBodyLookup {
    request: LambertRequest,
    central_body: BodyRegistryKey,
    mu: f64,
    departure_body: BodyRegistryKey,
    arrival_body: BodyRegistryKey,
    departure_et: f64,
    arrival_et: f64,
    samples_per_arc: usize,
    /// Spacecraft state at the departure body at `departure_et` (the position
    /// component anchors the Lambert arc; the velocity component is the body's
    /// heliocentric velocity, used downstream for `v_inf_departure`).
    departure_state: SpacecraftState,
    arrival_state: SpacecraftState,
    body_ephemeris: Vec<NamedTrajectory>,
}

impl std::fmt::Debug for PreparedLambertPropagationBodyLookup {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedLambertPropagationBodyLookup")
            .field("central_body", &self.central_body)
            .field("departure_body", &self.departure_body)
            .field("arrival_body", &self.arrival_body)
            .field("samples_per_arc", &self.samples_per_arc)
            .finish()
    }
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
    departure_body: BodyRegistryKey,
    arrival_body: BodyRegistryKey,
    flyby_candidates: Vec<BodyRegistryKey>,
    max_flybys: usize,
    allow_resonant: bool,
    unique_bodies: Vec<BodyRegistryKey>,
    config: EnumerationConfig,
}

#[derive(Clone)]
struct PreparedMgaNamedSequence {
    problem: MgaProblemDefinition,
    algorithm: MgaAlgorithmOptions,
    sequence_body_ids: Vec<BodyRegistryKey>,
    central_body: BodyRegistryKey,
    mu: f64,
    trajectory_model: super::mga::MgaTrajectoryModel,
    mission_mode: super::mga::MgaMissionMode,
}

#[derive(Clone)]
struct PreparedMgaSolutionPropagation {
    solution: MgaTransferSolution,
    samples_per_leg: usize,
    environment: Arc<dyn EnvironmentQuery>,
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
            PreparedTransferStrategy::LambertPropagationBodyLookup(prepared) => {
                let PreparedLambertPropagationBodyLookup {
                    request,
                    central_body,
                    mu,
                    departure_body,
                    arrival_body,
                    departure_et,
                    arrival_et,
                    samples_per_arc,
                    departure_state,
                    arrival_state,
                    body_ephemeris,
                } = prepared;

                let solution = LambertService::solve(request)?;
                let transfer_velocity = solution.v1();
                let (departure_position, _) = departure_state.translational_components()?;
                let state0 = [
                    departure_position[0],
                    departure_position[1],
                    departure_position[2],
                    transfer_velocity[0],
                    transfer_velocity[1],
                    transfer_velocity[2],
                ];
                let tof_seconds = arrival_et - departure_et;
                let (sample_times, sample_states) =
                    sample_two_body_segment(state0, tof_seconds, mu, samples_per_arc)?;
                let states_flat = sample_states
                    .iter()
                    .flat_map(|state| state.iter().copied())
                    .collect::<Vec<_>>();
                let trajectory = make_translational_trajectory(
                    sample_times.clone(),
                    states_flat,
                    &central_body,
                    departure_et,
                )?;
                Ok(TransferResult::with_lambert_propagation_body_lookup(
                    solution,
                    central_body,
                    mu,
                    departure_body,
                    arrival_body,
                    departure_et,
                    arrival_et,
                    departure_state,
                    arrival_state,
                    trajectory,
                    body_ephemeris,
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
                )?),
            ),
            PreparedTransferStrategy::MgaSequenceEnumeration(prepared) => {
                let sequences = enumerate_sequences(&prepared.config)?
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
                let optimization =
                    optimize_problem_with_provider(&prepared.problem, &prepared.algorithm)?;
                let solutions = super::mga::to_transfer_solutions(
                    &optimization,
                    &prepared.sequence_body_ids,
                    &prepared.central_body,
                    prepared.mu,
                )?;
                TransferResult::with_mga_named_sequence(
                    solutions,
                    prepared.sequence_body_ids,
                    prepared.central_body,
                    prepared.mu,
                    prepared.trajectory_model,
                    prepared.mission_mode,
                    optimization.algorithm_used.clone(),
                    optimization.f_evals,
                    optimization.family_assignments_considered,
                    optimization.termination,
                    optimization.mbh_outer_termination,
                    optimization.mbh_incumbent_termination,
                )
            }
            PreparedTransferStrategy::MgaSolutionPropagation(prepared) => {
                let (all_times, all_states) = propagate_mga_leg_data(
                    prepared.solution.launch_epoch,
                    &prepared.solution.legs,
                    prepared.samples_per_leg,
                    prepared.solution.mu,
                )?;
                let trajectory = make_translational_trajectory(
                    all_times.clone(),
                    all_states
                        .iter()
                        .flat_map(|state| state.iter().copied())
                        .collect::<Vec<_>>(),
                    &prepared.solution.central_body,
                    prepared.solution.launch_epoch,
                )?;
                let body_ephemeris = materialize_body_ephemeris(
                    prepared.environment.as_ref(),
                    prepared.solution.launch_epoch,
                    &prepared.solution.central_body,
                    &prepared.solution.sequence_body_ids,
                    &all_times,
                    prepared.solution.launch_epoch,
                )?;
                Ok(TransferResult::with_mga_solution_propagation(
                    trajectory,
                    body_ephemeris,
                    prepared.solution.sequence_body_ids,
                    prepared.solution.launch_epoch,
                    prepared.solution.total_tof_days,
                    prepared.solution.central_body,
                    prepared.solution.mu,
                ))
            }
        }
    }
}

fn resolved_body_from_environment<'a, E>(
    environment: &'a E,
    body_id: &BodyRegistryKey,
) -> LeibnizResult<&'a crate::environment::bodies::CelestialBody>
where
    E: EnvironmentQuery + ?Sized,
{
    environment.resolved_body(body_id).ok_or_else(|| {
        LeibnizError::validation(format!(
            "body '{body_id}' is missing resolved environment metadata"
        ))
    })
}

fn exact_body_states<E>(
    environment: &E,
    scenario: &Validated<ScenarioSpec>,
    body_id: &BodyRegistryKey,
    epochs: &[f64],
    ctx: &Context<'_>,
) -> LeibnizResult<Vec<[f64; 6]>>
where
    E: EnvironmentQuery + ?Sized,
{
    let central_body_id = scenario_central_body(scenario)?;
    let body = resolved_body_from_environment(environment, body_id)?;
    let central_body = resolved_body_from_environment(environment, central_body_id)?;

    // Environment providers intentionally interpolate sampled positions for
    // propagation. Transfer metrics also need the ephemeris source's exact
    // velocity, so evaluate all six components at the requested epochs.
    body.states_at(epochs, central_body, scenario.frame(), ctx)
}

fn exact_body_state<E>(
    environment: &E,
    scenario: &Validated<ScenarioSpec>,
    body_id: &BodyRegistryKey,
    epoch: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<[f64; 6]>
where
    E: EnvironmentQuery + ?Sized,
{
    exact_body_states(environment, scenario, body_id, &[epoch], ctx)?
        .into_iter()
        .next()
        .ok_or_else(|| LeibnizError::runtime("body ephemeris returned no state for one epoch"))
}

fn state_from_environment<E>(
    environment: &E,
    time_origin_epoch: f64,
    body_id: &BodyRegistryKey,
    epoch_et: f64,
) -> LeibnizResult<[f64; 6]>
where
    E: EnvironmentQuery + ?Sized,
{
    let provider = environment.body_provider(body_id).ok_or_else(|| {
        LeibnizError::validation(format!(
            "body '{body_id}' is missing a resolved ephemeris provider"
        ))
    })?;
    provider.try_state_at(epoch_et - time_origin_epoch)
}

fn states_from_environment<E>(
    environment: &E,
    time_origin_epoch: f64,
    body_id: &BodyRegistryKey,
    epochs: &[f64],
) -> LeibnizResult<Vec<[f64; 6]>>
where
    E: EnvironmentQuery + ?Sized,
{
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
    scenario: &crate::runtime::validation::Validated<ScenarioSpec>,
    start_epoch_et: f64,
    end_epoch_et: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<Arc<dyn EnvironmentQuery>> {
    let time_origin_epoch = scenario.epoch_et().ok_or_else(|| {
        LeibnizError::validation("transfer environment resolution requires scenario epoch_et")
    })?;
    let resolve_times = resolve_span(start_epoch_et, end_epoch_et, time_origin_epoch)?;
    let environment = ctx.resolve_environment(scenario.as_ref(), &resolve_times)?;
    Ok(Arc::new(environment))
}

fn build_ephemeris_tables_from_environment<E>(
    environment: &E,
    time_origin_epoch: f64,
    names: &[BodyRegistryKey],
    sample_times: &[f64],
) -> LeibnizResult<Vec<BodyEphemerisTable>>
where
    E: EnvironmentQuery + ?Sized,
{
    names
        .iter()
        .map(|name| {
            let body = resolved_body_from_environment(environment, name)?;
            let states =
                states_from_environment(environment, time_origin_epoch, name, sample_times)?;
            let mut positions = Vec::with_capacity(states.len() * 3);
            let mut velocities = Vec::with_capacity(states.len() * 3);
            for state in &states {
                positions.extend_from_slice(&state[..3]);
                velocities.extend_from_slice(&state[3..]);
            }
            BodyEphemerisTable::new(
                body.key.clone(),
                body.mu_km3_s2,
                body.radius_km,
                body.physical.min_flyby_altitude_km,
                sample_times.to_vec(),
                positions,
                velocities,
            )
        })
        .collect()
}

fn trajectory_relative_time(
    trajectory: &crate::dynamics::trajectory::Trajectory,
    epoch_et: f64,
) -> LeibnizResult<f64> {
    let origin_epoch = trajectory.metadata().epoch_et.ok_or_else(|| {
        LeibnizError::validation("trajectory-backed Lambert requires trajectory metadata.epoch_et")
    })?;
    Ok(epoch_et - origin_epoch)
}

fn inertial_ephemeris_state(epoch_et: f64, state: [f64; 6]) -> LeibnizResult<SpacecraftState> {
    // Frame-audit note: exact ephemeris states are evaluated in the transfer
    // scenario frame (TRANSFER_FRAME_NAME), and the tag makes that explicit
    // for downstream consumers.
    SpacecraftState::translational(
        TimeTag::EphemerisTime(epoch_et),
        FrameSpec::physical(TRANSFER_FRAME_NAME),
        [state[0], state[1], state[2]],
        [state[3], state[4], state[5]],
    )
}

fn translational_state_at_epoch(
    trajectory: &crate::dynamics::trajectory::Trajectory,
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
    let central_body = scenario_central_body(&request.scenario)?;
    let environment = resolve_transfer_environment(
        &request.scenario,
        request.departure_et,
        request.arrival_et,
        &ctx,
    )?;
    let central = resolved_body_from_environment(environment.as_ref(), central_body)?;
    let departure_state = exact_body_state(
        environment.as_ref(),
        &request.scenario,
        &request.departure_body,
        request.departure_et,
        &ctx,
    )?;
    let arrival_state = exact_body_state(
        environment.as_ref(),
        &request.scenario,
        &request.arrival_body,
        request.arrival_et,
        &ctx,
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
        central_body: central_body.clone(),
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
    let departure_start = *request
        .departure_epochs
        .first()
        .ok_or_else(|| LeibnizError::validation("departure_epochs must be non-empty"))?;
    let arrival_end = *request
        .arrival_epochs
        .last()
        .ok_or_else(|| LeibnizError::validation("arrival_epochs must be non-empty"))?;
    let central_body = scenario_central_body(&request.scenario)?;
    let environment =
        resolve_transfer_environment(&request.scenario, departure_start, arrival_end, &ctx)?;
    let central = resolved_body_from_environment(environment.as_ref(), central_body)?;

    Ok(PreparedLambertPorkchopBodyLookup {
        request: LambertPorkchopRequest {
            departure_states: exact_body_states(
                environment.as_ref(),
                &request.scenario,
                &request.departure_body,
                &request.departure_epochs,
                &ctx,
            )?,
            arrival_states: exact_body_states(
                environment.as_ref(),
                &request.scenario,
                &request.arrival_body,
                &request.arrival_epochs,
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
        central_body: central_body.clone(),
        mu: central.mu_km3_s2,
    })
}

fn prepare_lambert_propagation_body_lookup(
    request: LambertPropagationBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedLambertPropagationBodyLookup> {
    let central_body = scenario_central_body(&request.scenario)?.clone();
    let environment = resolve_transfer_environment(
        &request.scenario,
        request.departure_et,
        request.arrival_et,
        &ctx,
    )?;
    let central = resolved_body_from_environment(environment.as_ref(), &central_body)?;
    let mu = central.mu_km3_s2;

    let departure_state_vec = exact_body_state(
        environment.as_ref(),
        &request.scenario,
        &request.departure_body,
        request.departure_et,
        &ctx,
    )?;
    let arrival_state_vec = exact_body_state(
        environment.as_ref(),
        &request.scenario,
        &request.arrival_body,
        request.arrival_et,
        &ctx,
    )?;
    let lambert_request = LambertRequest::from_spec(LambertSpec {
        r1: [
            departure_state_vec[0],
            departure_state_vec[1],
            departure_state_vec[2],
        ],
        r2: [
            arrival_state_vec[0],
            arrival_state_vec[1],
            arrival_state_vec[2],
        ],
        tof_seconds: request.arrival_et - request.departure_et,
        revolutions: request.revolutions,
        mu,
        prograde: request.prograde,
        path: request.path,
        branch: request.branch,
    })?;

    let samples_per_arc = request.samples_per_arc;
    let body_sample_times =
        transfer_arc_sample_times(request.arrival_et - request.departure_et, samples_per_arc);
    let body_ephemeris = exact_body_ephemeris(
        environment.as_ref(),
        &request.scenario,
        &central_body,
        &[request.departure_body.clone(), request.arrival_body.clone()],
        &body_sample_times,
        request.departure_et,
        &ctx,
    )?;

    Ok(PreparedLambertPropagationBodyLookup {
        request: lambert_request,
        central_body,
        mu,
        departure_body: request.departure_body,
        arrival_body: request.arrival_body,
        departure_et: request.departure_et,
        arrival_et: request.arrival_et,
        samples_per_arc,
        departure_state: inertial_ephemeris_state(request.departure_et, departure_state_vec)?,
        arrival_state: inertial_ephemeris_state(request.arrival_et, arrival_state_vec)?,
        body_ephemeris,
    })
}

fn prepare_flyby_body_lookup(
    request: FlybyBodyLookupRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedFlybyBodyLookup> {
    let environment = resolve_transfer_environment(&request.scenario, 0.0, 1.0, &ctx)?;
    let body = resolved_body_from_environment(environment.as_ref(), &request.body)?;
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
    let environment = resolve_transfer_environment(&request.scenario, 0.0, 1.0, &ctx)?;
    let mut body_specs = Vec::with_capacity(request.body_names.len());
    for body_name in request.body_names {
        let body = resolved_body_from_environment(environment.as_ref(), &body_name)?;
        if !body.physical.semi_major_axis_km.is_finite() || body.physical.semi_major_axis_km <= 0.0
        {
            return Err(LeibnizError::validation(format!(
                "Tisserand body '{}' must define a positive finite heliocentric semi-major axis, got {}",
                body.key, body.physical.semi_major_axis_km
            )));
        }
        let spec = TisserandBodySpec {
            body_id: body.key.clone(),
            semi_major_axis_km: body.physical.semi_major_axis_km,
            mu_body: body.mu_km3_s2,
            radius_km: body.radius_km,
        };
        spec.validate()?;
        body_specs.push(spec);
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
    for body in std::iter::once(&request.departure_body)
        .chain(std::iter::once(&request.arrival_body))
        .chain(request.flyby_candidates.iter())
    {
        registry.get_by_key(body).ok_or_else(|| {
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

fn prepare_mga_solution_propagation(
    request: MgaSolutionPropagationRequest,
    ctx: Context<'_>,
) -> LeibnizResult<PreparedMgaSolutionPropagation> {
    let end_epoch = request
        .solution
        .legs
        .iter()
        .map(|leg| leg.arrival_epoch)
        .fold(request.solution.launch_epoch, f64::max);
    let environment = resolve_transfer_environment(
        &request.scenario,
        request.solution.launch_epoch,
        end_epoch,
        &ctx,
    )?;
    resolved_body_from_environment(environment.as_ref(), &request.solution.central_body)?;

    Ok(PreparedMgaSolutionPropagation {
        solution: request.solution,
        samples_per_leg: request.samples_per_leg,
        environment,
    })
}

fn sequence_from_names(
    sequence: &[BodyRegistryKey],
    ephemeris: &[BodyEphemerisTable],
) -> LeibnizResult<(SequenceSpec, Vec<BodyRegistryKey>)> {
    let mut index_by_body = HashMap::with_capacity(ephemeris.len());
    for (idx, table) in ephemeris.iter().enumerate() {
        index_by_body.insert(table.body_id().clone(), idx);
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
    let t_start = request.t0_bounds[0];
    let t_end = request.t0_bounds[0].max(request.t0_bounds[1]) + request.total_tof_upper_seconds;
    let n_samples = request.ephemeris_n_samples;
    let sample_times: Vec<f64> = (0..n_samples)
        .map(|idx| t_start + (t_end - t_start) * (idx as f64) / ((n_samples - 1) as f64))
        .collect();

    let mut unique_bodies = Vec::<BodyRegistryKey>::new();
    for name in &request.sequence {
        if !unique_bodies.iter().any(|existing| existing == name) {
            unique_bodies.push(name.clone());
        }
    }

    let environment = resolve_transfer_environment(&request.scenario, t_start, t_end, &ctx)?;
    let central_body = scenario_central_body(&request.scenario)?;
    let central = resolved_body_from_environment(environment.as_ref(), central_body)?;
    let mu_central = request.mu_central.unwrap_or(central.mu_km3_s2);
    let ephemeris_tables = build_ephemeris_tables_from_environment(
        environment.as_ref(),
        t_start,
        &unique_bodies,
        &sample_times,
    )?;
    let (sequence_spec, sequence_body_ids) =
        sequence_from_names(&request.sequence, &ephemeris_tables)?;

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
            departure_altitude_km: crate::runtime::units::AltitudeKm::new(
                request.departure_altitude_km,
            ),
            arrival_altitude_km: crate::runtime::units::AltitudeKm::new(
                request.arrival_altitude_km,
            ),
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
    )?;

    Ok(PreparedMgaNamedSequence {
        problem,
        algorithm: request.algorithm,
        sequence_body_ids,
        central_body: central_body.clone(),
        mu: mu_central,
        trajectory_model: request.trajectory_model,
        mission_mode: request.mission_mode,
    })
}

#[cfg(test)]
mod tests {
    use super::TransferService;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            events::{CrossingDirection, StateProjection2, SurfaceEvent},
            poincare::synodic::SynodicDetectionSpec,
            trajectory::{Trajectory, TrajectoryMetadata},
            transfers::{
                LambertPorkchopSolution, LambertRequest, LambertService,
                ManifoldConnectionsBranchSpec, ManifoldConnectionsOptions,
                ManifoldConnectionsSectionSpec, ManifoldConnectionsSpec, MultiRevBranch,
                TrajectoryTimeDirection, TransferPath,
                registry::TransferStrategyId,
                request::TransferRequest,
                types::{TransferKind, TransferOutcome, TransferSpec},
            },
        },
        environment::{
            bodies::{BodyRegistry, BodyRegistryKey},
            frames::Frame,
            spice::SpiceBackend,
        },
        runtime::{context::Context, errors::LeibnizResult},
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
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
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
                    other => Err(crate::runtime::errors::LeibnizError::validation(format!(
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

    fn circular_state(radius_km: f64, period_days: f64, phase: f64, et: f64) -> [f64; 6] {
        let angular_rate = std::f64::consts::TAU / (period_days * 86_400.0);
        let angle = phase + angular_rate * et;
        let (sin_angle, cos_angle) = angle.sin_cos();
        [
            radius_km * cos_angle,
            radius_km * sin_angle,
            0.0,
            -radius_km * angular_rate * sin_angle,
            radius_km * angular_rate * cos_angle,
            0.0,
        ]
    }

    fn curved_absolute_state(body: &str, et: f64) -> LeibnizResult<[f64; 6]> {
        match body {
            "10" => Ok([0.0; 6]),
            "3" | "399" => Ok(circular_state(149_597_870.7, 365.25, 0.2, et)),
            "4" | "499" => Ok(circular_state(227_939_200.0, 686.98, 1.0, et)),
            other => Err(crate::runtime::errors::LeibnizError::validation(format!(
                "unsupported target {other}"
            ))),
        }
    }

    struct BatchOnlySpice;

    impl SpiceBackend for BatchOnlySpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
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
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(crate::runtime::errors::LeibnizError::validation(
                "test backend requires batched ephemeris lookup",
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
            ets.iter()
                .map(|&et| {
                    let target_state = curved_absolute_state(target, et)?;
                    let observer_state = curved_absolute_state(observer, et)?;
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

    fn solve_body_porkchop(
        ctx: &Context<'static>,
        departures: Vec<f64>,
        arrivals: Vec<f64>,
    ) -> LambertPorkchopSolution {
        let request = TransferRequest::from_spec_with_context(
            TransferSpec::lambert_porkchop_body_lookup(
                "earth".into(),
                "mars".into(),
                departures,
                arrivals,
                None,
                0,
                true,
                TransferPath::ShortWay,
                MultiRevBranch::Right,
            ),
            ctx.clone(),
        )
        .expect("porkchop request should validate");
        let prepared = TransferService::prepare_with_context(request, ctx.clone())
            .expect("porkchop request should prepare");
        let result = TransferService::run(prepared).expect("porkchop request should solve");
        match result.outcome() {
            TransferOutcome::LambertPorkchopBodyLookup(payload) => payload.solution.clone(),
            other => panic!("expected porkchop outcome, got {other:?}"),
        }
    }

    fn porkchop_cell(
        solution: &LambertPorkchopSolution,
        departure: f64,
        arrival: f64,
    ) -> (f64, f64) {
        let departure_index = solution
            .departures()
            .iter()
            .position(|epoch| epoch.to_bits() == departure.to_bits())
            .expect("departure epoch should be present");
        let arrival_index = solution
            .arrivals()
            .iter()
            .position(|epoch| epoch.to_bits() == arrival.to_bits())
            .expect("arrival epoch should be present");
        let flat_index = arrival_index * solution.n_departures() + departure_index;
        (
            solution.c3_departure_grid()[flat_index],
            solution.v_inf_arrival_grid()[flat_index],
        )
    }

    fn named_mga_transfer_spec(
        algorithm: crate::dynamics::transfers::mga::MgaAlgorithmOptions,
    ) -> TransferSpec {
        TransferSpec {
            strategy: crate::dynamics::transfers::TransferStrategySpec::MgaNamedSequence {
                sequence: vec!["earth".into(), "mars".into()],
                t0_bounds: [0.0, 0.0],
                total_tof_upper_seconds: 120.0 * 86_400.0,
                central_body: None,
                launch_vinf_bounds: [0.0, 20.0],
                tof_bounds_days: [30.0, 120.0],
                launch_dir_u_bounds: [0.0, 1.0],
                launch_dir_v_bounds: [0.0, 1.0],
                tof_bounds_per_leg_days: None,
                alpha_bounds_per_leg: None,
                rp_bounds_per_flyby: None,
                gamma_bounds_per_flyby: None,
                total_tof_bounds_days: None,
                trajectory_model: crate::dynamics::transfers::mga::MgaTrajectoryModel::Mga,
                mission_mode:
                    crate::dynamics::transfers::mga::MgaMissionMode::TotalDvOrbitInsertion,
                departure_altitude_km: 200.0,
                arrival_altitude_km: 300.0,
                arrival_eccentricity: 0.0,
                max_c3: None,
                max_arrival_vinf: None,
                algorithm,
                mu_central: None,
                ephemeris_n_samples: 8,
            },
        }
    }

    #[test]
    fn tisserand_named_body_rejects_invalid_sma_instead_of_dropping_body() {
        let request = TransferRequest::from_spec_with_context(
            TransferSpec::tisserand_body_lookup(vec!["sun".into()], [0.0, 5.0], 3, 10),
            test_context(),
        )
        .expect("the request shape itself is valid");

        let error = TransferService::prepare_with_context(request, test_context())
            .expect_err("a named body without a heliocentric SMA must not be silently omitted");
        let message = error.to_string();
        assert!(message.contains("sun"), "{message}");
        assert!(message.contains("semi-major axis"), "{message}");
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
                surface: SurfaceEvent::affine_plane(6, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0)
                    .unwrap()
                    .with_direction(CrossingDirection::Ascending),
                projection_labels: ("y".into(), "vy".into()),
                detection: SynodicDetectionSpec::new(StateProjection2::new(6, [1, 4]).unwrap())
                    .unwrap(),
            },
            options: ManifoldConnectionsOptions {
                delta_v_tol: 1.0e-3,
                ballistic_tol: 1.0e-6,
                eps2d: 0.1,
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
        let ctx = test_context();
        let request = TransferRequest::from_spec_with_context(
            TransferSpec::lambert_body_lookup(
                "earth".into(),
                "mars".into(),
                0.0,
                86_400.0,
                None,
                0,
                true,
                TransferPath::ShortWay,
                MultiRevBranch::Right,
            ),
            ctx.clone(),
        )
        .expect("named-body request should validate");

        let prepared = TransferService::prepare_with_context(request, ctx).expect(
            "named-body Lambert should prepare through the canonical transfer service boundary",
        );
        let result = TransferService::run(prepared)
            .expect("named-body Lambert should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::LambertBodyLookup);
        match result.outcome() {
            TransferOutcome::LambertBodyLookup(payload) => {
                assert_eq!(payload.central_body.as_str(), "sun");
                assert!(payload.mu.is_finite());
                assert!(payload.solution.v1().iter().all(|value| value.is_finite()));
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
        let ctx = batch_only_context();
        let request = TransferRequest::from_spec_with_context(
            TransferSpec::lambert_body_lookup(
                "earth".into(),
                "mars".into(),
                0.0,
                86_400.0,
                None,
                0,
                true,
                TransferPath::ShortWay,
                MultiRevBranch::Right,
            ),
            ctx.clone(),
        )
        .expect("named-body request should validate");

        let prepared = TransferService::prepare_with_context(request, ctx)
            .expect("named-body Lambert should prepare through resolved-environment handles");
        let result = TransferService::run(prepared)
            .expect("named-body Lambert should materialize departure and arrival states from the resolved environment");

        assert_eq!(result.strategy, TransferStrategyId::LambertBodyLookup);
    }

    #[test]
    fn porkchop_shared_cell_is_bit_identical_across_grid_spans() {
        const DAY: f64 = 86_400.0;
        let departure = 40.0 * DAY;
        let arrival = 280.0 * DAY;
        let ctx = batch_only_context();

        let narrow = solve_body_porkchop(
            &ctx,
            vec![departure, departure + 5.0 * DAY],
            vec![arrival, arrival + 5.0 * DAY],
        );
        let wide = solve_body_porkchop(
            &ctx,
            vec![departure - 300.0 * DAY, departure],
            vec![arrival, arrival + 700.0 * DAY],
        );
        let narrow_cell = porkchop_cell(&narrow, departure, arrival);
        let wide_cell = porkchop_cell(&wide, departure, arrival);

        assert_eq!(
            (narrow_cell.0.to_bits(), narrow_cell.1.to_bits()),
            (wide_cell.0.to_bits(), wide_cell.1.to_bits()),
            "the same transfer cell must not depend on the surrounding grid span"
        );
    }

    #[test]
    fn porkchop_cell_matches_direct_lambert_from_exact_body_states() {
        const DAY: f64 = 86_400.0;
        let departure = 40.0 * DAY;
        let arrival = 280.0 * DAY;
        let ctx = batch_only_context();
        let porkchop = solve_body_porkchop(&ctx, vec![departure], vec![arrival]);
        let porkchop_cell = porkchop_cell(&porkchop, departure, arrival);

        let sun = ctx.bodies().get("sun").expect("sun should be registered");
        let earth = ctx
            .bodies()
            .get("earth")
            .expect("earth should be registered");
        let mars = ctx.bodies().get("mars").expect("mars should be registered");
        let departure_state = earth
            .state_at(departure, sun, "ECLIPJ2000", &ctx)
            .expect("exact departure state should resolve");
        let arrival_state = mars
            .state_at(arrival, sun, "ECLIPJ2000", &ctx)
            .expect("exact arrival state should resolve");
        let direct = LambertService::solve(LambertRequest {
            r1: [departure_state[0], departure_state[1], departure_state[2]],
            r2: [arrival_state[0], arrival_state[1], arrival_state[2]],
            tof_seconds: arrival - departure,
            revolutions: 0,
            mu: sun.mu_km3_s2,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        })
        .expect("direct Lambert solve should converge");
        let departure_v_inf = [
            direct.v1()[0] - departure_state[3],
            direct.v1()[1] - departure_state[4],
            direct.v1()[2] - departure_state[5],
        ];
        let arrival_v_inf = [
            direct.v2()[0] - arrival_state[3],
            direct.v2()[1] - arrival_state[4],
            direct.v2()[2] - arrival_state[5],
        ];
        let direct_c3 = departure_v_inf
            .iter()
            .map(|value| value * value)
            .sum::<f64>();
        let direct_arrival_v_inf = arrival_v_inf
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();

        assert!(
            (porkchop_cell.0 - direct_c3).abs() <= 1.0e-12,
            "porkchop C3 {} differs from direct Lambert C3 {direct_c3}",
            porkchop_cell.0
        );
        assert!(
            (porkchop_cell.1 - direct_arrival_v_inf).abs() <= 1.0e-12,
            "porkchop arrival v_inf {} differs from direct Lambert value {direct_arrival_v_inf}",
            porkchop_cell.1
        );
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
        let ctx = test_context();
        let request = TransferRequest::from_spec(TransferSpec::mga_sequence_enumeration(
            "earth".into(),
            "mars".into(),
            vec!["venus".into()],
            1,
            false,
        ))
        .expect("named-body MGA enumeration should validate");

        let prepared = TransferService::prepare_with_context(request, ctx)
            .expect("named-body MGA enumeration should prepare through the transfer service");
        let result = TransferService::run(prepared)
            .expect("named-body MGA enumeration should execute through TransferService");

        assert_eq!(result.strategy, TransferStrategyId::MgaSequenceEnumeration);
        match result.outcome() {
            TransferOutcome::MgaSequenceEnumeration(payload) => {
                assert_eq!(payload.departure_body.as_str(), "earth");
                assert_eq!(payload.arrival_body.as_str(), "mars");
                assert_eq!(
                    payload.flyby_candidates,
                    vec![BodyRegistryKey::from_static("venus")]
                );
                assert_eq!(payload.count, 2);
                assert_eq!(
                    payload.sequences,
                    vec![
                        vec![
                            BodyRegistryKey::from_static("earth"),
                            BodyRegistryKey::from_static("mars"),
                        ],
                        vec![
                            BodyRegistryKey::from_static("earth"),
                            BodyRegistryKey::from_static("venus"),
                            BodyRegistryKey::from_static("mars"),
                        ],
                    ]
                );
            }
            other => panic!("expected MGA enumeration outcome, got {other:?}"),
        }
    }

    #[test]
    fn mga_sequence_enumeration_preparation_stays_registry_backed() {
        let source = include_str!("service.rs");
        let start = source
            .find("fn prepare_mga_sequence_enumeration(")
            .expect("prepare_mga_sequence_enumeration should exist");
        let end = source[start..]
            .find("fn seconds_bounds_from_days(")
            .map(|offset| start + offset)
            .expect("seconds_bounds_from_days should delimit MGA enumeration preparation");
        let body = &source[start..end];

        assert!(
            !body.contains("resolve_transfer_environment("),
            "MGA sequence enumeration should not synthesize a transfer environment when registry validation is sufficient"
        );
        assert!(
            !body.contains("build_transfer_scenario("),
            "MGA sequence enumeration should not rebuild canonical scenarios inside the service layer"
        );
    }

    #[test]
    fn transfer_environment_resolution_stays_facet_based() {
        let source = include_str!("service.rs");
        let start = source
            .find("fn resolve_transfer_environment(")
            .expect("resolve_transfer_environment should exist");
        let end = source[start..]
            .find("fn build_ephemeris_tables_from_environment(")
            .map(|offset| start + offset)
            .expect(
                "build_ephemeris_tables_from_environment should delimit transfer environment resolution",
            );
        let body = &source[start..end];

        assert!(
            body.contains("Arc<dyn EnvironmentQuery>"),
            "transfer environment resolution should return a trait object handle"
        );
        assert!(
            !body.contains("ResolvedEnvironment"),
            "transfer environment resolution should not expose the concrete resolved environment type"
        );
    }

    #[test]
    fn transfer_helpers_use_generic_environment_query_bounds() {
        let source = include_str!("service.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("EnvironmentQuery + ?Sized"),
            "transfer helpers should accept the full environment facet through generic query bounds"
        );
        assert!(
            !production_surface.contains("&dyn EnvironmentQuery"),
            "transfer helpers should avoid borrowed dyn-environment signatures"
        );
    }

    #[test]
    fn iteration_exhausted_named_mga_preserves_feasible_best_known_solutions() {
        let ctx = test_context();
        let request = TransferRequest::from_spec_with_context(
            named_mga_transfer_spec(crate::dynamics::transfers::mga::MgaAlgorithmOptions {
                kind: crate::dynamics::transfers::mga::MgaAlgorithmKind::JdeSqp,
                family_search: crate::dynamics::transfers::mga::MgaFamilySearchOptions {
                    max_revolutions: 0,
                    allow_short_way: true,
                    allow_long_way: false,
                    allow_right_branch: true,
                    allow_left_branch: false,
                    max_family_combinations: 1,
                },
                de_options: crate::math::optimization::de::DeOptions {
                    generations: 1,
                    population_size: 6,
                    xtol: 0.0,
                    ftol: 0.0,
                    seed: 17,
                    self_adaptive: true,
                    ..Default::default()
                },
                sqp_options: crate::math::optimization::SqpOptions::default(),
                enable_sqp_refinement: false,
                sqp_refinement_count: 1,
                mbh_options: crate::math::optimization::mbh::MbhOptions::default(),
            }),
            ctx.clone(),
        )
        .expect("nonconverged named MGA request should validate");

        let prepared = TransferService::prepare_with_context(request, ctx)
            .expect("nonconverged named MGA request should prepare");
        let result = TransferService::run(prepared)
            .expect("optimizer exhaustion without a feasible solution should remain reportable");
        let TransferOutcome::MgaNamedSequence(payload) = result.outcome() else {
            panic!("expected named MGA result");
        };

        payload
            .validate()
            .expect("public summary should be coherent");
        let first = payload
            .solutions
            .first()
            .expect("iteration exhaustion must not discard feasible DE incumbents");
        assert_eq!(payload.best_dv, Some(first.total_dv));
        assert!(payload.has_feasible_solution);
        assert_eq!(
            payload.termination,
            crate::dynamics::transfers::mga::MgaOptimizationTermination::MaxIterations
        );
        assert_eq!(payload.mbh_outer_termination, None);
        assert_eq!(payload.mbh_incumbent_termination, None);
        assert!(!payload.converged);
        assert!(payload.mu.is_finite());
        assert!(payload.f_evals > 0);
    }

    #[test]
    fn named_mbh_result_preserves_outer_and_incumbent_termination() {
        use crate::dynamics::transfers::mga::MgaOptimizationTermination;

        let ctx = test_context();
        let request = TransferRequest::from_spec_with_context(
            named_mga_transfer_spec(crate::dynamics::transfers::mga::MgaAlgorithmOptions {
                kind: crate::dynamics::transfers::mga::MgaAlgorithmKind::MbhSqp,
                family_search: crate::dynamics::transfers::mga::MgaFamilySearchOptions {
                    max_revolutions: 0,
                    allow_short_way: true,
                    allow_long_way: false,
                    allow_right_branch: true,
                    allow_left_branch: false,
                    max_family_combinations: 1,
                },
                sqp_options: crate::math::optimization::SqpOptions {
                    max_iterations: 1,
                    step_tolerance: f64::MAX,
                    ..Default::default()
                },
                mbh_options: crate::math::optimization::mbh::MbhOptions {
                    stop: 1,
                    max_hops: 1,
                    ..Default::default()
                },
                ..Default::default()
            }),
            ctx.clone(),
        )
        .expect("bounded MBH request should validate");

        let prepared = TransferService::prepare_with_context(request, ctx)
            .expect("bounded MBH request should prepare");
        let result = TransferService::run(prepared).expect("bounded MBH request should run");
        let TransferOutcome::MgaNamedSequence(payload) = result.outcome() else {
            panic!("expected named MGA result");
        };

        payload
            .validate()
            .expect("nested MBH termination should remain coherent");
        assert_eq!(payload.termination, MgaOptimizationTermination::Mixed);
        assert_eq!(
            payload.mbh_outer_termination,
            Some(MgaOptimizationTermination::MaxIterations)
        );
        assert_eq!(
            payload.mbh_incumbent_termination,
            Some(MgaOptimizationTermination::StepTooSmall)
        );
        assert!(!payload.converged);
    }

    #[test]
    fn dispatches_mga_solution_propagation_through_transfer_service() {
        let ctx = test_context();
        let optimize_request = TransferRequest::from_spec_with_context(
            named_mga_transfer_spec(crate::dynamics::transfers::mga::MgaAlgorithmOptions {
                kind: crate::dynamics::transfers::mga::MgaAlgorithmKind::Sqp,
                family_search: crate::dynamics::transfers::mga::MgaFamilySearchOptions {
                    max_revolutions: 0,
                    allow_short_way: true,
                    allow_long_way: false,
                    allow_right_branch: true,
                    allow_left_branch: false,
                    max_family_combinations: 1,
                },
                de_options: crate::math::optimization::de::DeOptions {
                    generations: 1,
                    population_size: 0,
                    seed: 0,
                    self_adaptive: true,
                    ..Default::default()
                },
                sqp_options: crate::math::optimization::SqpOptions {
                    max_iterations: 5,
                    // This integration test exercises transfer-owned MGA
                    // solution propagation, not SQP iteration quality. Use
                    // an explicit loose convergence gate so the seed is a
                    // successful optimizer output under the O02 contract.
                    kkt_tolerance: f64::MAX,
                    finite_diff_step: 1.0e-5,
                    ..Default::default()
                },
                enable_sqp_refinement: false,
                sqp_refinement_count: 1,
                mbh_options: crate::math::optimization::mbh::MbhOptions {
                    stop: 1,
                    max_hops: 1,
                    perturb: 0.01,
                    constraint_tolerance: 1.0e-6,
                    seed: 0,
                },
            }),
            ctx.clone(),
        )
        .expect("MGA optimization request should validate");
        let optimize_prepared = TransferService::prepare_with_context(optimize_request, ctx)
            .expect("MGA optimization should prepare through the transfer service");
        let optimize_result =
            TransferService::run(optimize_prepared).expect("MGA optimization should execute");
        let solution = match optimize_result.outcome() {
            TransferOutcome::MgaNamedSequence(payload) => {
                payload
                    .validate()
                    .expect("feasible MGA summary should validate");
                let first = payload.solutions.first().cloned().expect(
                    "MGA optimization should return a propagatable transfer-owned solution",
                );
                assert_eq!(payload.best_dv, Some(first.total_dv));
                assert!(payload.converged);
                first
            }
            other => panic!("expected MGA optimization outcome, got {other:?}"),
        };
        let request =
            TransferRequest::from_spec(TransferSpec::mga_solution_propagation(solution, 32))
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
                    vec![
                        BodyRegistryKey::from_static("earth"),
                        BodyRegistryKey::from_static("mars"),
                    ]
                );
                assert_eq!(payload.central_body.as_str(), "sun");
                assert!(payload.mu.is_finite());
                assert_eq!(payload.trajectory.metadata().epoch_et, Some(0.0));
                assert!(
                    payload
                        .body_ephemeris
                        .iter()
                        .any(|entry| entry.body_id.as_str() == "sun"),
                    "native transfer propagation should materialize central-body ephemeris"
                );
                assert!(
                    payload
                        .body_ephemeris
                        .iter()
                        .any(|entry| entry.body_id.as_str() == "earth"),
                    "native transfer propagation should materialize departure-body ephemeris"
                );
                assert!(
                    payload
                        .body_ephemeris
                        .iter()
                        .any(|entry| entry.body_id.as_str() == "mars"),
                    "native transfer propagation should materialize arrival-body ephemeris"
                );
            }
            other => panic!("expected MGA propagation outcome, got {other:?}"),
        }
    }

    #[test]
    fn source_removes_raw_leg_mga_propagation_boundary() {
        let request_source = include_str!("request.rs");
        let types_source = include_str!("types.rs");

        assert!(
            !request_source.contains("struct MgaPropagationLegRequest"),
            "native-core transfer requests should not keep a raw-leg propagation request once a transfer-owned MGA runtime product exists"
        );
        assert!(
            !request_source.contains("legs: Vec<MgaPropagationLegRequest>"),
            "MGA propagation should not cross the service boundary as raw leg vectors"
        );
        assert!(
            !types_source.contains("pub struct MgaPropagationLegSpec"),
            "transfer specs should not expose raw MGA leg fragments as the canonical propagation input"
        );
        assert!(
            !types_source.contains("legs: Vec<MgaPropagationLegSpec>"),
            "MGA propagation transfer specs should depend on a transfer-owned runtime product instead of raw leg fragments"
        );
    }

    #[test]
    fn transfer_service_source_does_not_synthesize_scenarios_during_prepare() {
        let source = include_str!("service.rs");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("transfer service production surface should exist");
        assert!(
            !production_surface.contains("fn build_transfer_scenario("),
            "named-body transfer preparation should not rebuild canonical scenarios inside the service layer"
        );
        assert!(
            !production_surface.contains("fn resolve_central_body("),
            "named-body transfer preparation should not infer central bodies inside the service layer"
        );
    }
}
