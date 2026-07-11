//! Transcription of solved MGA optimizer results into the public transfer
//! result surface (`MgaTransferSolution` and its leg/flyby/decision payloads).
//!
//! This colocates MGA-specific result-mapping knowledge with the MGA model,
//! keeping the generic transfer facade (`service.rs`) a thin strategy
//! dispatcher.

use super::{domain::MgaTrajectoryModel, optimize::MgaOptimizationResult, results::MgaResult};
use crate::{
    dynamics::transfers::types::{
        MgaTransferDecision, MgaTransferFlyby, MgaTransferLeg, MgaTransferSolution,
        TRANSFER_FRAME_NAME,
    },
    environment::bodies::BodyRegistryKey,
    mission::spacecraft::{FrameSpec, SpacecraftState, TimeTag},
    runtime::errors::{LeibnizError, LeibnizResult},
};

fn inertial_ephemeris_state(epoch_et: f64, state: [f64; 6]) -> LeibnizResult<SpacecraftState> {
    // Frame-audit note: correct — MGA optimization runs in the transfer
    // convention frame (TRANSFER_FRAME_NAME) and the emitted states are
    // explicitly tagged with it.
    SpacecraftState::translational(
        TimeTag::EphemerisTime(epoch_et),
        FrameSpec::physical(TRANSFER_FRAME_NAME),
        [state[0], state[1], state[2]],
        [state[3], state[4], state[5]],
    )
}

fn mga_transfer_decision(result: &MgaResult, tof_days: Vec<f64>) -> MgaTransferDecision {
    let is_mgadsm = matches!(result.trajectory_model, MgaTrajectoryModel::Mgadsm);
    if is_mgadsm {
        MgaTransferDecision {
            t0: Some(result.decision.t0.raw()),
            launch_vinf: Some(result.decision.launch_vinf.raw()),
            launch_dir_u: Some(result.decision.launch_dir_u),
            launch_dir_v: Some(result.decision.launch_dir_v),
            tof_days,
            alpha: Some(result.decision.alpha.clone()),
            periapsis_radius_km: Some(result.decision.rp.iter().map(|value| value.raw()).collect()),
            gamma_rad: Some(result.decision.gamma.clone()),
        }
    } else {
        MgaTransferDecision {
            t0: Some(result.decision.t0.raw()),
            launch_vinf: None,
            launch_dir_u: None,
            launch_dir_v: None,
            tof_days,
            alpha: None,
            periapsis_radius_km: None,
            gamma_rad: None,
        }
    }
}

fn mga_transfer_legs(
    result: &MgaResult,
    sequence_body_ids: &[BodyRegistryKey],
) -> LeibnizResult<Vec<MgaTransferLeg>> {
    let is_mgadsm = matches!(result.trajectory_model, MgaTrajectoryModel::Mgadsm);
    result
        .legs
        .iter()
        .enumerate()
        .map(|(idx, leg)| {
            let (dsm_epoch, alpha, dsm_state_pre, dsm_state_post, dsm_delta_v) = if is_mgadsm {
                (
                    Some(leg.dsm_epoch),
                    Some(leg.alpha),
                    Some(inertial_ephemeris_state(leg.dsm_epoch, leg.dsm_state_pre)?),
                    Some(inertial_ephemeris_state(leg.dsm_epoch, leg.dsm_state_post)?),
                    Some(leg.dsm_delta_v),
                )
            } else {
                (None, None, None, None, None)
            };

            let departure_body = sequence_body_ids.get(idx).cloned().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "MGA result leg {idx} has no departure body identity"
                ))
            })?;
            let arrival_body = sequence_body_ids.get(idx + 1).cloned().ok_or_else(|| {
                LeibnizError::runtime(format!("MGA result leg {idx} has no arrival body identity"))
            })?;

            Ok(MgaTransferLeg {
                departure_body,
                arrival_body,
                departure_epoch: leg.departure_epoch,
                arrival_epoch: leg.arrival_epoch,
                dsm_epoch,
                alpha,
                dsm_state_pre,
                dsm_state_post,
                dsm_delta_v,
                tof_days: leg.tof_seconds / 86_400.0,
                revolutions: leg.family.revolutions,
                path: leg.family.path,
                branch: leg.family.branch,
                departure_state: inertial_ephemeris_state(
                    leg.departure_epoch,
                    leg.departure_state,
                )?,
                arrival_state: inertial_ephemeris_state(leg.arrival_epoch, leg.arrival_state)?,
                v_inf_dep: leg.v_inf_dep,
                v_inf_arr: leg.v_inf_arr,
                dsm_dv: leg.dsm_dv_mag,
                feasible: leg.feasible,
            })
        })
        .collect()
}

fn mga_transfer_flybys(
    result: &MgaResult,
    sequence_body_ids: &[BodyRegistryKey],
) -> LeibnizResult<Vec<MgaTransferFlyby>> {
    let is_mgadsm = matches!(result.trajectory_model, MgaTrajectoryModel::Mgadsm);
    result
        .flybys
        .iter()
        .enumerate()
        .map(|(idx, flyby)| {
            let body_id = sequence_body_ids.get(idx + 1).cloned().ok_or_else(|| {
                LeibnizError::runtime(format!("MGA result flyby {idx} has no body identity"))
            })?;
            Ok(MgaTransferFlyby {
                body_id,
                body_index: flyby.body_index,
                epoch: flyby.epoch,
                body_state: inertial_ephemeris_state(flyby.epoch, flyby.body_state)?,
                v_inf_in: flyby.v_inf_in,
                v_inf_out: flyby.v_inf_out,
                periapsis_radius_km: flyby.periapsis_radius,
                gamma_rad: if is_mgadsm { Some(flyby.gamma) } else { None },
                delta_v: flyby.delta_v,
                turning_angle_rad: flyby.turning_angle,
                eccentricity: flyby.eccentricity,
                semi_major_axis_km: flyby.semi_major_axis,
                impact_parameter_km: flyby.impact_parameter,
                feasible: flyby.feasible,
            })
        })
        .collect()
}

fn mga_transfer_solution_from_result(
    result: &MgaResult,
    sequence_body_ids: &[BodyRegistryKey],
    central_body: &BodyRegistryKey,
    mu: f64,
) -> LeibnizResult<MgaTransferSolution> {
    let tof_days = result
        .decision
        .tof
        .iter()
        .map(|tof| tof.raw() / 86_400.0)
        .collect::<Vec<_>>();
    let total_tof_days = tof_days.iter().sum::<f64>();
    let arrival_epoch = result
        .legs
        .last()
        .map(|leg| leg.arrival_epoch)
        .unwrap_or(result.t0);

    Ok(MgaTransferSolution {
        sequence_body_ids: sequence_body_ids.to_vec(),
        central_body: central_body.clone(),
        frame: FrameSpec::physical(TRANSFER_FRAME_NAME),
        mu,
        trajectory_model: result.trajectory_model,
        mission_mode: result.mission_mode,
        feasible: result.feasible,
        total_dv: result.total_dv,
        onboard_dv: result.onboard_dv,
        departure_dv: result.departure_dv,
        arrival_dv: result.arrival_dv,
        total_dsm_dv: result.total_dsm_dv,
        launch_vinf: result.launch_vinf,
        c3_departure: result.c3_departure,
        v_inf_arrival: result.v_inf_arrival,
        launch_epoch: result.t0,
        tof_days: tof_days.clone(),
        total_tof_days,
        encounter_epochs: result.encounter_epochs.clone(),
        decision: mga_transfer_decision(result, tof_days),
        legs: mga_transfer_legs(result, sequence_body_ids)?,
        flybys: mga_transfer_flybys(result, sequence_body_ids)?,
        departure_state: inertial_ephemeris_state(result.t0, result.departure_state)?,
        arrival_state: inertial_ephemeris_state(arrival_epoch, result.arrival_state)?,
    })
}

/// Convert an MGA optimization result into the ranked public transfer solutions.
///
/// Filters to feasible candidates, sorts them by total delta-v, and transcribes
/// the top 20 into [`MgaTransferSolution`] payloads.
pub(crate) fn to_transfer_solutions(
    optimization: &MgaOptimizationResult,
    sequence_body_ids: &[BodyRegistryKey],
    central_body: &BodyRegistryKey,
    mu: f64,
) -> LeibnizResult<Vec<MgaTransferSolution>> {
    let mut feasible_results = optimization
        .results
        .iter()
        .filter(|candidate| candidate.feasible)
        .cloned()
        .collect::<Vec<_>>();
    feasible_results.sort_by(|left, right| {
        left.total_dv
            .partial_cmp(&right.total_dv)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    feasible_results
        .iter()
        .take(20)
        .map(|candidate| {
            mga_transfer_solution_from_result(candidate, sequence_body_ids, central_body, mu)
        })
        .collect()
}
