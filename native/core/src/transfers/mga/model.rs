use std::f64::consts::{FRAC_PI_2, PI};

use crate::transfers::flyby;

use super::leg;
use super::problem::{MgaEvaluationWorkspace, MgaKernelProblem, MgaLambertMode, MgaStateProvider};
use super::propagation::{add3, cross3, norm3, normalize3, scale3, state_from_parts};
use super::time_to_distance::time_to_distance;
use super::types::{
    BodyEphemerisTable, LambertFamily, MgaFlybyResult, MgaMissionMode, MgaResult,
    MgaTrajectoryModel, MgaVariables,
};

/// Evaluate a full MGA-family trajectory for the given continuous variables
/// and kernel problem definition.
pub fn evaluate(
    vars: &MgaVariables,
    problem: &MgaKernelProblem,
    provider: &dyn MgaStateProvider,
    workspace: &mut MgaEvaluationWorkspace,
    launch_vinf_cap: Option<f64>,
) -> MgaResult {
    match problem.trajectory_model {
        MgaTrajectoryModel::Mgadsm => evaluate_mga_dsm(vars, problem, provider, workspace),
        MgaTrajectoryModel::Mga => {
            evaluate_mga(vars, problem, provider, workspace, launch_vinf_cap)
        }
    }
}

fn evaluate_mga_dsm(
    vars: &MgaVariables,
    problem: &MgaKernelProblem,
    provider: &dyn MgaStateProvider,
    workspace: &mut MgaEvaluationWorkspace,
) -> MgaResult {
    let sequence = &problem.sequence;
    let n_legs = sequence.n_legs();
    let n_flybys = sequence.n_flybys();
    let required_turning_events = problem.required_turning_events();

    if n_legs == 0
        || vars.tof.len() != n_legs
        || vars.alpha.len() != n_legs
        || vars.rp.len() != required_turning_events
        || vars.gamma.len() != required_turning_events
    {
        return infeasible_result(vars, problem);
    }
    if !has_valid_assigned_families(problem, n_legs) {
        return infeasible_result(vars, problem);
    }

    let Some(encounter_epochs) = build_encounter_epochs(vars) else {
        return infeasible_result(vars, problem);
    };

    let dep_body_idx = sequence.body_indices[0];
    let dep_body = match provider.body(dep_body_idx) {
        Ok(body) => body,
        Err(_) => return infeasible_result(vars, problem),
    };
    let dep_body_state = match provider.state_at(dep_body_idx, vars.t0) {
        Ok(state) => state,
        Err(_) => return infeasible_result(vars, problem),
    };
    if !workspace.body_states.is_empty() {
        workspace.body_states[0] = dep_body_state;
    }

    let launch_vinf_vec = match build_launch_vinf(dep_body_state, vars) {
        Some(v) => v,
        None => return infeasible_result(vars, problem),
    };
    let launch_state = state_from_parts(
        [dep_body_state[0], dep_body_state[1], dep_body_state[2]],
        add3(
            [dep_body_state[3], dep_body_state[4], dep_body_state[5]],
            launch_vinf_vec,
        ),
    );

    let mut current_state = launch_state;
    let mut leg_results = Vec::with_capacity(n_legs);
    let mut flyby_results = Vec::with_capacity(n_flybys);
    let mut total_dsm_dv = 0.0;

    for i in 0..n_legs {
        let dep_body_idx = sequence.body_indices[i];
        let dep_body_state = match provider.state_at(dep_body_idx, encounter_epochs[i]) {
            Ok(state) => state,
            Err(_) => return infeasible_result(vars, problem),
        };
        let arr_body_idx = sequence.body_indices[i + 1];
        let arr_body = match provider.body(arr_body_idx) {
            Ok(body) => body,
            Err(_) => return infeasible_result(vars, problem),
        };
        let arr_body_state = match provider.state_at(arr_body_idx, encounter_epochs[i + 1]) {
            Ok(state) => state,
            Err(_) => return infeasible_result(vars, problem),
        };
        if i + 1 < workspace.body_states.len() {
            workspace.body_states[i + 1] = arr_body_state;
        }

        let family = leg_family_for(problem, i);
        let leg_result = leg::evaluate_leg(
            current_state,
            dep_body_state,
            arr_body_state,
            encounter_epochs[i],
            encounter_epochs[i + 1],
            vars.alpha[i],
            family,
            problem.mu_central,
        );
        if !leg_result.feasible {
            return infeasible_result(vars, problem);
        }

        total_dsm_dv += leg_result.dsm_dv_mag;

        if i < n_flybys {
            let r_p = vars.rp[i];
            if r_p < arr_body.radius_km + arr_body.min_flyby_altitude_km {
                return infeasible_result(vars, problem);
            }

            let flyby_body_velocity = [arr_body_state[3], arr_body_state[4], arr_body_state[5]];
            let flyby_result = match flyby::unpowered_flyby_gtop(
                leg_result.v_inf_arr,
                flyby_body_velocity,
                r_p,
                vars.gamma[i],
                arr_body.mu,
            ) {
                Ok(result) => result,
                Err(_) => return infeasible_result(vars, problem),
            };
            if i < workspace.vrelin_vec.len() {
                workspace.vrelin_vec[i] = norm3(leg_result.v_inf_arr).powi(2);
            }
            flyby_results.push(MgaFlybyResult {
                epoch: encounter_epochs[i + 1],
                body_index: arr_body_idx,
                body_state: arr_body_state,
                v_inf_in: leg_result.v_inf_arr,
                v_inf_out: flyby_result.v_inf_out,
                periapsis_radius: flyby_result.periapsis_radius,
                gamma: vars.gamma[i],
                delta_v: 0.0,
                turning_angle: flyby_result.turning_angle,
                eccentricity: flyby_result.eccentricity,
                semi_major_axis: flyby_result.semi_major_axis,
                impact_parameter: flyby_result.impact_parameter,
                feasible: true,
            });
            current_state = state_from_parts(
                [arr_body_state[0], arr_body_state[1], arr_body_state[2]],
                add3(
                    [arr_body_state[3], arr_body_state[4], arr_body_state[5]],
                    flyby_result.v_inf_out,
                ),
            );
        } else {
            current_state = leg_result.arrival_state;
        }

        leg_results.push(leg_result);
    }

    let departure_orbit_radius = dep_body.radius_km + problem.departure_altitude_km;
    let departure_dv =
        match flyby::departure_delta_v(vars.launch_vinf, departure_orbit_radius, dep_body.mu) {
            Ok(result) => result.delta_v,
            Err(_) => return infeasible_result(vars, problem),
        };
    let v_inf_arrival = leg_results
        .last()
        .map(|leg| norm3(leg.v_inf_arr))
        .unwrap_or(f64::INFINITY);
    let arr_body = match provider.body(*sequence.body_indices.last().unwrap()) {
        Ok(body) => body,
        Err(_) => return infeasible_result(vars, problem),
    };
    if problem.mission_mode == MgaMissionMode::AsteroidTarget
        && !is_asteroid_body_id(&arr_body.body_id)
    {
        return infeasible_result(vars, problem);
    }

    let arrival_dv = match problem.mission_mode {
        MgaMissionMode::TimeToAus => 0.0,
        _ => match terminal_arrival_cost(v_inf_arrival, arr_body, problem) {
            Some(cost) => cost,
            None => return infeasible_result(vars, problem),
        },
    };
    let onboard_dv = total_dsm_dv + arrival_dv;

    let n_bodies = sequence.body_indices.len();
    let mut dv_breakdown = vec![0.0; n_bodies + 1];
    dv_breakdown[0] = vars.launch_vinf;
    for (idx, leg) in leg_results.iter().enumerate() {
        dv_breakdown[idx + 1] = leg.dsm_dv_mag;
    }
    dv_breakdown[n_bodies] = arrival_dv;
    workspace.dv_breakdown = dv_breakdown.clone();

    let total_dv = match problem.mission_mode {
        MgaMissionMode::OrbitInsertion
        | MgaMissionMode::Rendezvous
        | MgaMissionMode::AsteroidTarget => onboard_dv,
        MgaMissionMode::TotalDvOrbitInsertion | MgaMissionMode::TotalDvRendezvous => {
            onboard_dv + vars.launch_vinf
        }
        MgaMissionMode::TimeToAus => {
            let Some(config) = problem.time_to_aus else {
                return infeasible_result(vars, problem);
            };
            let final_body_state = workspace.body_states.last().copied().unwrap_or([0.0; 6]);
            let final_body_velocity = [
                final_body_state[3],
                final_body_state[4],
                final_body_state[5],
            ];
            let terminal_rp = vars.rp[n_flybys];
            if terminal_rp < arr_body.radius_km + arr_body.min_flyby_altitude_km {
                return infeasible_result(vars, problem);
            }
            let terminal_flyby = match flyby::unpowered_flyby_gtop(
                leg_results
                    .last()
                    .map(|leg| leg.v_inf_arr)
                    .unwrap_or([0.0; 3]),
                final_body_velocity,
                terminal_rp,
                vars.gamma[n_flybys],
                arr_body.mu,
            ) {
                Ok(result) => result,
                Err(_) => return infeasible_result(vars, problem),
            };
            let au = 149_597_870.66;
            let v_scale = (problem.mu_central / au).sqrt();
            let t_scale = au / v_scale;
            let outgoing_velocity = add3(final_body_velocity, terminal_flyby.v_inf_out);
            let r_per_au = [
                final_body_state[0] / au,
                final_body_state[1] / au,
                final_body_state[2] / au,
            ];
            let v_per_v = [
                outgoing_velocity[0] / v_scale,
                outgoing_velocity[1] / v_scale,
                outgoing_velocity[2] / v_scale,
            ];
            let time_nd = match time_to_distance(r_per_au, v_per_v, config.au_distance) {
                Ok(time) => time,
                Err(_) => return infeasible_result(vars, problem),
            };
            if (time_nd + 1.0).abs() < 1.0e-12 {
                100_000.0
            } else {
                let mut dv_penalty = 0.0;
                let total_dv_sum: f64 = dv_breakdown.iter().sum();
                if total_dv_sum > config.dv_total_limit {
                    dv_penalty += total_dv_sum - config.dv_total_limit;
                }
                let onboard_sum: f64 = dv_breakdown.iter().skip(1).sum();
                if onboard_sum > config.dv_onboard_limit {
                    dv_penalty += onboard_sum - config.dv_onboard_limit;
                }
                let total_tof_days = vars.tof.iter().sum::<f64>() / 86_400.0;
                (time_nd * t_scale / 86_400.0 + total_tof_days) / 365.25 + dv_penalty * 100.0
            }
        }
    };

    MgaResult {
        trajectory_model: problem.trajectory_model,
        total_dv,
        onboard_dv,
        departure_dv,
        arrival_dv,
        total_dsm_dv,
        total_flyby_dv: 0.0,
        launch_vinf: vars.launch_vinf,
        c3_departure: vars.launch_vinf * vars.launch_vinf,
        v_inf_arrival,
        mission_mode: problem.mission_mode,
        legs: leg_results,
        flybys: flyby_results,
        feasible: true,
        t0: vars.t0,
        encounter_epochs,
        departure_state: launch_state,
        arrival_state: current_state,
        dv_breakdown,
        vrelin_vec: workspace.vrelin_vec.clone(),
        decision: vars.clone(),
    }
}

fn evaluate_mga(
    vars: &MgaVariables,
    problem: &MgaKernelProblem,
    provider: &dyn MgaStateProvider,
    workspace: &mut MgaEvaluationWorkspace,
    launch_vinf_cap: Option<f64>,
) -> MgaResult {
    let sequence = &problem.sequence;
    let n_legs = sequence.n_legs();
    let n_flybys = sequence.n_flybys();
    if n_legs == 0 || vars.tof.len() != n_legs || problem.mission_mode == MgaMissionMode::TimeToAus
    {
        return infeasible_result(vars, problem);
    }
    if !has_valid_assigned_families(problem, n_legs) {
        return infeasible_result(vars, problem);
    }

    let Some(encounter_epochs) = build_encounter_epochs(vars) else {
        return infeasible_result(vars, problem);
    };

    let mut leg_results = Vec::with_capacity(n_legs);
    for i in 0..n_legs {
        let dep_body_idx = sequence.body_indices[i];
        let dep_body_state = match provider.state_at(dep_body_idx, encounter_epochs[i]) {
            Ok(state) => state,
            Err(_) => return infeasible_result(vars, problem),
        };
        let arr_body_idx = sequence.body_indices[i + 1];
        let arr_body_state = match provider.state_at(arr_body_idx, encounter_epochs[i + 1]) {
            Ok(state) => state,
            Err(_) => return infeasible_result(vars, problem),
        };
        if i < workspace.body_states.len() {
            workspace.body_states[i] = dep_body_state;
        }
        if i + 1 < workspace.body_states.len() {
            workspace.body_states[i + 1] = arr_body_state;
        }
        let family = leg_family_for(problem, i);
        let leg_result = leg::evaluate_plain_leg(
            dep_body_state,
            arr_body_state,
            encounter_epochs[i],
            encounter_epochs[i + 1],
            family,
            problem.mu_central,
        );
        if !leg_result.feasible {
            return infeasible_result(vars, problem);
        }
        leg_results.push(leg_result);
    }

    let first_leg = match leg_results.first() {
        Some(leg) => leg,
        None => return infeasible_result(vars, problem),
    };
    let launch_vinf = norm3(first_leg.v_inf_dep);
    let dep_body_idx = sequence.body_indices[0];
    let dep_body = match provider.body(dep_body_idx) {
        Ok(body) => body,
        Err(_) => return infeasible_result(vars, problem),
    };
    let departure_orbit_radius = dep_body.radius_km + problem.departure_altitude_km;
    let departure_dv =
        match flyby::departure_delta_v(launch_vinf, departure_orbit_radius, dep_body.mu) {
            Ok(result) => result.delta_v,
            Err(_) => return infeasible_result(vars, problem),
        };

    let mut total_flyby_dv = 0.0;
    let mut flyby_penalty = 0.0;
    let mut flyby_results = Vec::with_capacity(n_flybys);
    for i in 0..n_flybys {
        let flyby_body_idx = sequence.body_indices[i + 1];
        let flyby_body = match provider.body(flyby_body_idx) {
            Ok(body) => body,
            Err(_) => return infeasible_result(vars, problem),
        };
        let flyby_body_state = workspace.body_states[i + 1];
        let v_inf_in = leg_results[i].v_inf_arr;
        let v_inf_out = leg_results[i + 1].v_inf_dep;
        let vin = norm3(v_inf_in);
        let vout = norm3(v_inf_out);
        if vin <= 0.0 || vout <= 0.0 || !vin.is_finite() || !vout.is_finite() {
            return infeasible_result(vars, problem);
        }
        let cos_turn = dot3(v_inf_in, v_inf_out) / (vin * vout);
        let turning_angle = cos_turn.clamp(-1.0, 1.0).acos();
        let inverse = match flyby::powered_swingby_inverse(vin, vout, turning_angle, flyby_body.mu)
        {
            Ok(result) => result,
            Err(_) => return infeasible_result(vars, problem),
        };
        let min_rp = flyby_body.radius_km + flyby_body.min_flyby_altitude_km;
        if inverse.periapsis_radius < min_rp {
            flyby_penalty += flyby_penalty_coefficient(&flyby_body.body_id)
                * (min_rp - inverse.periapsis_radius).abs();
        }
        if i < workspace.vrelin_vec.len() {
            workspace.vrelin_vec[i] = vin * vin;
        }
        total_flyby_dv += inverse.delta_v_periapsis;
        flyby_results.push(MgaFlybyResult {
            epoch: encounter_epochs[i + 1],
            body_index: flyby_body_idx,
            body_state: flyby_body_state,
            v_inf_in,
            v_inf_out,
            periapsis_radius: inverse.periapsis_radius,
            gamma: 0.0,
            delta_v: inverse.delta_v_periapsis,
            turning_angle,
            eccentricity: flyby::flyby_eccentricity(vin, inverse.periapsis_radius, flyby_body.mu),
            semi_major_axis: flyby::flyby_semi_major_axis(vin, flyby_body.mu),
            impact_parameter: flyby::impact_parameter(vin, inverse.periapsis_radius, flyby_body.mu),
            feasible: true,
        });
    }

    let v_inf_arrival = leg_results
        .last()
        .map(|leg| norm3(leg.v_inf_arr))
        .unwrap_or(f64::INFINITY);
    let arr_body = match provider.body(*sequence.body_indices.last().unwrap()) {
        Ok(body) => body,
        Err(_) => return infeasible_result(vars, problem),
    };
    if problem.mission_mode == MgaMissionMode::AsteroidTarget
        && !is_asteroid_body_id(&arr_body.body_id)
    {
        return infeasible_result(vars, problem);
    }
    let arrival_dv = match terminal_arrival_cost(v_inf_arrival, arr_body, problem) {
        Some(cost) => cost,
        None => return infeasible_result(vars, problem),
    };
    let onboard_dv = total_flyby_dv + arrival_dv;

    let mut objective_penalty = flyby_penalty;
    if launch_vinf_cap.is_some_and(|cap| cap.is_finite() && launch_vinf > cap) {
        objective_penalty += launch_vinf - launch_vinf_cap.unwrap();
    }

    let n_bodies = sequence.body_indices.len();
    let mut dv_breakdown = vec![0.0; n_bodies + 1];
    dv_breakdown[0] = launch_vinf;
    for (idx, flyby) in flyby_results.iter().enumerate() {
        dv_breakdown[idx + 1] = flyby.delta_v;
    }
    dv_breakdown[n_bodies] = arrival_dv;
    workspace.dv_breakdown = dv_breakdown.clone();

    let total_dv = match problem.mission_mode {
        MgaMissionMode::OrbitInsertion
        | MgaMissionMode::Rendezvous
        | MgaMissionMode::AsteroidTarget => onboard_dv + objective_penalty,
        MgaMissionMode::TotalDvOrbitInsertion | MgaMissionMode::TotalDvRendezvous => {
            onboard_dv + launch_vinf + objective_penalty
        }
        MgaMissionMode::TimeToAus => return infeasible_result(vars, problem),
    };

    MgaResult {
        trajectory_model: problem.trajectory_model,
        total_dv,
        onboard_dv,
        departure_dv,
        arrival_dv,
        total_dsm_dv: 0.0,
        total_flyby_dv,
        launch_vinf,
        c3_departure: launch_vinf * launch_vinf,
        v_inf_arrival,
        mission_mode: problem.mission_mode,
        legs: leg_results.clone(),
        flybys: flyby_results,
        feasible: true,
        t0: vars.t0,
        encounter_epochs,
        departure_state: first_leg.departure_state,
        arrival_state: leg_results
            .last()
            .map(|leg| leg.arrival_state)
            .unwrap_or([0.0; 6]),
        dv_breakdown,
        vrelin_vec: workspace.vrelin_vec.clone(),
        decision: vars.clone(),
    }
}

fn build_encounter_epochs(vars: &MgaVariables) -> Option<Vec<f64>> {
    let mut encounter_epochs = Vec::with_capacity(vars.tof.len() + 1);
    encounter_epochs.push(vars.t0);
    let mut epoch = vars.t0;
    for &tof in &vars.tof {
        if !tof.is_finite() || tof <= 0.0 {
            return None;
        }
        epoch += tof;
        encounter_epochs.push(epoch);
    }
    Some(encounter_epochs)
}

fn has_valid_assigned_families(problem: &MgaKernelProblem, n_legs: usize) -> bool {
    match &problem.lambert_mode {
        MgaLambertMode::Reference => true,
        MgaLambertMode::AssignedFamilies(families) => families.len() == n_legs,
    }
}

fn leg_family_for(problem: &MgaKernelProblem, leg_index: usize) -> Option<LambertFamily> {
    match &problem.lambert_mode {
        MgaLambertMode::Reference => None,
        MgaLambertMode::AssignedFamilies(families) => Some(families[leg_index]),
    }
}

fn build_launch_vinf(dep_body_state: [f64; 6], vars: &MgaVariables) -> Option<[f64; 3]> {
    if vars.launch_vinf < 0.0
        || !vars.launch_vinf.is_finite()
        || !vars.launch_dir_u.is_finite()
        || !vars.launch_dir_v.is_finite()
        || !(0.0..=1.0).contains(&vars.launch_dir_u)
        || !(0.0..=1.0).contains(&vars.launch_dir_v)
    {
        return None;
    }

    let position = [dep_body_state[0], dep_body_state[1], dep_body_state[2]];
    let velocity = [dep_body_state[3], dep_body_state[4], dep_body_state[5]];
    let z_axis = normalize3(cross3(position, velocity))?;
    let i_axis = normalize3(velocity)?;
    let j_axis = normalize3(cross3(z_axis, i_axis))?;

    let theta = 2.0 * PI * vars.launch_dir_u;
    let phi = (2.0 * vars.launch_dir_v - 1.0).clamp(-1.0, 1.0).acos() - FRAC_PI_2;
    let cos_theta = theta.cos();
    let sin_theta = theta.sin();
    let cos_phi = phi.cos();
    let sin_phi = phi.sin();

    let direction = add3(
        add3(
            scale3(i_axis, cos_theta * cos_phi),
            scale3(j_axis, sin_theta * cos_phi),
        ),
        scale3(z_axis, sin_phi),
    );
    Some(scale3(direction, vars.launch_vinf))
}

fn terminal_arrival_cost(
    v_inf_arrival: f64,
    arrival_body: &BodyEphemerisTable,
    problem: &MgaKernelProblem,
) -> Option<f64> {
    match problem.mission_mode {
        MgaMissionMode::OrbitInsertion | MgaMissionMode::TotalDvOrbitInsertion => {
            let rp_target = arrival_body.radius_km + problem.arrival_altitude_km;
            let e_target = problem.arrival_eccentricity;
            if !rp_target.is_finite()
                || rp_target <= arrival_body.radius_km
                || !(0.0..1.0).contains(&e_target)
            {
                return None;
            }
            let v_per = (v_inf_arrival * v_inf_arrival + 2.0 * arrival_body.mu / rp_target).sqrt();
            let capture_term =
                2.0 * arrival_body.mu / rp_target - arrival_body.mu / rp_target * (1.0 - e_target);
            if capture_term <= 0.0 || !capture_term.is_finite() {
                return None;
            }
            Some((v_per - capture_term.sqrt()).abs())
        }
        MgaMissionMode::Rendezvous
        | MgaMissionMode::TotalDvRendezvous
        | MgaMissionMode::AsteroidTarget => Some(v_inf_arrival),
        MgaMissionMode::TimeToAus => None,
    }
}

fn is_asteroid_body_id(body_id: &str) -> bool {
    let lower = body_id.trim().to_ascii_lowercase();
    let Some(rest) = lower.strip_prefix("ast_") else {
        return false;
    };
    !rest.is_empty() && rest.chars().all(|ch| ch.is_ascii_digit())
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn flyby_penalty_coefficient(body_id: &str) -> f64 {
    match body_id.trim().to_ascii_lowercase().as_str() {
        "jupiter" => 0.001,
        "venus" | "earth" | "mars" | "saturn" => 0.01,
        _ => 0.01,
    }
}

fn infeasible_result(vars: &MgaVariables, problem: &MgaKernelProblem) -> MgaResult {
    let n_bodies = problem.sequence.body_indices.len();
    MgaResult {
        trajectory_model: problem.trajectory_model,
        total_dv: f64::INFINITY,
        onboard_dv: f64::INFINITY,
        departure_dv: f64::INFINITY,
        arrival_dv: f64::INFINITY,
        total_dsm_dv: f64::INFINITY,
        total_flyby_dv: f64::INFINITY,
        launch_vinf: vars.launch_vinf,
        c3_departure: f64::INFINITY,
        v_inf_arrival: f64::INFINITY,
        mission_mode: problem.mission_mode,
        legs: vec![],
        flybys: vec![],
        feasible: false,
        t0: vars.t0,
        encounter_epochs: vec![],
        departure_state: [0.0; 6],
        arrival_state: [0.0; 6],
        dv_breakdown: vec![0.0; n_bodies + 1],
        vrelin_vec: vec![0.0; problem.sequence.n_flybys()],
        decision: vars.clone(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};
    use crate::transfers::mga::propagation::norm3;
    use crate::transfers::mga::{
        LambertFamily, MgaOptimizeOptions, MgaTrajectoryModel, SequenceSpec, TableStateProvider,
    };

    const DAY: f64 = 86_400.0;
    const MU_SUN: f64 = 132_712_440_041.94;

    fn circular_table(
        body_id: &str,
        semi_major_axis_km: f64,
        phase_rad: f64,
        mu_body: f64,
        radius_km: f64,
        min_flyby_altitude_km: f64,
    ) -> BodyEphemerisTable {
        let n_samples = 600usize;
        let t_end = 600.0 * DAY;
        let omega = (MU_SUN / semi_major_axis_km.powi(3)).sqrt();
        let mut times_et = Vec::with_capacity(n_samples);
        let mut positions = Vec::with_capacity(n_samples * 3);
        let mut velocities = Vec::with_capacity(n_samples * 3);

        for idx in 0..n_samples {
            let t = t_end * idx as f64 / (n_samples - 1) as f64;
            let theta = phase_rad + omega * t;
            let v = (MU_SUN / semi_major_axis_km).sqrt();
            times_et.push(t);
            positions.extend_from_slice(&[
                semi_major_axis_km * theta.cos(),
                semi_major_axis_km * theta.sin(),
                0.0,
            ]);
            velocities.extend_from_slice(&[-v * theta.sin(), v * theta.cos(), 0.0]);
        }

        BodyEphemerisTable {
            body_id: body_id.to_string(),
            mu: mu_body,
            radius_km,
            min_flyby_altitude_km,
            times_et,
            positions,
            velocities,
        }
    }

    fn test_ephemeris() -> Vec<BodyEphemerisTable> {
        vec![
            circular_table(
                "earth",
                149_597_870.7,
                0.1,
                398_600.435507,
                6_378.1363,
                250.0,
            ),
            circular_table("venus", 108_208_000.0, 0.9, 324_858.592, 6_051.8, 250.0),
            circular_table("mars", 227_939_200.0, 1.8, 42_828.375214, 3_396.19, 250.0),
        ]
    }

    #[test]
    fn unpowered_flyby_preserves_vinf_in_full_model() {
        let ephemeris = test_ephemeris();
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 1, 2],
        };
        let vars = MgaVariables {
            t0: 20.0 * DAY,
            launch_vinf: 3.5,
            launch_dir_u: 0.25,
            launch_dir_v: 0.65,
            tof: vec![130.0 * DAY, 240.0 * DAY],
            alpha: vec![0.35, 0.5],
            rp: vec![7_500.0],
            gamma: vec![0.45],
        };
        let kernel = MgaKernelProblem {
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
            ]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                    ..Default::default()
                },
            )
                .into()
        };
        let mut workspace = MgaEvaluationWorkspace::for_problem(&kernel);
        let result = evaluate(&vars, &kernel, &provider, &mut workspace, None);
        assert!(result.feasible, "trajectory should be feasible");
        assert_eq!(result.flybys.len(), 1);
        let flyby = &result.flybys[0];
        assert!(
            (norm3(flyby.v_inf_in) - norm3(flyby.v_inf_out)).abs() < 1.0e-8,
            "expected |v_inf_in| ~= |v_inf_out|, got {} vs {}",
            norm3(flyby.v_inf_in),
            norm3(flyby.v_inf_out),
        );
    }

    #[test]
    fn total_mode_adds_launch_vinf_to_objective() {
        let ephemeris = test_ephemeris();
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 2],
        };
        let vars = MgaVariables {
            t0: 15.0 * DAY,
            launch_vinf: 2.8,
            launch_dir_u: 0.15,
            launch_dir_v: 0.55,
            tof: vec![250.0 * DAY],
            alpha: vec![0.45],
            rp: vec![],
            gamma: vec![],
        };
        let insertion_problem = MgaKernelProblem {
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            }]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::OrbitInsertion,
                    ..Default::default()
                },
            )
                .into()
        };
        let total_problem = MgaKernelProblem {
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            }]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                    ..Default::default()
                },
            )
                .into()
        };

        let mut insertion_workspace = MgaEvaluationWorkspace::for_problem(&insertion_problem);
        let insertion = evaluate(
            &vars,
            &insertion_problem,
            &provider,
            &mut insertion_workspace,
            None,
        );
        let mut total_workspace = MgaEvaluationWorkspace::for_problem(&total_problem);
        let total = evaluate(&vars, &total_problem, &provider, &mut total_workspace, None);

        assert!(
            insertion.feasible && total.feasible,
            "both mission modes should evaluate"
        );
        assert!(
            ((total.total_dv - insertion.total_dv) - vars.launch_vinf).abs() < 1.0e-8,
            "expected total-mode objective to add launch v_inf",
        );
        assert!((total.onboard_dv - insertion.onboard_dv).abs() < 1.0e-8);
    }

    #[test]
    fn asteroid_target_mode_uses_rendezvous_arrival_cost() {
        let mut ephemeris = test_ephemeris();
        ephemeris.push(circular_table(
            "ast_433",
            240_000_000.0,
            2.2,
            0.0004463,
            9.0,
            5.0,
        ));
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 3],
        };
        let vars = MgaVariables {
            t0: 18.0 * DAY,
            launch_vinf: 2.2,
            launch_dir_u: 0.2,
            launch_dir_v: 0.4,
            tof: vec![280.0 * DAY],
            alpha: vec![0.55],
            rp: vec![],
            gamma: vec![],
        };
        let problem = MgaKernelProblem {
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![LambertFamily {
                revolutions: 0,
                path: TransferPath::ShortWay,
                branch: MultiRevBranch::Right,
            }]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::AsteroidTarget,
                    ..Default::default()
                },
            )
                .into()
        };
        let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
        let result = evaluate(&vars, &problem, &provider, &mut workspace, None);

        assert!(
            result.feasible,
            "asteroid target trajectory should be feasible"
        );
        assert!(
            (result.arrival_dv - result.v_inf_arrival).abs() < 1.0e-8,
            "asteroid target arrival cost should equal rendezvous speed",
        );
    }

    #[test]
    fn dv_breakdown_starts_with_launch_vinf() {
        let ephemeris = test_ephemeris();
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 1, 2],
        };
        let vars = MgaVariables {
            t0: 20.0 * DAY,
            launch_vinf: 3.1,
            launch_dir_u: 0.2,
            launch_dir_v: 0.6,
            tof: vec![110.0 * DAY, 210.0 * DAY],
            alpha: vec![0.3, 0.4],
            rp: vec![7_500.0],
            gamma: vec![0.25],
        };
        let problem = MgaKernelProblem {
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
            ]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                    ..Default::default()
                },
            )
                .into()
        };
        let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
        let result = evaluate(&vars, &problem, &provider, &mut workspace, None);
        assert!(result.feasible);
        assert_eq!(result.dv_breakdown.len(), sequence.body_indices.len() + 1);
        assert!((result.dv_breakdown[0] - vars.launch_vinf).abs() < 1.0e-12);
    }

    #[test]
    fn workspace_tracks_vrelin_per_flyby() {
        let ephemeris = test_ephemeris();
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 1, 2],
        };
        let vars = MgaVariables {
            t0: 20.0 * DAY,
            launch_vinf: 3.4,
            launch_dir_u: 0.22,
            launch_dir_v: 0.62,
            tof: vec![120.0 * DAY, 220.0 * DAY],
            alpha: vec![0.33, 0.44],
            rp: vec![8_000.0],
            gamma: vec![0.3],
        };
        let problem = MgaKernelProblem {
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
            ]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                    ..Default::default()
                },
            )
                .into()
        };
        let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
        let result = evaluate(&vars, &problem, &provider, &mut workspace, None);
        assert!(result.feasible);
        assert_eq!(result.vrelin_vec.len(), 1);
        assert!(result.vrelin_vec[0] > 0.0);
    }

    #[test]
    fn time2aus_mode_evaluates_with_terminal_flyby_variables() {
        let mut ephemeris = test_ephemeris();
        ephemeris.push(circular_table(
            "jupiter",
            778_547_200.0,
            2.4,
            126_686_531.9003704,
            71_492.0,
            500.0,
        ));
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 0, 3],
        };
        let vars = MgaVariables {
            t0: 12.0 * DAY,
            launch_vinf: 2.5,
            launch_dir_u: 0.2,
            launch_dir_v: 0.55,
            tof: vec![160.0 * DAY, 320.0 * DAY],
            alpha: vec![0.35, 0.45],
            rp: vec![7_200.0, 80_000.0],
            gamma: vec![0.2, 0.1],
        };
        let problem = MgaKernelProblem {
            time_to_aus: Some(super::super::problem::MgaTimeToAusConfig {
                au_distance: 10.0,
                dv_total_limit: 10.0,
                dv_onboard_limit: 5.0,
            }),
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
            ]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    mission_mode: MgaMissionMode::TimeToAus,
                    ..Default::default()
                },
            )
                .into()
        };
        let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
        let result = evaluate(&vars, &problem, &provider, &mut workspace, None);
        assert!(result.feasible);
        assert!(result.total_dv.is_finite());
    }

    #[test]
    fn plain_mga_evaluates_without_dsm_variables() {
        let ephemeris = test_ephemeris();
        let provider = TableStateProvider::new(ephemeris.clone());
        let sequence = SequenceSpec {
            body_indices: vec![0, 1, 2],
        };
        let vars = MgaVariables {
            t0: 20.0 * DAY,
            launch_vinf: 0.0,
            launch_dir_u: 0.0,
            launch_dir_v: 0.0,
            tof: vec![120.0 * DAY, 220.0 * DAY],
            alpha: vec![],
            rp: vec![],
            gamma: vec![],
        };
        let problem = MgaKernelProblem {
            trajectory_model: MgaTrajectoryModel::Mga,
            lambert_mode: MgaLambertMode::AssignedFamilies(vec![
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
                LambertFamily {
                    revolutions: 0,
                    path: TransferPath::ShortWay,
                    branch: MultiRevBranch::Right,
                },
            ]),
            ..(
                sequence.clone(),
                MgaOptimizeOptions {
                    trajectory_model: MgaTrajectoryModel::Mga,
                    mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                    ..Default::default()
                },
            )
                .into()
        };
        let mut workspace = MgaEvaluationWorkspace::for_problem(&problem);
        let result = evaluate(&vars, &problem, &provider, &mut workspace, Some(10.0));
        assert!(result.feasible);
        assert_eq!(result.trajectory_model, MgaTrajectoryModel::Mga);
        assert_eq!(result.total_dsm_dv, 0.0);
        assert!(result.total_flyby_dv >= 0.0);
        assert_eq!(result.flybys.len(), 1);
        assert_eq!(result.flybys[0].delta_v, result.total_flyby_dv);
    }
}
