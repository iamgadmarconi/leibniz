use std::f64::consts::{FRAC_PI_2, PI};

use super::{
    domain::MgaMissionMode,
    leg,
    model::{build_encounter_epochs, has_valid_assigned_families, leg_family_for},
    objective::{infeasible_result, is_asteroid_body_id, terminal_arrival_cost},
    problem::{MgaEvaluationWorkspace, MgaKernelProblem},
    propagation::state_from_parts,
    provider::MgaStateProvider,
    results::{MgaFlybyResult, MgaResult},
    time_to_distance::time_to_distance,
    variables::MgaVariables,
};
use crate::{
    dynamics::transfers::flyby,
    math::numerics::math::{add3, cross3, norm3, normalize3, scale3},
};

pub(super) fn evaluate_mgadsm_trajectory(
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
    let dep_body_state = match provider.state_at(dep_body_idx, vars.t0.raw()) {
        Ok(state) => state,
        Err(_) => return infeasible_result(vars, problem),
    };
    if !workspace.body_states.is_empty() {
        workspace.body_states[0] = dep_body_state;
    }

    let launch_vinf_vec = match build_launch_vinf(dep_body_state, vars) {
        Some(vector) => vector,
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
        let arr_body_state = match provider.state_at(arr_body_idx, encounter_epochs[i + 1]) {
            Ok(state) => state,
            Err(_) => return infeasible_result(vars, problem),
        };
        if i + 1 < workspace.body_states.len() {
            workspace.body_states[i + 1] = arr_body_state;
        }

        let leg_result = leg::evaluate_mgadsm_leg(
            current_state,
            dep_body_state,
            arr_body_state,
            encounter_epochs[i],
            encounter_epochs[i + 1],
            vars.alpha[i],
            leg_family_for(problem, i),
            problem.mu_central,
        );
        if !leg_result.feasible {
            return infeasible_result(vars, problem);
        }

        total_dsm_dv += leg_result.dsm_dv_mag;

        if i < n_flybys {
            let arr_body = match provider.body(arr_body_idx) {
                Ok(body) => body,
                Err(_) => return infeasible_result(vars, problem),
            };
            let periapsis_radius = vars.rp[i].raw();
            if periapsis_radius < arr_body.minimum_flyby_radius() {
                return infeasible_result(vars, problem);
            }

            let flyby_body_velocity = [arr_body_state[3], arr_body_state[4], arr_body_state[5]];
            let flyby_result = match flyby::unpowered_flyby_gtop(
                leg_result.v_inf_arr,
                flyby_body_velocity,
                periapsis_radius,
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

    let departure_orbit_radius = dep_body.radius_km + *problem.departure_altitude_km;
    let departure_dv =
        match flyby::departure_delta_v(vars.launch_vinf.raw(), departure_orbit_radius, dep_body.mu)
        {
            Ok(result) => result.delta_v,
            Err(_) => return infeasible_result(vars, problem),
        };
    let v_inf_arrival = leg_results
        .last()
        .map(|leg| norm3(leg.v_inf_arr))
        .unwrap_or(f64::INFINITY);
    let Some(last_body_idx) = sequence.body_indices.last() else {
        return infeasible_result(vars, problem);
    };
    let (arrival_body_id, arrival_mu, arrival_radius_km, arrival_minimum_flyby_radius) =
        match provider.body(*last_body_idx) {
            Ok(body) => (
                body.body_id.as_str(),
                body.mu,
                body.radius_km,
                body.minimum_flyby_radius(),
            ),
            Err(_) => match problem.custom_target.as_ref() {
                Some(target) => (
                    target.body_id.as_str(),
                    target.mu,
                    target.radius_km,
                    target.radius_km + target.min_flyby_altitude_km,
                ),
                None => return infeasible_result(vars, problem),
            },
        };
    if problem.mission_mode == MgaMissionMode::AsteroidTarget
        && !is_asteroid_body_id(arrival_body_id)
    {
        return infeasible_result(vars, problem);
    };

    let arrival_dv = match problem.mission_mode {
        MgaMissionMode::TimeToAus => 0.0,
        _ => match terminal_arrival_cost(v_inf_arrival, arrival_mu, arrival_radius_km, problem) {
            Some(cost) => cost,
            None => return infeasible_result(vars, problem),
        },
    };
    let onboard_dv = total_dsm_dv + arrival_dv;

    let n_bodies = sequence.body_indices.len();
    let mut dv_breakdown = vec![0.0; n_bodies + 1];
    dv_breakdown[0] = vars.launch_vinf.raw();
    for (idx, leg_result) in leg_results.iter().enumerate() {
        dv_breakdown[idx + 1] = leg_result.dsm_dv_mag;
    }
    dv_breakdown[n_bodies] = arrival_dv;
    workspace.dv_breakdown = dv_breakdown.clone();

    let total_dv = match problem.mission_mode {
        MgaMissionMode::OrbitInsertion
        | MgaMissionMode::Rendezvous
        | MgaMissionMode::AsteroidTarget => onboard_dv,
        MgaMissionMode::TotalDvOrbitInsertion | MgaMissionMode::TotalDvRendezvous => {
            onboard_dv + vars.launch_vinf.raw()
        }
        MgaMissionMode::TimeToAus => match evaluate_time_to_aus(
            vars,
            problem,
            workspace,
            &leg_results,
            &dv_breakdown,
            arrival_mu,
            arrival_minimum_flyby_radius,
            n_flybys,
        ) {
            Ok(value) => value,
            Err(()) => return infeasible_result(vars, problem),
        },
    };

    MgaResult {
        trajectory_model: problem.trajectory_model,
        total_dv,
        onboard_dv,
        departure_dv,
        arrival_dv,
        total_dsm_dv,
        total_flyby_dv: 0.0,
        launch_vinf: vars.launch_vinf.raw(),
        c3_departure: vars.launch_vinf.raw() * vars.launch_vinf.raw(),
        v_inf_arrival,
        mission_mode: problem.mission_mode,
        legs: leg_results,
        flybys: flyby_results,
        feasible: true,
        t0: vars.t0.raw(),
        encounter_epochs,
        departure_state: launch_state,
        arrival_state: current_state,
        dv_breakdown,
        vrelin_vec: workspace.vrelin_vec.clone(),
        decision: vars.clone(),
    }
}

fn evaluate_time_to_aus(
    vars: &MgaVariables,
    problem: &MgaKernelProblem,
    workspace: &MgaEvaluationWorkspace,
    leg_results: &[super::results::MgaLegResult],
    dv_breakdown: &[f64],
    arrival_mu: f64,
    arrival_minimum_flyby_radius: f64,
    n_flybys: usize,
) -> Result<f64, ()> {
    let Some(config) = problem.time_to_aus else {
        return Err(());
    };
    let final_body_state = workspace.body_states.last().copied().unwrap_or([0.0; 6]);
    let final_body_velocity = [
        final_body_state[3],
        final_body_state[4],
        final_body_state[5],
    ];
    let terminal_rp = vars.rp[n_flybys].raw();
    if terminal_rp < arrival_minimum_flyby_radius {
        return Err(());
    }
    let terminal_flyby = match flyby::unpowered_flyby_gtop(
        leg_results
            .last()
            .map(|leg| leg.v_inf_arr)
            .unwrap_or([0.0; 3]),
        final_body_velocity,
        terminal_rp,
        vars.gamma[n_flybys],
        arrival_mu,
    ) {
        Ok(result) => result,
        Err(_) => return Err(()),
    };
    let au = 149_597_870.66;
    let v_scale = (problem.mu_central / au).sqrt();
    let t_scale = au / v_scale;
    let outgoing_velocity = add3(final_body_velocity, terminal_flyby.v_inf_out);
    let r_per_au = scale3(
        [
            final_body_state[0],
            final_body_state[1],
            final_body_state[2],
        ],
        1.0 / au,
    );
    let v_per_v = scale3(outgoing_velocity, 1.0 / v_scale);
    let time_nd = match time_to_distance(r_per_au, v_per_v, config.au_distance) {
        Ok(time) => time,
        Err(_) => return Err(()),
    };
    if (time_nd + 1.0).abs() < 1.0e-12 {
        return Ok(100_000.0);
    }
    let mut dv_penalty = 0.0;
    let total_dv_sum: f64 = dv_breakdown.iter().sum();
    if total_dv_sum > config.dv_total_limit {
        dv_penalty += total_dv_sum - config.dv_total_limit;
    }
    let onboard_sum: f64 = dv_breakdown.iter().skip(1).sum();
    if onboard_sum > config.dv_onboard_limit {
        dv_penalty += onboard_sum - config.dv_onboard_limit;
    }
    let total_tof_days = vars.tof.iter().map(|v| v.raw()).sum::<f64>() / 86_400.0;
    Ok((time_nd * t_scale / 86_400.0 + total_tof_days) / 365.25 + dv_penalty * 100.0)
}

fn build_launch_vinf(dep_body_state: [f64; 6], vars: &MgaVariables) -> Option<[f64; 3]> {
    if *vars.launch_vinf < 0.0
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
    Some(scale3(direction, vars.launch_vinf.raw()))
}
