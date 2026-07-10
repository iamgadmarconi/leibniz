use super::{
    domain::MgaMissionMode,
    leg,
    model::{build_encounter_epochs, has_valid_assigned_families, leg_family_for},
    objective::{
        flyby_penalty_coefficient, infeasible_result, is_asteroid_body_id, terminal_arrival_cost,
    },
    problem::{MgaEvaluationWorkspace, MgaKernelProblem},
    provider::MgaStateProvider,
    results::{MgaFlybyResult, MgaResult},
    variables::MgaVariables,
};
use crate::{
    dynamics::transfers::flyby,
    math::numerics::math::{dot3, norm3},
};

pub(super) fn evaluate_mga_trajectory(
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
        let leg_result = leg::evaluate_mga_leg(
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

    let Some(first_leg) = leg_results.first() else {
        return infeasible_result(vars, problem);
    };
    let launch_vinf = norm3(first_leg.v_inf_dep);
    let dep_body_idx = sequence.body_indices[0];
    let dep_body = match provider.body(dep_body_idx) {
        Ok(body) => body,
        Err(_) => return infeasible_result(vars, problem),
    };
    let departure_orbit_radius = dep_body.radius_km() + *problem.departure_altitude_km;
    let departure_dv =
        match flyby::departure_delta_v(launch_vinf, departure_orbit_radius, dep_body.mu()) {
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
        let turning_angle = turning_angle(v_inf_in, v_inf_out, vin, vout);
        let inverse =
            match flyby::powered_swingby_inverse(vin, vout, turning_angle, flyby_body.mu()) {
                Ok(result) => result,
                Err(_) => return infeasible_result(vars, problem),
            };
        let min_periapsis_radius = flyby_body.minimum_flyby_radius();
        if inverse.periapsis_radius < min_periapsis_radius {
            flyby_penalty += flyby_penalty_coefficient(flyby_body.body_id())
                * (min_periapsis_radius - inverse.periapsis_radius).abs();
        }
        if i < workspace.vrelin_vec.len() {
            workspace.vrelin_vec[i] = vin * vin;
        }
        total_flyby_dv += inverse.delta_v_periapsis;
        let (eccentricity, semi_major_axis, impact_parameter) = match (
            flyby::flyby_eccentricity(vin, inverse.periapsis_radius, flyby_body.mu()),
            flyby::flyby_semi_major_axis(vin, flyby_body.mu()),
            flyby::impact_parameter(vin, inverse.periapsis_radius, flyby_body.mu()),
        ) {
            (Ok(eccentricity), Ok(semi_major_axis), Ok(impact_parameter)) => {
                (eccentricity, semi_major_axis, impact_parameter)
            }
            _ => return infeasible_result(vars, problem),
        };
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
            eccentricity,
            semi_major_axis,
            impact_parameter,
            feasible: true,
        });
    }

    let v_inf_arrival = leg_results
        .last()
        .map(|leg| norm3(leg.v_inf_arr))
        .unwrap_or(f64::INFINITY);
    let Some(last_body_idx) = sequence.body_indices.last() else {
        return infeasible_result(vars, problem);
    };
    let (arrival_body_id, arrival_mu, arrival_radius_km) = match provider.body(*last_body_idx) {
        Ok(body) => (body.body_id(), body.mu(), body.radius_km()),
        Err(_) => return infeasible_result(vars, problem),
    };
    if problem.mission_mode == MgaMissionMode::AsteroidTarget
        && !is_asteroid_body_id(arrival_body_id)
    {
        return infeasible_result(vars, problem);
    }
    let arrival_dv =
        match terminal_arrival_cost(v_inf_arrival, arrival_mu, arrival_radius_km, problem) {
            Some(cost) => cost,
            None => return infeasible_result(vars, problem),
        };
    let onboard_dv = total_flyby_dv + arrival_dv;

    let mut objective_penalty = flyby_penalty;
    if let Some(cap) = launch_vinf_cap
        && cap.is_finite()
        && launch_vinf > cap
    {
        objective_penalty += launch_vinf - cap;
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
        t0: vars.t0.raw(),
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

fn turning_angle(v_inf_in: [f64; 3], v_inf_out: [f64; 3], vin: f64, vout: f64) -> f64 {
    let cos_turn = dot3(v_inf_in, v_inf_out) / (vin * vout);
    cos_turn.clamp(-1.0, 1.0).acos()
}
