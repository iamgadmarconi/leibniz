use super::{
    domain::MgaMissionMode, problem::MgaKernelProblem, results::MgaResult, variables::MgaVariables,
};
use crate::environment::bodies::BodyRegistryKey;

pub(super) fn terminal_arrival_cost(
    v_inf_arrival: f64,
    arrival_mu: f64,
    arrival_radius_km: f64,
    problem: &MgaKernelProblem,
) -> Option<f64> {
    match problem.mission_mode {
        MgaMissionMode::OrbitInsertion | MgaMissionMode::TotalDvOrbitInsertion => {
            let rp_target = arrival_radius_km + *problem.arrival_altitude_km;
            let e_target = problem.arrival_eccentricity;
            if !rp_target.is_finite()
                || rp_target <= arrival_radius_km
                || !(0.0..1.0).contains(&e_target)
            {
                return None;
            }
            let v_per = (v_inf_arrival * v_inf_arrival + 2.0 * arrival_mu / rp_target).sqrt();
            let capture_term =
                2.0 * arrival_mu / rp_target - arrival_mu / rp_target * (1.0 - e_target);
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

pub(super) fn is_asteroid_body_id(body_id: &BodyRegistryKey) -> bool {
    let Some(rest) = body_id.as_str().strip_prefix("ast_") else {
        return false;
    };
    !rest.is_empty() && rest.chars().all(|ch| ch.is_ascii_digit())
}

pub(super) fn flyby_penalty_coefficient(body_id: &BodyRegistryKey) -> f64 {
    match body_id.as_str() {
        "jupiter" => 0.001,
        "venus" | "earth" | "mars" | "saturn" => 0.01,
        _ => 0.01,
    }
}

pub(super) fn infeasible_result(vars: &MgaVariables, problem: &MgaKernelProblem) -> MgaResult {
    let n_bodies = problem.sequence.body_indices.len();
    MgaResult {
        trajectory_model: problem.trajectory_model,
        total_dv: f64::INFINITY,
        onboard_dv: f64::INFINITY,
        departure_dv: f64::INFINITY,
        arrival_dv: f64::INFINITY,
        total_dsm_dv: f64::INFINITY,
        total_flyby_dv: f64::INFINITY,
        launch_vinf: vars.launch_vinf.raw(),
        c3_departure: f64::INFINITY,
        v_inf_arrival: f64::INFINITY,
        mission_mode: problem.mission_mode,
        legs: vec![],
        flybys: vec![],
        feasible: false,
        t0: vars.t0.raw(),
        encounter_epochs: vec![],
        departure_state: [0.0; 6],
        arrival_state: [0.0; 6],
        dv_breakdown: vec![0.0; n_bodies + 1],
        vrelin_vec: vec![0.0; problem.sequence.n_flybys()],
        decision: vars.clone(),
    }
}
