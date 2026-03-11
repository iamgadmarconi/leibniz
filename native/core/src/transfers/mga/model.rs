use crate::transfers::flyby;
/// MGADSM trajectory model: evaluates a full multi-gravity-assist trajectory
/// with deep-space maneuvers for a given set of decision variables.
use crate::transfers::lambert::helpers::norm3;

use super::leg;
use super::types::{
    BodyEphemerisTable, MgaDsmResult, MgaDsmVariables, MgaOptimizeOptions, SequenceSpec,
};

/// Evaluate the full MGADSM trajectory for the given decision variables.
///
/// Returns the total delta-V and per-leg/flyby details. This is the function
/// that the optimizer calls repeatedly.
pub fn evaluate(
    vars: &MgaDsmVariables,
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
) -> MgaDsmResult {
    let n_legs = sequence.n_legs();
    let n_flybys = sequence.n_flybys();

    if n_legs == 0 {
        return infeasible_result(vars.t0);
    }

    // Compute encounter epochs
    let mut encounter_epochs = Vec::with_capacity(n_flybys + 2);
    encounter_epochs.push(vars.t0);
    let mut t = vars.t0;
    for &tof in &vars.tof {
        t += tof;
        encounter_epochs.push(t);
    }

    // Evaluate each leg
    let mut leg_results = Vec::with_capacity(n_legs);
    let mut total_dsm_dv = 0.0;

    for i in 0..n_legs {
        let dep_body_idx = sequence.body_indices[i];
        let arr_body_idx = sequence.body_indices[i + 1];
        let dep_ephem = &ephemeris[dep_body_idx];
        let arr_ephem = &ephemeris[arr_body_idx];

        let t_dep = encounter_epochs[i];
        let t_arr = encounter_epochs[i + 1];

        let dep_state = dep_ephem.state_at(t_dep);
        let arr_state = arr_ephem.state_at(t_arr);

        let r_dep = [dep_state[0], dep_state[1], dep_state[2]];
        let v_dep_body = [dep_state[3], dep_state[4], dep_state[5]];
        let r_arr = [arr_state[0], arr_state[1], arr_state[2]];
        let v_arr_body = [arr_state[3], arr_state[4], arr_state[5]];

        let tof = vars.tof[i];
        let eta = vars.eta[i];
        let dsm_dv = vars.dsm_dv[i];
        let dsm_mag = norm3(dsm_dv);

        let result = if dsm_mag > 1.0e-12 {
            leg::evaluate_leg_with_dsm(
                r_dep,
                v_dep_body,
                r_arr,
                v_arr_body,
                tof,
                eta,
                dsm_dv,
                options.mu_central,
            )
        } else {
            leg::evaluate_leg_no_dsm(
                r_dep,
                v_dep_body,
                r_arr,
                v_arr_body,
                tof,
                options.mu_central,
            )
        };

        if !result.feasible {
            return infeasible_result(vars.t0);
        }

        total_dsm_dv += result.dsm_dv_mag;
        leg_results.push(result);
    }

    // Process flybys: check v-infinity matching and compute turning angles
    let mut flyby_turning_angles = Vec::with_capacity(n_flybys);

    for i in 0..n_flybys {
        let flyby_body_idx = sequence.body_indices[i + 1];
        let flyby_ephem = &ephemeris[flyby_body_idx];
        let r_p = vars.rp[i];

        // Check minimum flyby altitude
        if r_p < flyby_ephem.radius_km + flyby_ephem.min_flyby_altitude_km {
            return infeasible_result(vars.t0);
        }

        let v_inf_in_mag = norm3(leg_results[i].v_inf_arr);
        if v_inf_in_mag < 1.0e-10 {
            return infeasible_result(vars.t0);
        }

        match flyby::turning_angle(v_inf_in_mag, r_p, flyby_ephem.mu) {
            Ok(delta) => flyby_turning_angles.push(delta),
            Err(_) => return infeasible_result(vars.t0),
        }
    }

    // Departure delta-V
    let v_inf_dep_mag = norm3(leg_results[0].v_inf_dep);
    let dep_body = &ephemeris[sequence.body_indices[0]];
    let departure_dv = if options.include_departure_dv {
        let orbit_radius = dep_body.radius_km + options.departure_altitude_km;
        match flyby::departure_delta_v(v_inf_dep_mag, orbit_radius, dep_body.mu) {
            Ok(result) => result.delta_v,
            Err(_) => return infeasible_result(vars.t0),
        }
    } else {
        0.0
    };

    // Arrival delta-V
    let v_inf_arr_mag = norm3(leg_results[n_legs - 1].v_inf_arr);
    let arr_body = &ephemeris[*sequence.body_indices.last().unwrap()];
    let arrival_dv = if options.include_arrival_dv {
        let orbit_radius = arr_body.radius_km + options.arrival_altitude_km;
        match flyby::arrival_delta_v(v_inf_arr_mag, orbit_radius, arr_body.mu) {
            Ok(result) => result.delta_v,
            Err(_) => return infeasible_result(vars.t0),
        }
    } else {
        0.0
    };

    let total_dv = departure_dv + total_dsm_dv + arrival_dv;

    MgaDsmResult {
        total_dv,
        departure_dv,
        arrival_dv,
        legs: leg_results,
        flyby_turning_angles,
        feasible: true,
        t0: vars.t0,
        encounter_epochs,
    }
}

fn infeasible_result(t0: f64) -> MgaDsmResult {
    MgaDsmResult {
        total_dv: f64::INFINITY,
        departure_dv: f64::INFINITY,
        arrival_dv: f64::INFINITY,
        legs: vec![],
        flyby_turning_angles: vec![],
        feasible: false,
        t0,
        encounter_epochs: vec![],
    }
}
