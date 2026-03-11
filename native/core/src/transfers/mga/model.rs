use std::f64::consts::{FRAC_PI_2, PI};

use crate::transfers::flyby;

use super::leg;
use super::propagation::{add3, cross3, norm3, normalize3, scale3, state_from_parts};
use super::types::{
    BodyEphemerisTable, LambertFamily, MgaDsmResult, MgaDsmVariables, MgaFlybyResult,
    MgaMissionMode, MgaOptimizeOptions, SequenceSpec,
};

/// Evaluate the full GTOP-style MGADSM trajectory for the given continuous
/// variables and discrete Lambert-family assignment.
pub fn evaluate(
    vars: &MgaDsmVariables,
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    options: &MgaOptimizeOptions,
    families: &[LambertFamily],
) -> MgaDsmResult {
    let n_legs = sequence.n_legs();
    let n_flybys = sequence.n_flybys();

    if n_legs == 0
        || vars.tof.len() != n_legs
        || vars.alpha.len() != n_legs
        || vars.rp.len() != n_flybys
        || vars.gamma.len() != n_flybys
        || families.len() != n_legs
    {
        return infeasible_result(vars, options.mission_mode);
    }

    let mut encounter_epochs = Vec::with_capacity(n_flybys + 2);
    encounter_epochs.push(vars.t0);
    let mut t = vars.t0;
    for &tof in &vars.tof {
        if !tof.is_finite() || tof <= 0.0 {
            return infeasible_result(vars, options.mission_mode);
        }
        t += tof;
        encounter_epochs.push(t);
    }

    let dep_body_idx = sequence.body_indices[0];
    let dep_body = &ephemeris[dep_body_idx];
    let dep_body_state = dep_body.state_at(vars.t0);
    let launch_vinf_vec = match build_launch_vinf(dep_body_state, vars) {
        Some(v) => v,
        None => return infeasible_result(vars, options.mission_mode),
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
        let dep_body_state = ephemeris[sequence.body_indices[i]].state_at(encounter_epochs[i]);
        let arr_body_idx = sequence.body_indices[i + 1];
        let arr_body = &ephemeris[arr_body_idx];
        let arr_body_state = arr_body.state_at(encounter_epochs[i + 1]);

        let leg_result = leg::evaluate_leg(
            current_state,
            dep_body_state,
            arr_body_state,
            encounter_epochs[i],
            encounter_epochs[i + 1],
            vars.alpha[i],
            families[i],
            options.mu_central,
        );
        if !leg_result.feasible {
            return infeasible_result(vars, options.mission_mode);
        }

        total_dsm_dv += leg_result.dsm_dv_mag;

        if i < n_flybys {
            let r_p = vars.rp[i];
            if r_p < arr_body.radius_km + arr_body.min_flyby_altitude_km {
                return infeasible_result(vars, options.mission_mode);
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
                Err(_) => return infeasible_result(vars, options.mission_mode),
            };
            flyby_results.push(MgaFlybyResult {
                epoch: encounter_epochs[i + 1],
                body_index: arr_body_idx,
                body_state: arr_body_state,
                v_inf_in: leg_result.v_inf_arr,
                v_inf_out: flyby_result.v_inf_out,
                periapsis_radius: flyby_result.periapsis_radius,
                gamma: vars.gamma[i],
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

    let departure_orbit_radius = dep_body.radius_km + options.departure_altitude_km;
    let departure_dv =
        match flyby::departure_delta_v(vars.launch_vinf, departure_orbit_radius, dep_body.mu) {
            Ok(result) => result.delta_v,
            Err(_) => return infeasible_result(vars, options.mission_mode),
        };
    let v_inf_arrival = leg_results
        .last()
        .map(|leg| norm3(leg.v_inf_arr))
        .unwrap_or(f64::INFINITY);
    let arr_body = &ephemeris[*sequence.body_indices.last().unwrap()];
    if options.mission_mode == MgaMissionMode::AsteroidTarget
        && !is_asteroid_body_id(&arr_body.body_id)
    {
        return infeasible_result(vars, options.mission_mode);
    }
    let arrival_dv = match terminal_arrival_cost(v_inf_arrival, arr_body, options) {
        Some(cost) => cost,
        None => return infeasible_result(vars, options.mission_mode),
    };
    let onboard_dv = total_dsm_dv + arrival_dv;
    let total_dv = match options.mission_mode {
        MgaMissionMode::OrbitInsertion
        | MgaMissionMode::Rendezvous
        | MgaMissionMode::AsteroidTarget => onboard_dv,
        MgaMissionMode::TotalDvOrbitInsertion | MgaMissionMode::TotalDvRendezvous => {
            onboard_dv + vars.launch_vinf
        }
    };

    MgaDsmResult {
        total_dv,
        onboard_dv,
        departure_dv,
        arrival_dv,
        total_dsm_dv,
        launch_vinf: vars.launch_vinf,
        c3_departure: vars.launch_vinf * vars.launch_vinf,
        v_inf_arrival,
        mission_mode: options.mission_mode,
        legs: leg_results,
        flybys: flyby_results,
        feasible: true,
        t0: vars.t0,
        encounter_epochs,
        departure_state: launch_state,
        arrival_state: current_state,
        decision: vars.clone(),
    }
}

fn build_launch_vinf(dep_body_state: [f64; 6], vars: &MgaDsmVariables) -> Option<[f64; 3]> {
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
    options: &MgaOptimizeOptions,
) -> Option<f64> {
    match options.mission_mode {
        MgaMissionMode::OrbitInsertion | MgaMissionMode::TotalDvOrbitInsertion => {
            let rp_target = arrival_body.radius_km + options.arrival_altitude_km;
            let e_target = options.arrival_eccentricity;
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
    }
}

fn is_asteroid_body_id(body_id: &str) -> bool {
    let lower = body_id.trim().to_ascii_lowercase();
    let Some(rest) = lower.strip_prefix("ast_") else {
        return false;
    };
    !rest.is_empty() && rest.chars().all(|ch| ch.is_ascii_digit())
}

fn infeasible_result(vars: &MgaDsmVariables, mission_mode: MgaMissionMode) -> MgaDsmResult {
    MgaDsmResult {
        total_dv: f64::INFINITY,
        onboard_dv: f64::INFINITY,
        departure_dv: f64::INFINITY,
        arrival_dv: f64::INFINITY,
        total_dsm_dv: f64::INFINITY,
        launch_vinf: vars.launch_vinf,
        c3_departure: f64::INFINITY,
        v_inf_arrival: f64::INFINITY,
        mission_mode,
        legs: vec![],
        flybys: vec![],
        feasible: false,
        t0: vars.t0,
        encounter_epochs: vec![],
        departure_state: [0.0; 6],
        arrival_state: [0.0; 6],
        decision: vars.clone(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};
    use crate::transfers::mga::propagation::norm3;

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
        let sequence = SequenceSpec {
            body_indices: vec![0, 1, 2],
        };
        let vars = MgaDsmVariables {
            t0: 20.0 * DAY,
            launch_vinf: 3.5,
            launch_dir_u: 0.25,
            launch_dir_v: 0.65,
            tof: vec![130.0 * DAY, 240.0 * DAY],
            alpha: vec![0.35, 0.5],
            rp: vec![7_500.0],
            gamma: vec![0.45],
        };
        let options = MgaOptimizeOptions {
            mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
            ..Default::default()
        };
        let families = vec![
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
        ];

        let result = evaluate(&vars, &sequence, &ephemeris, &options, &families);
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
        let sequence = SequenceSpec {
            body_indices: vec![0, 2],
        };
        let vars = MgaDsmVariables {
            t0: 15.0 * DAY,
            launch_vinf: 2.8,
            launch_dir_u: 0.15,
            launch_dir_v: 0.55,
            tof: vec![250.0 * DAY],
            alpha: vec![0.45],
            rp: vec![],
            gamma: vec![],
        };
        let family = vec![LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        }];
        let insertion = evaluate(
            &vars,
            &sequence,
            &ephemeris,
            &MgaOptimizeOptions {
                mission_mode: MgaMissionMode::OrbitInsertion,
                ..Default::default()
            },
            &family,
        );
        let total = evaluate(
            &vars,
            &sequence,
            &ephemeris,
            &MgaOptimizeOptions {
                mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
                ..Default::default()
            },
            &family,
        );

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
        let sequence = SequenceSpec {
            body_indices: vec![0, 3],
        };
        let vars = MgaDsmVariables {
            t0: 18.0 * DAY,
            launch_vinf: 2.2,
            launch_dir_u: 0.2,
            launch_dir_v: 0.4,
            tof: vec![280.0 * DAY],
            alpha: vec![0.55],
            rp: vec![],
            gamma: vec![],
        };
        let family = vec![LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        }];
        let result = evaluate(
            &vars,
            &sequence,
            &ephemeris,
            &MgaOptimizeOptions {
                mission_mode: MgaMissionMode::AsteroidTarget,
                ..Default::default()
            },
            &family,
        );

        assert!(
            result.feasible,
            "asteroid target trajectory should be feasible"
        );
        assert!(
            (result.arrival_dv - result.v_inf_arrival).abs() < 1.0e-8,
            "asteroid target arrival cost should equal rendezvous speed",
        );
    }
}
