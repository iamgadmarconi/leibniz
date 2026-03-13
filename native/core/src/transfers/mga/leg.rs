use crate::transfers::lambert::request::LambertRequest;
use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};
use crate::transfers::LambertService;

use super::propagation::{
    cross3, norm3, position_of, propagate_two_body_state, state_from_parts, sub3, velocity_of,
};
use super::types::{LambertFamily, MgaLegResult};

/// Evaluate a GTOP-style leg:
/// 1. Propagate from the encounter patch point to the DSM point.
/// 2. Solve Lambert from the DSM point to the next encounter.
/// 3. Charge the DSM as the velocity discontinuity at the DSM point.
pub fn evaluate_leg(
    departure_state: [f64; 6],
    departure_body_state: [f64; 6],
    arrival_body_state: [f64; 6],
    departure_epoch: f64,
    arrival_epoch: f64,
    alpha: f64,
    family: Option<LambertFamily>,
    mu: f64,
) -> MgaLegResult {
    let tof_seconds = arrival_epoch - departure_epoch;
    if tof_seconds <= 0.0 || !tof_seconds.is_finite() {
        return infeasible_leg_result(
            departure_epoch,
            arrival_epoch,
            family.unwrap_or(default_reference_family()),
        );
    }

    let tof1 = alpha * tof_seconds;
    let tof2 = (1.0 - alpha) * tof_seconds;
    if tof1 <= 1.0 || tof2 <= 1.0 || !alpha.is_finite() {
        return infeasible_leg_result(
            departure_epoch,
            arrival_epoch,
            family.unwrap_or(default_reference_family()),
        );
    }

    let dsm_state_pre = match propagate_two_body_state(departure_state, tof1, mu) {
        Ok(state) => state,
        Err(_) => {
            return infeasible_leg_result(
                departure_epoch,
                arrival_epoch,
                family.unwrap_or(default_reference_family()),
            );
        }
    };
    let dsm_position = position_of(dsm_state_pre);
    let dsm_velocity_pre = velocity_of(dsm_state_pre);

    let arrival_position = [
        arrival_body_state[0],
        arrival_body_state[1],
        arrival_body_state[2],
    ];
    let family =
        family.unwrap_or_else(|| reference_family_from_geometry(dsm_position, arrival_position));
    let request = LambertRequest {
        r1: dsm_position,
        r2: arrival_position,
        tof_seconds: tof2,
        revolutions: family.revolutions,
        mu,
        prograde: true,
        path: family.path,
        branch: family.branch,
    };
    let solution = match LambertService::solve(request) {
        Ok(solution) => solution,
        Err(_) => return infeasible_leg_result(departure_epoch, arrival_epoch, family),
    };

    let dsm_state_post = state_from_parts(dsm_position, solution.v1);
    let arrival_state = state_from_parts(arrival_position, solution.v2);
    let departure_body_velocity = [
        departure_body_state[3],
        departure_body_state[4],
        departure_body_state[5],
    ];
    let arrival_body_velocity = [
        arrival_body_state[3],
        arrival_body_state[4],
        arrival_body_state[5],
    ];
    let dsm_delta_v = sub3(solution.v1, dsm_velocity_pre);

    MgaLegResult {
        departure_epoch,
        arrival_epoch,
        dsm_epoch: departure_epoch + tof1,
        tof_seconds,
        alpha,
        family,
        departure_state,
        dsm_state_pre,
        dsm_state_post,
        arrival_state,
        v_inf_dep: sub3(velocity_of(departure_state), departure_body_velocity),
        v_inf_arr: sub3(solution.v2, arrival_body_velocity),
        dsm_delta_v,
        dsm_dv_mag: norm3(dsm_delta_v),
        feasible: true,
    }
}

/// Evaluate a plain MGA Lambert leg with no deep-space maneuver.
pub fn evaluate_plain_leg(
    departure_body_state: [f64; 6],
    arrival_body_state: [f64; 6],
    departure_epoch: f64,
    arrival_epoch: f64,
    family: Option<LambertFamily>,
    mu: f64,
) -> MgaLegResult {
    let tof_seconds = arrival_epoch - departure_epoch;
    if tof_seconds <= 0.0 || !tof_seconds.is_finite() {
        return infeasible_leg_result(
            departure_epoch,
            arrival_epoch,
            family.unwrap_or(default_reference_family()),
        );
    }

    let departure_position = [
        departure_body_state[0],
        departure_body_state[1],
        departure_body_state[2],
    ];
    let arrival_position = [
        arrival_body_state[0],
        arrival_body_state[1],
        arrival_body_state[2],
    ];
    let family = family
        .unwrap_or_else(|| reference_family_from_geometry(departure_position, arrival_position));
    let request = LambertRequest {
        r1: departure_position,
        r2: arrival_position,
        tof_seconds,
        revolutions: family.revolutions,
        mu,
        prograde: true,
        path: family.path,
        branch: family.branch,
    };
    let solution = match LambertService::solve(request) {
        Ok(solution) => solution,
        Err(_) => return infeasible_leg_result(departure_epoch, arrival_epoch, family),
    };

    let departure_state = state_from_parts(departure_position, solution.v1);
    let arrival_state = state_from_parts(arrival_position, solution.v2);
    let departure_body_velocity = [
        departure_body_state[3],
        departure_body_state[4],
        departure_body_state[5],
    ];
    let arrival_body_velocity = [
        arrival_body_state[3],
        arrival_body_state[4],
        arrival_body_state[5],
    ];

    MgaLegResult {
        departure_epoch,
        arrival_epoch,
        dsm_epoch: departure_epoch,
        tof_seconds,
        alpha: 0.0,
        family,
        departure_state,
        dsm_state_pre: [0.0; 6],
        dsm_state_post: [0.0; 6],
        arrival_state,
        v_inf_dep: sub3(solution.v1, departure_body_velocity),
        v_inf_arr: sub3(solution.v2, arrival_body_velocity),
        dsm_delta_v: [0.0; 3],
        dsm_dv_mag: 0.0,
        feasible: true,
    }
}

pub fn default_reference_family() -> LambertFamily {
    LambertFamily {
        revolutions: 0,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    }
}

pub fn reference_family_from_geometry(r1: [f64; 3], r2: [f64; 3]) -> LambertFamily {
    let cross_z = cross3(r1, r2)[2];
    // PaGMO heuristic: cross(r_dsm, r_arrival).z > 0 → lw=0, else lw=1
    let pagmo_long_way = cross_z <= 0.0;
    // The Izzo solver flips ll (and the tangential basis) when the orbit
    // plane normal has negative z. Since normal_z shares the sign of cross_z,
    // the mapping from PaGMO's lw to our TransferPath is an XOR:
    //   lw=0, normal>=0 → ShortWay    lw=1, normal>=0 → LongWay
    //   lw=0, normal<0  → LongWay     lw=1, normal<0  → ShortWay
    let solver_flips = cross_z < 0.0;
    let path = if pagmo_long_way == solver_flips {
        TransferPath::ShortWay
    } else {
        TransferPath::LongWay
    };
    LambertFamily {
        revolutions: 0,
        path,
        branch: MultiRevBranch::Right,
    }
}

fn infeasible_leg_result(
    departure_epoch: f64,
    arrival_epoch: f64,
    family: LambertFamily,
) -> MgaLegResult {
    MgaLegResult {
        departure_epoch,
        arrival_epoch,
        dsm_epoch: departure_epoch,
        tof_seconds: (arrival_epoch - departure_epoch).max(0.0),
        alpha: 0.0,
        family,
        departure_state: [0.0; 6],
        dsm_state_pre: [0.0; 6],
        dsm_state_post: [0.0; 6],
        arrival_state: [0.0; 6],
        v_inf_dep: [0.0; 3],
        v_inf_arr: [0.0; 3],
        dsm_delta_v: [0.0; 3],
        dsm_dv_mag: 0.0,
        feasible: false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

    const MU_SUN: f64 = 132_712_440_041.94;

    #[test]
    fn leg_evaluation_produces_finite_quantities() {
        let departure_body = [149_597_870.7, 0.0, 0.0, 0.0, 29.78, 0.0];
        let departure_state = [149_597_870.7, 0.0, 0.0, 2.5, 31.1, 0.1];
        let a_mars = 227_939_200.0_f64;
        let theta = std::f64::consts::FRAC_PI_4;
        let v_mars = (MU_SUN / a_mars).sqrt();
        let arrival_body = [
            a_mars * theta.cos(),
            a_mars * theta.sin(),
            0.0,
            -v_mars * theta.sin(),
            v_mars * theta.cos(),
            0.0,
        ];
        let family = LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };
        let result = evaluate_leg(
            departure_state,
            departure_body,
            arrival_body,
            0.0,
            250.0 * 86400.0,
            0.5,
            Some(family),
            MU_SUN,
        );
        assert!(result.feasible, "leg should be feasible");
        assert!(result.dsm_dv_mag.is_finite());
        assert!(norm3(result.v_inf_dep).is_finite());
        assert!(norm3(result.v_inf_arr).is_finite());
    }

    #[test]
    fn plain_leg_evaluation_produces_finite_quantities() {
        let departure_body = [149_597_870.7, 0.0, 0.0, 0.0, 29.78, 0.0];
        let a_mars = 227_939_200.0_f64;
        let theta = std::f64::consts::FRAC_PI_4;
        let v_mars = (MU_SUN / a_mars).sqrt();
        let arrival_body = [
            a_mars * theta.cos(),
            a_mars * theta.sin(),
            0.0,
            -v_mars * theta.sin(),
            v_mars * theta.cos(),
            0.0,
        ];
        let family = LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };
        let result = evaluate_plain_leg(
            departure_body,
            arrival_body,
            0.0,
            250.0 * 86400.0,
            Some(family),
            MU_SUN,
        );
        assert!(result.feasible, "plain leg should be feasible");
        assert_eq!(result.dsm_dv_mag, 0.0);
        assert!(norm3(result.v_inf_dep).is_finite());
        assert!(norm3(result.v_inf_arr).is_finite());
    }
}
