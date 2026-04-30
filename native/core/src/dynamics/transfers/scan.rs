use std::sync::Arc;

use crate::{
    dynamics::{
        dynamics::providers::EnvironmentQuery,
        transfers::{
            MultiRevBranch, TransferPath,
            kepler::ic2par_true_anomaly,
            lambert::porkchop::{
                LambertPorkchopRequest, build_departure_grid, find_best_cell, solve_porkchop,
            },
        },
    },
    math::numerics::math::{norm3, orbital_period, position, velocity},
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Clone)]
pub(crate) struct PlanningBodyTransferScanRequest {
    pub state: [f64; 6],
    pub epoch: f64,
    pub mu: f64,
    pub body: String,
    pub earliest_epoch: f64,
    pub latest_epoch: f64,
    pub include_arrival_dv: bool,
    pub time_origin_epoch: f64,
    pub environment: Arc<dyn EnvironmentQuery>,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct BodyTransferScan {
    pub dep_offset: f64,
    pub tof: f64,
    pub target_position: [f64; 3],
    pub target_velocity: [f64; 3],
    pub best_c3: Option<f64>,
}

pub(crate) fn scan_state_to_body(
    request: PlanningBodyTransferScanRequest,
) -> LeibnizResult<BodyTransferScan> {
    let body_id = request.body.trim().to_ascii_lowercase();
    let provider = request
        .environment
        .body_provider_by_name(&body_id)
        .ok_or_else(|| {
            LeibnizError::validation(format!("body '{body_id}' not found in ephemeris"))
        })?;

    let (r, v) = crate::math::numerics::math::split_pos_vel(&request.state);

    let r1 = norm3(r);
    let body_now = provider.state_at(request.epoch - request.time_origin_epoch);
    let r2 = norm3(position(&body_now));
    let a_t = (r1 + r2) / 2.0;
    let hohmann_tof = std::f64::consts::PI * (a_t.powi(3) / request.mu).sqrt();

    let sc_period = {
        let elements = ic2par_true_anomaly(r, v, request.mu);
        orbital_period(elements.sma.abs(), request.mu)
    };
    let body_period = {
        let body_state = provider.state_at(request.epoch - request.time_origin_epoch);
        let (body_r, body_v) = crate::math::numerics::math::split_pos_vel(&body_state);
        let body_elements = ic2par_true_anomaly(body_r, body_v, request.mu);
        orbital_period(body_elements.sma.abs(), request.mu)
    };
    let dep_span = (body_period * 0.05)
        .max(sc_period)
        .min(request.latest_epoch - request.epoch);

    let (departure_states, departures) =
        build_departure_grid(r, v, request.mu, request.epoch, dep_span, 501);

    let n_arr = 501;
    let mut arr_start = (request.epoch + hohmann_tof * 0.5)
        .max(request.earliest_epoch)
        .max(request.epoch + 1.0);
    let mut arr_end = (request.epoch + hohmann_tof * 2.0).min(request.latest_epoch);
    if arr_end <= arr_start {
        arr_start = request.earliest_epoch.max(request.epoch + 1.0);
        arr_end = request.latest_epoch;
    }
    let arr_dt = (arr_end - arr_start) / (n_arr - 1).max(1) as f64;

    let mut arrival_states = Vec::with_capacity(n_arr);
    let mut arrivals = Vec::with_capacity(n_arr);
    for index in 0..n_arr {
        let epoch = arr_start + arr_dt * index as f64;
        let state = provider.state_at(epoch - request.time_origin_epoch);
        if state.iter().all(|value| value.is_finite()) {
            arrival_states.push(state);
            arrivals.push(epoch);
        }
    }

    if arrival_states.is_empty() {
        return Err(LeibnizError::validation(
            "no finite body states in the arrival window - ephemeris may not cover this range",
        ));
    }

    let porkchop = solve_porkchop(LambertPorkchopRequest {
        departure_states,
        arrival_states: arrival_states.clone(),
        departures: departures.clone(),
        arrivals: arrivals.clone(),
        mu: request.mu,
        revolutions: 0,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    })?;
    let best = find_best_cell(&porkchop, request.include_arrival_dv);
    let best_tof = arrivals[best.arr_idx] - departures[best.dep_idx];
    let best_dep_t = departures[best.dep_idx] - request.epoch;
    let arrival_state = arrival_states[best.arr_idx];

    Ok(BodyTransferScan {
        dep_offset: best_dep_t,
        tof: best_tof,
        target_position: position(&arrival_state),
        target_velocity: velocity(&arrival_state),
        best_c3: porkchop.best_c3_departure,
    })
}
