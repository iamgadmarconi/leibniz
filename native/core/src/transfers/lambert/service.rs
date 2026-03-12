use crate::errors::{LeibnizError, LeibnizResult};

use super::helpers::{dot3, norm3, sub3};
use super::izzo;
use super::lancaster_blanchard;
use super::request::{LambertPorkchopRequest, LambertRequest};
use super::types::{LambertPorkchopSolution, LambertSolution, LambertSolveError};

pub struct LambertService;

impl LambertService {
    pub fn solve(request: LambertRequest) -> LeibnizResult<LambertSolution> {
        request.validate()?;
        match izzo::solve(&request) {
            Ok(solution) => Ok(solution),
            Err(LambertSolveError::DegenerateGeometry(message)) => {
                Err(LeibnizError::validation(message))
            }
            Err(_) => lancaster_blanchard::solve(&request).map_err(map_solve_error),
        }
    }

    pub fn solve_porkchop(
        request: LambertPorkchopRequest,
    ) -> LeibnizResult<LambertPorkchopSolution> {
        request.validate()?;

        let n_departures = request.departure_states.len();
        let n_arrivals = request.arrival_states.len();
        let grid_len = n_departures * n_arrivals;
        let mut c3_departure_grid = vec![f64::NAN; grid_len];
        let mut v_inf_arrival_grid = vec![f64::NAN; grid_len];
        let mut tof_days_grid = vec![f64::NAN; grid_len];
        let mut feasible_count = 0usize;
        let mut best_departure_index = None;
        let mut best_arrival_index = None;
        let mut best_c3_departure = f64::INFINITY;
        let mut best_v_inf_arrival = f64::NAN;
        let mut best_tof_days = f64::NAN;

        for (arrival_idx, (arrival_et, arrival_state)) in request
            .arrival_ets
            .iter()
            .zip(request.arrival_states.iter())
            .enumerate()
        {
            let arrival_position = [arrival_state[0], arrival_state[1], arrival_state[2]];
            let arrival_velocity_body = [arrival_state[3], arrival_state[4], arrival_state[5]];

            for (departure_idx, (departure_et, departure_state)) in request
                .departure_ets
                .iter()
                .zip(request.departure_states.iter())
                .enumerate()
            {
                let flat_idx = arrival_idx * n_departures + departure_idx;
                let tof_seconds = *arrival_et - *departure_et;
                if !tof_seconds.is_finite() || tof_seconds <= 0.0 {
                    continue;
                }

                let tof_days = tof_seconds / 86_400.0;
                tof_days_grid[flat_idx] = tof_days;

                let lambert_request = LambertRequest {
                    r1: [departure_state[0], departure_state[1], departure_state[2]],
                    r2: arrival_position,
                    tof_seconds,
                    revolutions: request.revolutions,
                    mu: request.mu,
                    prograde: request.prograde,
                    path: request.path,
                    branch: request.branch,
                };

                let solution = match Self::solve(lambert_request) {
                    Ok(solution) => solution,
                    Err(LeibnizError::Validation(_)) => continue,
                    Err(error) => return Err(error),
                };

                let departure_velocity_body =
                    [departure_state[3], departure_state[4], departure_state[5]];
                let v_inf_departure = sub3(solution.v1, departure_velocity_body);
                let v_inf_arrival = sub3(solution.v2, arrival_velocity_body);
                let c3_departure = dot3(v_inf_departure, v_inf_departure);
                let v_inf_arrival_mag = norm3(v_inf_arrival);

                c3_departure_grid[flat_idx] = c3_departure;
                v_inf_arrival_grid[flat_idx] = v_inf_arrival_mag;
                feasible_count += 1;

                if c3_departure < best_c3_departure {
                    best_c3_departure = c3_departure;
                    best_v_inf_arrival = v_inf_arrival_mag;
                    best_tof_days = tof_days;
                    best_departure_index = Some(departure_idx);
                    best_arrival_index = Some(arrival_idx);
                }
            }
        }

        Ok(LambertPorkchopSolution {
            c3_departure_grid,
            v_inf_arrival_grid,
            tof_days_grid,
            n_departures,
            n_arrivals,
            feasible_count,
            best_departure_index,
            best_arrival_index,
            best_c3_departure: best_departure_index.map(|_| best_c3_departure),
            best_v_inf_arrival: best_departure_index.map(|_| best_v_inf_arrival),
            best_tof_days: best_departure_index.map(|_| best_tof_days),
        })
    }
}

fn map_solve_error(error: LambertSolveError) -> LeibnizError {
    match error {
        LambertSolveError::DegenerateGeometry(message) | LambertSolveError::NoSolution(message) => {
            LeibnizError::validation(message)
        }
        LambertSolveError::NumericalFailure(message) => LeibnizError::Runtime(message),
    }
}

#[cfg(test)]
mod tests {
    use super::LambertService;
    use crate::transfers::lambert::{izzo, lancaster_blanchard};
    use crate::transfers::lambert::request::{LambertPorkchopRequest, LambertRequest};
    use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

    #[test]
    fn matches_reference_single_revolution_velocities() {
        let request = LambertRequest {
            r1: [5000.0, 10000.0, 2100.0],
            r2: [-14600.0, 2500.0, 7000.0],
            tof_seconds: 3600.0,
            revolutions: 0,
            mu: 398600.4418,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };

        let solution = LambertService::solve(request).expect("Lambert solution should converge");
        let expected_v1 = [-5.992495020058077, 1.9253667141904018, 3.245638050488973];
        let expected_v2 = [-3.3124585029940894, -4.196619007811476, -0.3852890598361779];
        for (actual, expected) in solution.v1.into_iter().zip(expected_v1) {
            assert!(
                (actual - expected).abs() < 1.0e-9,
                "departure velocity drifted: got {actual}, expected {expected}"
            );
        }
        for (actual, expected) in solution.v2.into_iter().zip(expected_v2) {
            assert!(
                (actual - expected).abs() < 1.0e-9,
                "arrival velocity drifted: got {actual}, expected {expected}"
            );
        }
    }

    #[test]
    fn reports_circular_extremal_distances_consistently() {
        let radius = 7000.0_f64;
        let mu = 398600.4418_f64;
        let tof_seconds = std::f64::consts::PI / 2.0 * (radius.powi(3) / mu).sqrt();
        let request = LambertRequest {
            r1: [radius, 0.0, 0.0],
            r2: [0.0, radius, 0.0],
            tof_seconds,
            revolutions: 0,
            mu,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };

        let solution =
            LambertService::solve(request).expect("circular Lambert solution should converge");
        for distance in solution.extremal_distances {
            assert!(
                (distance - radius).abs() < 1.0e-6,
                "circular extremal distance drifted: got {distance}, expected {radius}"
            );
        }
    }

    #[test]
    fn solves_porkchop_grid_and_tracks_best_point() {
        let departure_states = vec![[5000.0, 10000.0, 2100.0, 0.0, 0.0, 0.0]];
        let arrival_states = vec![[-14600.0, 2500.0, 7000.0, 0.0, 0.0, 0.0]];
        let request = LambertPorkchopRequest {
            departure_states,
            arrival_states,
            departure_ets: vec![0.0],
            arrival_ets: vec![3600.0],
            mu: 398600.4418,
            revolutions: 0,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };

        let solution = LambertService::solve_porkchop(request).expect("porkchop grid should solve");
        assert_eq!(solution.n_departures, 1);
        assert_eq!(solution.n_arrivals, 1);
        assert_eq!(solution.c3_departure_grid.len(), 1);
        assert_eq!(solution.v_inf_arrival_grid.len(), 1);
        assert_eq!(solution.tof_days_grid.len(), 1);
        assert_eq!(solution.feasible_count, 1);
        assert_eq!(solution.best_departure_index, Some(0));
        assert_eq!(solution.best_arrival_index, Some(0));
        assert!(solution.best_c3_departure.is_some_and(f64::is_finite));
    }

    #[test]
    fn izzo_and_lancaster_agree_on_short_way_reference_case() {
        let request = LambertRequest {
            r1: [5000.0, 10000.0, 2100.0],
            r2: [-14600.0, 2500.0, 7000.0],
            tof_seconds: 3600.0,
            revolutions: 0,
            mu: 398600.4418,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };
        let izzo_solution = izzo::solve(&request).expect("Izzo should solve");
        let lb_solution = lancaster_blanchard::solve(&request).expect("LB should solve");
        for (idx, (lhs, rhs)) in izzo_solution.v1.into_iter().zip(lb_solution.v1).enumerate() {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "short-way v1[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
        for (idx, (lhs, rhs)) in izzo_solution.v2.into_iter().zip(lb_solution.v2).enumerate() {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "short-way v2[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
    }

    #[test]
    fn izzo_and_lancaster_agree_on_long_way_reference_case() {
        let request = LambertRequest {
            r1: [5000.0, 10000.0, 2100.0],
            r2: [-14600.0, 2500.0, 7000.0],
            tof_seconds: 3600.0,
            revolutions: 0,
            mu: 398600.4418,
            prograde: true,
            path: TransferPath::LongWay,
            branch: MultiRevBranch::Right,
        };
        let izzo_solution = izzo::solve(&request).expect("Izzo should solve");
        let lb_solution = lancaster_blanchard::solve(&request).expect("LB should solve");
        for (idx, (lhs, rhs)) in izzo_solution.v1.into_iter().zip(lb_solution.v1).enumerate() {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "long-way v1[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
        for (idx, (lhs, rhs)) in izzo_solution.v2.into_iter().zip(lb_solution.v2).enumerate() {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "long-way v2[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
    }
}
