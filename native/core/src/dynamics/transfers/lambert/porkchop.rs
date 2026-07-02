use super::{
    service::LambertService,
    types::{MultiRevBranch, TransferPath},
};
/// Porkchop scan: request/response types, grid evaluation, departure grid
/// construction, and best-cell selection.
///
/// The grid builder and cell selector are pure orbital-geometry utilities
/// with no dependency on the application-layer `PlanningContext`.
use crate::runtime::errors::{LeibnizError, LeibnizResult};
use crate::{
    dynamics::transfers::kepler::ic2par_true_anomaly,
    math::numerics::math::{
        cross3, dot3, norm3, normalize3, position, rodrigues_rotation, sub3, velocity,
    },
    runtime::validation::{
        require_all_finite, require_positive_finite, require_strictly_increasing,
    },
};

const DEPARTURE_GRID_ZERO_ELAPSED_TOL: f64 = 1e-10;

// ---------------------------------------------------------------------------
// Request / Response
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
pub struct LambertPorkchopRequest {
    pub departure_states: Vec<[f64; 6]>,
    pub arrival_states: Vec<[f64; 6]>,
    pub departures: Vec<f64>,
    pub arrivals: Vec<f64>,
    pub mu: f64,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

impl LambertPorkchopRequest {
    pub fn validate(&self) -> LeibnizResult<()> {
        fn validate_states(label: &str, states: &[[f64; 6]]) -> LeibnizResult<()> {
            if states.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label} must contain at least one sample"
                )));
            }
            for (idx, state) in states.iter().enumerate() {
                require_all_finite(state, &format!("{label}[{idx}]"))?;
            }
            Ok(())
        }

        fn validate_times(label: &str, times: &[f64]) -> LeibnizResult<()> {
            if times.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label} must contain at least one sample"
                )));
            }
            require_all_finite(times, label)?;
            require_strictly_increasing(times, label)?;
            Ok(())
        }

        validate_states("departure_states", &self.departure_states)?;
        validate_states("arrival_states", &self.arrival_states)?;
        validate_times("departures", &self.departures)?;
        validate_times("arrivals", &self.arrivals)?;

        if self.departure_states.len() != self.departures.len() {
            return Err(LeibnizError::validation(
                "departure_states and departures must have the same length",
            ));
        }
        if self.arrival_states.len() != self.arrivals.len() {
            return Err(LeibnizError::validation(
                "arrival_states and arrivals must have the same length",
            ));
        }
        require_positive_finite(self.mu, "Lambert gravitational parameter")?;
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LambertPorkchopSolution {
    pub c3_departure_grid: Vec<f64>,
    pub v_inf_arrival_grid: Vec<f64>,
    pub tof_days_grid: Vec<f64>,
    pub n_departures: usize,
    pub n_arrivals: usize,
    pub feasible_count: usize,
    pub best_departure_index: Option<usize>,
    pub best_arrival_index: Option<usize>,
    pub best_c3_departure: Option<f64>,
    pub best_v_inf_arrival: Option<f64>,
    pub best_tof_days: Option<f64>,
    /// Departure epoch grid (ET seconds), one entry per departure column.
    pub departures: Vec<f64>,
    /// Arrival epoch grid (ET seconds), one entry per arrival row.
    pub arrivals: Vec<f64>,
    /// ET seconds at the best (lowest C3) departure cell.
    pub best_departure_epoch: Option<f64>,
    /// ET seconds at the best (lowest C3) arrival cell.
    pub best_arrival_epoch: Option<f64>,
}

// ---------------------------------------------------------------------------
// Grid evaluation
// ---------------------------------------------------------------------------

/// Evaluate a Lambert porkchop grid: solve every (departure, arrival) pair
/// and collect C3 / v_inf into flat arrays.
pub fn solve_porkchop(request: LambertPorkchopRequest) -> LeibnizResult<LambertPorkchopSolution> {
    use super::request::LambertRequest;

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

    for (arrival_idx, (arrival, arrival_state)) in request
        .arrivals
        .iter()
        .zip(request.arrival_states.iter())
        .enumerate()
    {
        let arrival_position = position(arrival_state);
        let arrival_velocity_body = velocity(arrival_state);

        for (departure_idx, (departure, departure_state)) in request
            .departures
            .iter()
            .zip(request.departure_states.iter())
            .enumerate()
        {
            let flat_idx = arrival_idx * n_departures + departure_idx;
            let tof_seconds = *arrival - *departure;
            if !tof_seconds.is_finite() || tof_seconds <= 0.0 {
                continue;
            }

            let tof_days = tof_seconds / 86_400.0;
            tof_days_grid[flat_idx] = tof_days;

            let lambert_request = LambertRequest {
                r1: position(departure_state),
                r2: arrival_position,
                tof_seconds,
                revolutions: request.revolutions,
                mu: request.mu,
                prograde: request.prograde,
                path: request.path,
                branch: request.branch,
            };

            let solution = match LambertService::solve(lambert_request) {
                Ok(solution) => solution,
                Err(LeibnizError::Validation(_)) => continue,
                Err(error) => return Err(error),
            };

            let departure_velocity_body = velocity(departure_state);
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

    let best_departure_epoch = best_departure_index.map(|idx| request.departures[idx]);
    let best_arrival_epoch = best_arrival_index.map(|idx| request.arrivals[idx]);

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
        departures: request.departures,
        arrivals: request.arrivals,
        best_departure_epoch,
        best_arrival_epoch,
    })
}

// ---------------------------------------------------------------------------
// Departure grid construction
// ---------------------------------------------------------------------------

/// Build a departure state grid by rotating the spacecraft state around its
/// orbit via Rodrigues rotation of r and v about the angular momentum vector.
///
/// Returns `(states, ets)` where each entry is a full [x,y,z,vx,vy,vz] state
/// and its corresponding epoch.
///
/// This avoids `propagate_kep` / `ic2par` / `par2ic` round-trips that produce
/// NaN for near-circular orbits (e ≈ 0).
pub fn build_departure_grid(
    r: [f64; 3],
    v: [f64; 3],
    mu: f64,
    epoch: f64,
    span: f64,
    n: usize,
) -> (Vec<[f64; 6]>, Vec<f64>) {
    let elements = ic2par_true_anomaly(r, v, mu);
    let period = std::f64::consts::TAU * (elements.sma.abs().powi(3) / mu).sqrt();

    let h_vec = cross3(r, v);
    let h_hat = normalize3(h_vec).unwrap_or([0.0, 0.0, 1.0]);

    let dt = if n > 1 { span / (n - 1) as f64 } else { 0.0 };

    let mut states = Vec::with_capacity(n);
    let mut ets = Vec::with_capacity(n);

    for i in 0..n {
        let t = epoch + dt * i as f64;
        let elapsed = t - epoch;

        if elapsed.abs() < DEPARTURE_GRID_ZERO_ELAPSED_TOL {
            states.push([r[0], r[1], r[2], v[0], v[1], v[2]]);
            ets.push(t);
            continue;
        }

        let angle = std::f64::consts::TAU * elapsed / period;
        let cos_a = angle.cos();
        let sin_a = angle.sin();
        let rk = rodrigues_rotation(r, h_hat, cos_a, sin_a);
        let vk = rodrigues_rotation(v, h_hat, cos_a, sin_a);

        if rk.iter().chain(vk.iter()).all(|x| x.is_finite()) {
            states.push([rk[0], rk[1], rk[2], vk[0], vk[1], vk[2]]);
            ets.push(t);
        }
    }

    if states.is_empty() {
        states.push([r[0], r[1], r[2], v[0], v[1], v[2]]);
        ets.push(epoch);
    }

    (states, ets)
}

// ---------------------------------------------------------------------------
// Best-cell selection
// ---------------------------------------------------------------------------

/// Index of the best cell in a porkchop grid.
pub struct BestCell {
    pub dep_idx: usize,
    pub arr_idx: usize,
    pub metric: f64,
}

/// Find the best (departure, arrival) cell in a porkchop solution.
///
/// When `include_arrival_dv` is true the metric is `sqrt(C3) + v_inf_arrival`
/// (minimise total delta-v). When false the metric is just `C3` (minimise
/// departure energy, suitable for flyby).
pub fn find_best_cell(solution: &LambertPorkchopSolution, include_arrival_dv: bool) -> BestCell {
    let n_dep = solution.n_departures;
    let mut best = BestCell {
        dep_idx: 0,
        arr_idx: 0,
        metric: f64::INFINITY,
    };

    for ai in 0..solution.n_arrivals {
        for di in 0..n_dep {
            let flat = ai * n_dep + di;
            let Some(&c3) = solution.c3_departure_grid.get(flat) else {
                continue;
            };
            if !c3.is_finite() || c3 < 0.0 {
                continue;
            }
            let metric = if include_arrival_dv {
                let Some(&vinf) = solution.v_inf_arrival_grid.get(flat) else {
                    continue;
                };
                if !vinf.is_finite() {
                    continue;
                }
                c3.sqrt() + vinf
            } else {
                c3
            };
            if metric < best.metric {
                best = BestCell {
                    dep_idx: di,
                    arr_idx: ai,
                    metric,
                };
            }
        }
    }

    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn departure_grid_preserves_initial_state() {
        let r = [6778.0, 0.0, 0.0];
        let v = [0.0, 7.669, 0.0];
        let mu = 398600.4418;
        let (states, ets) = build_departure_grid(r, v, mu, 0.0, 5400.0, 11);
        assert_eq!(states.len(), 11);
        assert_eq!(ets.len(), 11);
        assert!((states[0][0] - r[0]).abs() < 1e-10);
        assert!((states[0][3] - v[0]).abs() < 1e-10);
        assert!((states[0][4] - v[1]).abs() < 1e-10);
    }

    #[test]
    fn departure_grid_single_point() {
        let r = [6778.0, 0.0, 0.0];
        let v = [0.0, 7.669, 0.0];
        let mu = 398600.4418;
        let (states, ets) = build_departure_grid(r, v, mu, 100.0, 0.0, 1);
        assert_eq!(states.len(), 1);
        assert!((ets[0] - 100.0).abs() < 1e-10);
    }

    #[test]
    fn find_best_cell_c3_only() {
        let sol = LambertPorkchopSolution {
            c3_departure_grid: vec![10.0, 5.0, 20.0, 2.0],
            v_inf_arrival_grid: vec![1.0, 10.0, 1.0, 10.0],
            tof_days_grid: vec![1.0; 4],
            n_departures: 2,
            n_arrivals: 2,
            feasible_count: 4,
            best_departure_index: Some(1),
            best_arrival_index: Some(1),
            best_c3_departure: Some(2.0),
            best_v_inf_arrival: Some(10.0),
            best_tof_days: Some(1.0),
            departures: vec![0.0, 1.0],
            arrivals: vec![0.0, 1.0],
            best_departure_epoch: Some(1.0),
            best_arrival_epoch: Some(1.0),
        };
        let best = find_best_cell(&sol, false);
        assert_eq!(best.dep_idx, 1);
        assert_eq!(best.arr_idx, 1);
        assert!((best.metric - 2.0).abs() < 1e-10);
    }

    #[test]
    fn find_best_cell_total_dv() {
        let sol = LambertPorkchopSolution {
            c3_departure_grid: vec![10.0, 5.0, 20.0, 2.0],
            v_inf_arrival_grid: vec![1.0, 1.0, 1.0, 10.0],
            tof_days_grid: vec![1.0; 4],
            n_departures: 2,
            n_arrivals: 2,
            feasible_count: 4,
            best_departure_index: Some(1),
            best_arrival_index: Some(1),
            best_c3_departure: Some(2.0),
            best_v_inf_arrival: Some(10.0),
            best_tof_days: Some(1.0),
            departures: vec![0.0, 1.0],
            arrivals: vec![0.0, 1.0],
            best_departure_epoch: Some(1.0),
            best_arrival_epoch: Some(1.0),
        };
        let best = find_best_cell(&sol, true);
        assert_eq!(best.dep_idx, 1);
        assert_eq!(best.arr_idx, 0);
        assert!((best.metric - (5.0_f64.sqrt() + 1.0)).abs() < 1e-10);
    }

    #[test]
    fn solves_porkchop_grid_and_tracks_best_point() {
        let departure_states = vec![[5000.0, 10000.0, 2100.0, 0.0, 0.0, 0.0]];
        let arrival_states = vec![[-14600.0, 2500.0, 7000.0, 0.0, 0.0, 0.0]];
        let request = LambertPorkchopRequest {
            departure_states,
            arrival_states,
            departures: vec![0.0],
            arrivals: vec![3600.0],
            mu: 398600.4418,
            revolutions: 0,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };

        let solution = solve_porkchop(request).expect("porkchop grid should solve");
        assert_eq!(solution.n_departures, 1);
        assert_eq!(solution.n_arrivals, 1);
        assert_eq!(solution.c3_departure_grid.len(), 1);
        assert_eq!(solution.v_inf_arrival_grid.len(), 1);
        assert_eq!(solution.tof_days_grid.len(), 1);
        assert_eq!(solution.feasible_count, 1);
        assert_eq!(solution.best_departure_index, Some(0));
        assert_eq!(solution.best_arrival_index, Some(0));
        assert!(solution.best_c3_departure.is_some_and(f64::is_finite));
        assert_eq!(solution.departures, vec![0.0]);
        assert_eq!(solution.arrivals, vec![3600.0]);
        assert_eq!(solution.best_departure_epoch, Some(0.0));
        assert_eq!(solution.best_arrival_epoch, Some(3600.0));
    }
}
