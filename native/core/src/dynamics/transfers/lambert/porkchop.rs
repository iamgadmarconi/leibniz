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
    dynamics::transfers::{budget::TransferWorkBudget, kepler::propagate_kep},
    math::numerics::math::{dot3, norm3, position, sub3, velocity},
    runtime::validation::{
        require_all_finite, require_positive_finite, require_strictly_increasing,
    },
};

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
        let budget = TransferWorkBudget::default();
        let grid_cells = budget.checked_grid_cells(
            "Lambert porkchop grid",
            &[
                ("departure sample count", self.departure_states.len(), 1),
                ("arrival sample count", self.arrival_states.len(), 1),
            ],
        )?;
        budget
            .checked_solver_evaluations("Lambert porkchop solve", &[("grid cells", grid_cells)])?;
        budget.validate_revolutions(self.revolutions)?;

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
    c3_departure_grid: Vec<f64>,
    v_inf_arrival_grid: Vec<f64>,
    tof_days_grid: Vec<f64>,
    n_departures: usize,
    n_arrivals: usize,
    feasible_count: usize,
    best: Option<BestCell>,
    /// Departure epoch grid (ET seconds), one entry per departure column.
    departures: Vec<f64>,
    /// Arrival epoch grid (ET seconds), one entry per arrival row.
    arrivals: Vec<f64>,
}

impl LambertPorkchopSolution {
    pub fn c3_departure_grid(&self) -> &[f64] {
        &self.c3_departure_grid
    }

    pub fn v_inf_arrival_grid(&self) -> &[f64] {
        &self.v_inf_arrival_grid
    }

    pub fn tof_days_grid(&self) -> &[f64] {
        &self.tof_days_grid
    }

    pub const fn n_departures(&self) -> usize {
        self.n_departures
    }

    pub const fn n_arrivals(&self) -> usize {
        self.n_arrivals
    }

    pub const fn feasible_count(&self) -> usize {
        self.feasible_count
    }

    pub const fn best_cell(&self) -> Option<BestCell> {
        self.best
    }

    pub fn departures(&self) -> &[f64] {
        &self.departures
    }

    pub fn arrivals(&self) -> &[f64] {
        &self.arrivals
    }

    pub fn best_departure_epoch(&self) -> Option<f64> {
        self.best.map(|cell| self.departures[cell.dep_idx])
    }

    pub fn best_arrival_epoch(&self) -> Option<f64> {
        self.best.map(|cell| self.arrivals[cell.arr_idx])
    }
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
    let grid_len = TransferWorkBudget::default().checked_grid_cells(
        "Lambert porkchop grid",
        &[
            ("departure sample count", n_departures, 1),
            ("arrival sample count", n_arrivals, 1),
        ],
    )?;
    let mut c3_departure_grid = vec![f64::NAN; grid_len];
    let mut v_inf_arrival_grid = vec![f64::NAN; grid_len];
    let mut tof_days_grid = vec![f64::NAN; grid_len];
    let mut feasible_count = 0usize;
    let mut best: Option<BestCell> = None;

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
            let v_inf_departure = sub3(solution.v1(), departure_velocity_body);
            let v_inf_arrival = sub3(solution.v2(), arrival_velocity_body);
            let c3_departure = dot3(v_inf_departure, v_inf_departure);
            let v_inf_arrival_mag = norm3(v_inf_arrival);

            if !c3_departure.is_finite()
                || c3_departure < 0.0
                || !v_inf_arrival_mag.is_finite()
                || !tof_days.is_finite()
                || tof_days <= 0.0
            {
                continue;
            }

            c3_departure_grid[flat_idx] = c3_departure;
            v_inf_arrival_grid[flat_idx] = v_inf_arrival_mag;
            feasible_count += 1;

            if best.is_none_or(|current| c3_departure < current.c3_departure) {
                best = Some(BestCell {
                    dep_idx: departure_idx,
                    arr_idx: arrival_idx,
                    metric: c3_departure,
                    c3_departure,
                    v_inf_arrival: v_inf_arrival_mag,
                    tof_days,
                });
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
        best,
        departures: request.departures,
        arrivals: request.arrivals,
    })
}

// ---------------------------------------------------------------------------
// Departure grid construction
// ---------------------------------------------------------------------------

/// Build a departure state grid through the canonical two-body propagator.
///
/// Returns `(states, ets)` where each entry is a full [x,y,z,vx,vy,vz] state
/// and its corresponding epoch.
///
/// Every sample is evaluated from the same initial state, so propagation
/// errors and degenerate geometry are reported instead of being replaced by
/// an arbitrary rotation axis or the initial state.
pub fn build_departure_grid(
    r: [f64; 3],
    v: [f64; 3],
    mu: f64,
    epoch: f64,
    span: f64,
    n: usize,
) -> LeibnizResult<(Vec<[f64; 6]>, Vec<f64>)> {
    TransferWorkBudget::default().validate_axis_count("departure grid sample count", n, 1)?;
    require_positive_finite(mu, "departure-grid gravitational parameter")?;
    require_all_finite(&r, "departure-grid position")?;
    require_all_finite(&v, "departure-grid velocity")?;
    if !epoch.is_finite() {
        return Err(LeibnizError::validation(format!(
            "departure-grid epoch must be finite, got {epoch}"
        )));
    }
    if !span.is_finite() || span < 0.0 {
        return Err(LeibnizError::validation(format!(
            "departure-grid span must be finite and non-negative, got {span}"
        )));
    }
    let dt = if n > 1 { span / (n - 1) as f64 } else { 0.0 };

    let mut states = Vec::with_capacity(n);
    let mut ets = Vec::with_capacity(n);

    for i in 0..n {
        let t = epoch + dt * i as f64;
        let elapsed = t - epoch;
        let (rk, vk) = propagate_kep(r, v, elapsed, mu)?;
        states.push([rk[0], rk[1], rk[2], vk[0], vk[1], vk[2]]);
        ets.push(t);
    }

    Ok((states, ets))
}

// ---------------------------------------------------------------------------
// Best-cell selection
// ---------------------------------------------------------------------------

/// Selected finite cell in a porkchop grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BestCell {
    pub dep_idx: usize,
    pub arr_idx: usize,
    pub metric: f64,
    pub c3_departure: f64,
    pub v_inf_arrival: f64,
    pub tof_days: f64,
}

/// Find the best (departure, arrival) cell in a porkchop solution.
///
/// When `include_arrival_dv` is true the metric is `sqrt(C3) + v_inf_arrival`
/// (minimise total delta-v). When false the metric is just `C3` (minimise
/// departure energy, suitable for flyby).
pub fn find_best_cell(
    solution: &LambertPorkchopSolution,
    include_arrival_dv: bool,
) -> LeibnizResult<Option<BestCell>> {
    let n_dep = solution.n_departures;
    if n_dep == 0 || solution.n_arrivals == 0 {
        return Err(LeibnizError::validation(
            "Lambert porkchop solution dimensions must be nonzero",
        ));
    }
    let grid_len = n_dep.checked_mul(solution.n_arrivals).ok_or_else(|| {
        LeibnizError::validation("Lambert porkchop solution dimensions overflow usize")
    })?;
    for (label, actual) in [
        ("C3", solution.c3_departure_grid.len()),
        ("arrival v_inf", solution.v_inf_arrival_grid.len()),
        ("time-of-flight", solution.tof_days_grid.len()),
    ] {
        if actual != grid_len {
            return Err(LeibnizError::validation(format!(
                "Lambert porkchop {label} grid length {actual} does not match dimensions {} x {}",
                solution.n_departures, solution.n_arrivals
            )));
        }
    }
    if solution.departures.len() != solution.n_departures
        || solution.arrivals.len() != solution.n_arrivals
    {
        return Err(LeibnizError::validation(
            "Lambert porkchop epoch grids do not match solution dimensions",
        ));
    }

    let mut best = None;

    for ai in 0..solution.n_arrivals {
        for di in 0..n_dep {
            let flat = ai * n_dep + di;
            let c3 = solution.c3_departure_grid[flat];
            let vinf = solution.v_inf_arrival_grid[flat];
            let tof_days = solution.tof_days_grid[flat];
            if !c3.is_finite()
                || c3 < 0.0
                || !vinf.is_finite()
                || !tof_days.is_finite()
                || tof_days <= 0.0
            {
                continue;
            }
            let metric = if include_arrival_dv {
                c3.sqrt() + vinf
            } else {
                c3
            };
            if best.is_none_or(|current: BestCell| metric < current.metric) {
                best = Some(BestCell {
                    dep_idx: di,
                    arr_idx: ai,
                    metric,
                    c3_departure: c3,
                    v_inf_arrival: vinf,
                    tof_days,
                });
            }
        }
    }

    Ok(best)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::transfers::MAX_TRANSFER_AXIS_SAMPLES;

    #[test]
    fn departure_grid_rejects_limit_plus_one_before_propagation() {
        let error = build_departure_grid(
            [0.0; 3],
            [0.0; 3],
            -1.0,
            f64::NAN,
            -1.0,
            MAX_TRANSFER_AXIS_SAMPLES + 1,
        )
        .expect_err("unbounded departure grid must fail before orbital propagation");

        assert!(error.to_string().contains("supported limit"));
    }

    #[test]
    fn departure_grid_preserves_initial_state() {
        let r = [6778.0, 0.0, 0.0];
        let v = [0.0, 7.669, 0.0];
        let mu = 398600.4418;
        let (states, ets) =
            build_departure_grid(r, v, mu, 0.0, 5400.0, 11).expect("grid should propagate");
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
        let (states, ets) =
            build_departure_grid(r, v, mu, 100.0, 0.0, 1).expect("grid should propagate");
        assert_eq!(states.len(), 1);
        assert!((ets[0] - 100.0).abs() < 1e-10);
    }

    #[test]
    fn departure_grid_uses_canonical_propagation_for_eccentric_orbit() {
        let mu = 398_600.441_8;
        let semi_major_axis = 10_000.0_f64;
        let eccentricity = 0.3;
        let periapsis = semi_major_axis * (1.0 - eccentricity);
        let periapsis_speed =
            (mu * (1.0 + eccentricity) / (semi_major_axis * (1.0 - eccentricity))).sqrt();
        let r = [periapsis, 0.0, 0.0];
        let v = [0.0, periapsis_speed, 0.0];
        let half_period = std::f64::consts::PI * (semi_major_axis.powi(3) / mu).sqrt();

        let (states, epochs) = build_departure_grid(r, v, mu, 20.0, half_period, 3)
            .expect("eccentric grid should propagate");

        for (state, epoch) in states.iter().zip(&epochs) {
            let (expected_r, expected_v) =
                propagate_kep(r, v, *epoch - 20.0, mu).expect("canonical oracle should propagate");
            for component in 0..3 {
                assert!((state[component] - expected_r[component]).abs() <= 1.0e-10);
                assert!((state[component + 3] - expected_v[component]).abs() <= 1.0e-12);
            }
        }

        let final_radius = norm3(position(states.last().unwrap()));
        let final_speed = norm3(velocity(states.last().unwrap()));
        assert!((final_radius - semi_major_axis * (1.0 + eccentricity)).abs() < 1.0e-6);
        assert!((final_radius - periapsis).abs() > 1_000.0);
        assert!((final_speed - periapsis_speed).abs() > 1.0);
    }

    #[test]
    fn departure_grid_rejects_degenerate_orbital_geometry() {
        let error = build_departure_grid(
            [7_000.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            398_600.441_8,
            0.0,
            100.0,
            2,
        )
        .expect_err("radial geometry must not acquire an arbitrary +Z orbit normal");

        assert!(error.to_string().contains("non-radial"));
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
            best: Some(BestCell {
                dep_idx: 1,
                arr_idx: 1,
                metric: 2.0,
                c3_departure: 2.0,
                v_inf_arrival: 10.0,
                tof_days: 1.0,
            }),
            departures: vec![0.0, 1.0],
            arrivals: vec![0.0, 1.0],
        };
        let best = find_best_cell(&sol, false)
            .expect("solution shape should validate")
            .expect("solution should contain a feasible cell");
        assert_eq!(best.dep_idx, 1);
        assert_eq!(best.arr_idx, 1);
        assert!((best.metric - 2.0).abs() < 1e-10);
        assert_eq!(best.c3_departure, 2.0);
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
            best: Some(BestCell {
                dep_idx: 1,
                arr_idx: 1,
                metric: 2.0,
                c3_departure: 2.0,
                v_inf_arrival: 10.0,
                tof_days: 1.0,
            }),
            departures: vec![0.0, 1.0],
            arrivals: vec![0.0, 1.0],
        };
        let best = find_best_cell(&sol, true)
            .expect("solution shape should validate")
            .expect("solution should contain a feasible cell");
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
        assert_eq!(solution.n_departures(), 1);
        assert_eq!(solution.n_arrivals(), 1);
        assert_eq!(solution.c3_departure_grid().len(), 1);
        assert_eq!(solution.v_inf_arrival_grid().len(), 1);
        assert_eq!(solution.tof_days_grid().len(), 1);
        assert_eq!(solution.feasible_count(), 1);
        let best = solution
            .best_cell()
            .expect("one feasible cell should be selected");
        assert_eq!(best.dep_idx, 0);
        assert_eq!(best.arr_idx, 0);
        assert!(best.c3_departure.is_finite());
        assert_eq!(solution.departures(), [0.0]);
        assert_eq!(solution.arrivals(), [3600.0]);
        assert_eq!(solution.best_departure_epoch(), Some(0.0));
        assert_eq!(solution.best_arrival_epoch(), Some(3600.0));
    }

    #[test]
    fn porkchop_best_cell_is_one_atomic_optional_value() {
        let solution = solve_porkchop(LambertPorkchopRequest {
            departure_states: vec![[5_000.0, 10_000.0, 2_100.0, 0.0, 0.0, 0.0]],
            arrival_states: vec![[-14_600.0, 2_500.0, 7_000.0, 0.0, 0.0, 0.0]],
            departures: vec![10.0],
            arrivals: vec![3_610.0],
            mu: 398_600.441_8,
            revolutions: 0,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        })
        .expect("porkchop grid should solve");

        let best = solution
            .best_cell()
            .expect("the feasible cell must be atomic");
        assert_eq!(
            solution.best_departure_epoch(),
            Some(solution.departures()[best.dep_idx])
        );
        assert_eq!(
            solution.best_arrival_epoch(),
            Some(solution.arrivals()[best.arr_idx])
        );
        assert_eq!(
            find_best_cell(&solution, false).expect("solution should validate"),
            Some(best)
        );

        let source = include_str!("porkchop.rs");
        let production = source.split("#[cfg(test)]").next().unwrap_or(source);
        for duplicated_field in [
            "best_departure_index:",
            "best_arrival_index:",
            "best_c3_departure:",
            "best_v_inf_arrival:",
            "best_tof_days:",
        ] {
            assert!(
                !production.contains(duplicated_field),
                "split best-cell field remains: {duplicated_field}"
            );
        }
    }

    #[test]
    fn all_infeasible_porkchop_has_no_best_cell() {
        let solution = solve_porkchop(LambertPorkchopRequest {
            departure_states: vec![[7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]],
            arrival_states: vec![[8_000.0, 0.0, 0.0, 0.0, 7.0, 0.0]],
            departures: vec![10.0],
            arrivals: vec![0.0],
            mu: 398_600.441_8,
            revolutions: 0,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        })
        .expect("an all-infeasible grid is a valid scan result");

        assert_eq!(solution.feasible_count(), 0);
        assert_eq!(solution.best_cell(), None);
        assert_eq!(
            find_best_cell(&solution, true).expect("solution shape should validate"),
            None,
            "absence must not be represented by cell zero"
        );
    }

    #[test]
    fn best_cell_rejects_malformed_grid_shape() {
        let solution = LambertPorkchopSolution {
            c3_departure_grid: vec![],
            v_inf_arrival_grid: vec![1.0],
            tof_days_grid: vec![1.0],
            n_departures: 1,
            n_arrivals: 1,
            feasible_count: 0,
            best: None,
            departures: vec![0.0],
            arrivals: vec![1.0],
        };

        let error = find_best_cell(&solution, false)
            .expect_err("malformed transport data must not be interpreted as no solution");
        assert!(error.to_string().contains("grid length"));
    }
}
