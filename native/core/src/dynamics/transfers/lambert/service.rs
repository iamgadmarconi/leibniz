use super::{
    izzo::IzzoSolver,
    lancaster_blanchard::LancasterBlanchardSolver,
    request::LambertRequest,
    types::{LambertSolution, LambertSolveError, LambertSolver},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub struct LambertService;

impl LambertService {
    /// Solve a Lambert problem using a chain of solvers with fallback.
    ///
    /// Architecture decision: Strategy pattern with Chain of Responsibility fallback.
    /// DegenerateGeometry errors fail immediately (geometry is fundamentally invalid
    /// for any solver). Only NoSolution/NumericalFailure trigger fallback.
    pub fn solve(request: LambertRequest) -> LeibnizResult<LambertSolution> {
        request.validate()?;
        let solvers: &[&dyn LambertSolver] = &[&IzzoSolver, &LancasterBlanchardSolver];
        let mut last_err = None;
        for solver in solvers {
            match solver.solve(&request) {
                Ok(solution) => {
                    solution.validate().map_err(map_solve_error)?;
                    return Ok(solution);
                }
                Err(LambertSolveError::DegenerateGeometry(msg)) => {
                    return Err(LeibnizError::validation(msg));
                }
                Err(e) => last_err = Some(e),
            }
        }
        Err(map_solve_error(last_err.unwrap()))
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
    use crate::dynamics::transfers::lambert::{
        izzo, lancaster_blanchard,
        request::LambertRequest,
        types::{MultiRevBranch, TransferPath},
    };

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
        for (actual, expected) in solution.v1().into_iter().zip(expected_v1) {
            assert!(
                (actual - expected).abs() < 1.0e-9,
                "departure velocity drifted: got {actual}, expected {expected}"
            );
        }
        for (actual, expected) in solution.v2().into_iter().zip(expected_v2) {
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
        for distance in solution.extremal_distances() {
            assert!(
                (distance - radius).abs() < 1.0e-6,
                "circular extremal distance drifted: got {distance}, expected {radius}"
            );
        }
    }

    #[test]
    fn lambert_success_requires_finite_invariant_solution() {
        let error = LambertService::solve(LambertRequest {
            r1: [7_000.0, 0.0, 0.0],
            r2: [0.0, 8_000.0, 0.0],
            tof_seconds: 1.0,
            revolutions: 0,
            mu: 8.0e307,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        })
        .expect_err("finite inputs must not produce a non-finite Lambert success");

        assert!(
            error.to_string().contains("non-finite"),
            "unexpected extreme-request error: {error}"
        );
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
        for (idx, (lhs, rhs)) in izzo_solution
            .v1()
            .into_iter()
            .zip(lb_solution.v1())
            .enumerate()
        {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "short-way v1[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
        for (idx, (lhs, rhs)) in izzo_solution
            .v2()
            .into_iter()
            .zip(lb_solution.v2())
            .enumerate()
        {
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
        for (idx, (lhs, rhs)) in izzo_solution
            .v1()
            .into_iter()
            .zip(lb_solution.v1())
            .enumerate()
        {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "long-way v1[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
        for (idx, (lhs, rhs)) in izzo_solution
            .v2()
            .into_iter()
            .zip(lb_solution.v2())
            .enumerate()
        {
            assert!(
                (lhs - rhs).abs() < 1.0e-7,
                "long-way v2[{idx}] drifted: {lhs} vs {rhs}"
            );
        }
    }
}
