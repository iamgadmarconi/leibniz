use crate::errors::{LeibnizError, LeibnizResult};

use super::izzo;
use super::lancaster_blanchard;
use super::request::LambertRequest;
use super::types::{LambertSolution, LambertSolveError};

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
    use crate::transfers::lambert::request::LambertRequest;
    use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

    #[test]
    fn solves_known_earth_orbit_boundary_value() {
        let request = LambertRequest {
            r1: [5000.0, 10000.0, 2100.0],
            r2: [-14600.0, 2500.0, 7000.0],
            tof_seconds: 3600.0,
            revolutions: 0,
            mu: 398600.4418,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };

        let solution = LambertService::solve(request).expect("Lambert solution should converge");
        for value in solution.v1.into_iter().chain(solution.v2) {
            assert!(value.is_finite(), "velocity component should be finite");
        }
        assert!(solution.extremal_distances[0].is_finite());
        assert!(solution.extremal_distances[1].is_finite());
        assert!(solution.extremal_distances[0] > 0.0);
    }
}
