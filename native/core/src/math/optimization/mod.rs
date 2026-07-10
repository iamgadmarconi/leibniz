/// General-purpose nonlinear optimization.
pub mod bfgs;
pub mod budget;
pub mod de;
pub(crate) mod finite_diff;
pub(crate) mod line_search;
pub mod mbh;
pub mod problem;
pub(crate) mod qp;
pub mod rng;
pub mod solver;
pub mod sqp;
pub mod types;

pub use budget::OptimizationWork;
pub use de::{DeOptions, DeResult, solve_de};
pub use mbh::{MbhOptions, MbhResult, solve_mbh};
pub use problem::{OptimizationProblem, solve_problem_de, solve_problem_mbh, solve_problem_sqp};
pub use solver::{DeSolver, MbhSolver, NlpSolver, SqpSolver};
pub use sqp::{NlpProblem, solve};
pub use types::{Bounds, OptimizationResult, SqpOptions, TerminationReason};
