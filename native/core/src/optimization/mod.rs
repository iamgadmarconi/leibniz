/// General-purpose nonlinear optimization.
pub mod bfgs;
pub mod de;
pub mod finite_diff;
pub mod line_search;
pub mod mbh;
pub mod qp;
pub mod sqp;
pub mod types;

pub use de::{DeOptions, DeResult, solve_de};
pub use mbh::{MbhOptions, MbhResult, solve_mbh};
pub use sqp::{NlpProblem, solve};
pub use types::{Bounds, OptimizationResult, SqpOptions, TerminationReason};
