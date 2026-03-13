/// MGA-family trajectory models, optimization, and sequence enumeration.
mod bounds;
mod constraints;
mod domain;
mod ephemeris;
mod family;
mod leg;
mod model;
mod model_mga;
mod model_mgadsm;
mod objective;
mod optimize;
mod problem;
pub mod propagation;
mod provider;
mod results;
mod sequence;
mod time_to_distance;
mod variables;

pub use bounds::MgaVariableBounds;
pub use constraints::MgaConstraintDefinition;
pub use domain::{MgaMissionMode, MgaOptimizeOptions, MgaTrajectoryModel};
pub use ephemeris::BodyEphemerisTable;
pub use family::{LambertFamily, MgaFamilySearchOptions};
pub use optimize::{
    optimize_problem, optimize_problem_with_provider, MgaAlgorithmKind, MgaAlgorithmOptions,
    MgaOptimizationResult,
};
pub use problem::{MgaCustomTargetSpec, MgaProblemDefinition, MgaTimeToAusConfig};
pub use provider::{MgaStateProvider, SharedStateProvider, TableStateProvider};
pub use results::{MgaFlybyResult, MgaLegResult, MgaResult};
pub use sequence::{enumerate_sequences, EnumerationConfig, SequenceSpec};

pub mod advanced {
    pub use super::family::MgaLambertMode;
    pub use super::model::evaluate;
    pub use super::problem::{MgaEvaluationWorkspace, MgaKernelProblem};
    pub use super::variables::{MgaVariableLayout, MgaVariables};
}
