/// MGA-family trajectory models, optimization, and sequence enumeration.
mod bounds;
mod constraints;
mod domain;
mod ephemeris;
mod family;
mod leg;
mod mapping;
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
pub(crate) use mapping::to_transfer_solutions;
pub use optimize::{
    MgaAlgorithmKind, MgaAlgorithmOptions, MgaOptimizationResult, MgaOptimizationTermination,
    optimize_problem_with_provider,
};
pub(crate) use optimize::{MgaOperationPlan, MgaOperationShape};
pub use problem::{MgaProblemDefinition, MgaTimeToAusConfig};
pub use provider::{MgaStateProvider, SharedStateProvider, TableStateProvider};
pub use results::{MgaFlybyResult, MgaLegResult, MgaResult};
pub use sequence::{EnumerationConfig, SequenceSpec, enumerate_sequences};

pub mod advanced {
    pub use super::{
        family::MgaLambertMode,
        model::evaluate,
        problem::{MgaEvaluationWorkspace, MgaKernelProblem},
        variables::{MgaVariableLayout, MgaVariables},
    };
}
