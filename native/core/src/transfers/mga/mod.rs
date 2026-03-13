/// MGA-family trajectory models, optimization, and sequence enumeration.
pub mod leg;
pub mod model;
pub mod optimize;
pub mod problem;
pub mod propagation;
pub mod sequence;
pub mod time_to_distance;
pub mod types;

pub use model::evaluate;
pub use optimize::{
    optimize_problem, optimize_problem_with_provider, optimize_sequence, optimize_sequence_global,
    MgaAlgorithmKind, MgaAlgorithmOptions, MgaBounds, MgaFamilySearchOptions, MgaGlobalOptions,
    MgaOptimizationResult,
};
pub use problem::{
    MgaConstraintDefinition, MgaCustomTargetSpec, MgaEvaluationWorkspace, MgaKernelProblem,
    MgaLambertMode, MgaProblemDefinition, MgaStateProvider, MgaTimeToAusConfig, MgaVariableBounds,
    SharedStateProvider, TableStateProvider,
};
pub use sequence::{enumerate_sequences, EnumerationConfig};
pub use types::{
    BodyEphemerisTable, LambertFamily, MgaFlybyResult, MgaLegResult, MgaMissionMode,
    MgaOptimizeOptions, MgaResult, MgaTrajectoryModel, MgaVariableLayout, MgaVariables,
    SequenceSpec,
};
