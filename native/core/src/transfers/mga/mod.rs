/// MGADSM (Multiple Gravity Assist with Deep Space Maneuvers) trajectory
/// model, optimizer, and sequence enumeration.
pub mod benchmarks;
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
    MgaAlgorithmKind, MgaAlgorithmOptions, MgaBounds, MgaFamilySearchOptions, MgaGlobalOptions,
    MgaOptimizationResult, optimize_problem, optimize_problem_with_provider, optimize_sequence,
    optimize_sequence_global,
};
pub use benchmarks::{
    MgaBenchmarkEncoding, MgaBenchmarkSpec, cassini_2, messenger, messenger_full, pagmo_benchmarks,
    rosetta, sagas, tandem,
};
pub use problem::{
    MgaConstraintDefinition, MgaCustomTargetSpec, MgaEvaluationWorkspace, MgaKernelProblem,
    MgaLambertMode, MgaProblemDefinition, MgaStateProvider, MgaTimeToAusConfig,
    MgaVariableBounds, SharedStateProvider, TableStateProvider,
};
pub use sequence::{EnumerationConfig, enumerate_sequences};
pub use types::{
    BodyEphemerisTable, LambertFamily, LegResult, MgaDsmResult, MgaDsmVariables, MgaFlybyResult,
    MgaMissionMode, MgaOptimizeOptions, SequenceSpec,
};
