/// MGADSM (Multiple Gravity Assist with Deep Space Maneuvers) trajectory
/// model, optimizer, and sequence enumeration.
pub mod leg;
pub mod model;
pub mod optimize;
pub mod propagation;
pub mod sequence;
pub mod types;

pub use model::evaluate;
pub use optimize::{
    MgaBounds, MgaGlobalOptions, MgaOptimizationResult, optimize_sequence, optimize_sequence_global,
};
pub use sequence::{EnumerationConfig, enumerate_sequences};
pub use types::{
    BodyEphemerisTable, LambertFamily, LegResult, MgaDsmResult, MgaDsmVariables,
    MgaFamilySearchOptions, MgaFlybyResult, MgaMissionMode, MgaOptimizeOptions, SequenceSpec,
};
