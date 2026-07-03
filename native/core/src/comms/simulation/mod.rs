//! Comms data-flow simulation (C6): recorder fill/drain march over RF
//! contacts; deterministic, no RNG; time TDB `et` seconds.

pub mod flow;
pub mod power;
pub mod profile;
pub mod service;

pub use flow::{DataFlowInput, DataFlowOutput, DataFlowSim, MAX_DATA_FLOW_SAMPLES};
pub use power::{PowerFlowInput, SECONDS_PER_HOUR, SOLAR_CONSTANT_W_M2};
pub use profile::DataGenerationProfile;
pub use service::{
    CommsSimulationRequest, CommsSimulationResponse, CommsSimulationService,
    CommsSimulationSummary, ContactSource,
};
