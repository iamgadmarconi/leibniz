//! Comms data-flow simulation (C6): recorder fill/drain march over RF
//! contacts; deterministic, no RNG; time TDB `et` seconds.

pub mod flow;
pub mod profile;
pub mod service;

pub use flow::{DataFlowInput, DataFlowOutput, DataFlowSim, MAX_DATA_FLOW_SAMPLES};
pub use profile::DataGenerationProfile;
pub use service::{
    CommsSimulationRequest, CommsSimulationResponse, CommsSimulationService,
    CommsSimulationSummary, ContactSource,
};
