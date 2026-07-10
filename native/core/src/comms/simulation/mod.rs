//! Comms data-flow simulation (C6, per-direction since N1): recorder
//! fill/drain march over RF contacts; deterministic, no RNG; time TDB
//! `et` seconds.
//!
//! N1 PER-DIRECTION SEMANTICS: `CommsDataFlowService` routes on the
//! source direction — DOWNLINK ground and RELAY sources run the C6
//! recorder-drain march below (`flow`/`power`/`profile`,
//! character-for-character the pre-N1 path — bit-identical
//! regression-locked), while an UPLINK ground source lowers into the
//! integer-bit 2-node network engine (`comms/network`) and maps back
//! into the UNCHANGED `CommsTelemetry` / summary / response shapes
//! (the `downlink_rate_bps` channel id is frozen; its semantics
//! generalize to the achieved transfer rate across the requested
//! link). The transport-level downlink gate in `native/config`
//! intentionally stays until N4.
//!
//! P7 NOTE: the legacy `power` submodule (the P0 re-export shim) was
//! DELETED in P7 as scheduled — the single home of the energy-balance
//! math is `crate::power::energy`. Only `flow`/`profile`/`service`
//! remain here.

pub mod flow;
pub mod profile;
pub mod service;

pub use flow::{DataFlowInput, DataFlowOutput, DataFlowSim, MAX_DATA_FLOW_SAMPLES};
pub use profile::DataGenerationProfile;
pub use service::{
    CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, CommsDataFlowSummary,
    ContactSource,
};
