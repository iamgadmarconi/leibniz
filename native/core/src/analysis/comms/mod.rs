//! Comms analysis (C6): CommsTelemetry SoA frozen contract plus
//! backlog/latency/volume/overflow metrics; analysis never imports from
//! the comms domain (layering: comms depends on analysis, never the
//! reverse).

pub mod achieved;
pub mod metrics;
pub mod telemetry;

pub use achieved::{AchievedContactReport, ContactWindowPair, PairStatus, achieved_vs_geometric};
pub use metrics::{
    BacklogStats, DataLatencySample, OverflowEvent, PassVolume, backlog_stats, data_latency_series,
    overflow_events, per_pass_volume,
};
pub use telemetry::{CommsTelemetry, FlowDirection, TransmitGateEvent};
