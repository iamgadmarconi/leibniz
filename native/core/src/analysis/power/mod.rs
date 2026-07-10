//! Analysis-layer power contracts (P6): the telemetry a power march
//! RETURNS and the derived metrics computed over it.
//!
//! P6 layering freeze: `analysis/power` imports NOTHING from the
//! `power/` domain — the mirror of the comms-analysis rule. The power
//! service RETURNS the telemetry defined here; analysis only CONSUMES
//! it. Allowed imports are `std` plus `crate::runtime::errors` (or the
//! `crate::analysis` re-exports of the same items) only.
//!
//! This mod.rs is scaffold-owned; the P6 packages edit only
//! `telemetry.rs` (p6-analysis-telemetry) and `metrics.rs`
//! (p6-analysis-metrics).

pub mod metrics;
pub mod telemetry;

pub use metrics::{
    EclipseStats, EnergyShare, MinSoc, OrbitEnergyBalance, battery_throughput_fec, dod_margin,
    min_soc, per_orbit_energy_balance, per_source_energy_shares, worst_eclipse,
};
pub use telemetry::{LoadShedEvent, PowerLoadChannel, PowerTelemetry};
