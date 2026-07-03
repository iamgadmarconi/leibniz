pub mod access;
pub mod adcs;
pub mod comms;
pub mod coverage;

/// Deprecated location: the crate-wide telemetry facility lives in
/// [`crate::runtime::observability`]. This re-export keeps the historical
/// `analysis::observability` path compiling for external consumers
/// (e.g. the Python bindings crate).
pub use crate::runtime::observability;
