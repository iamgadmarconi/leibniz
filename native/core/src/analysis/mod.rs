pub mod access;
pub mod adcs;
pub mod comms;
pub mod coverage;

/// Deprecated location: the crate-wide telemetry facility lives in
/// [`crate::runtime::observability`]. This re-export keeps the historical
/// `analysis::observability` path compiling for external consumers
/// (e.g. the Python bindings crate).
pub use crate::runtime::observability;

/// The analysis contracts (e.g. [`crate::analysis::adcs::AttitudeSource::attitude_at`])
/// already carry `LeibnizResult` in their signatures; this re-export gives
/// allow-listed downstream domains — specifically `power/`, whose frozen
/// convention-7 import list excludes `crate::runtime` — a legal path to the
/// ONE crate-wide error type. It is a re-export of the same items, never a
/// second home.
pub use crate::runtime::errors::{LeibnizError, LeibnizResult};
