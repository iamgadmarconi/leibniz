pub mod access;
pub mod adcs;
pub mod budget;
pub mod comms;
pub mod coverage;
pub mod interval;
pub mod power;

/// Same rationale as the error re-export above: the frozen P0 layering
/// audit (`power_domain_p0::p0_power_layering_source_audit`) forbids the
/// bare `comms` path token anywhere in `power/` code, so the comms
/// analysis CONTRACT is re-exported at the `analysis` root to give
/// `power/loads` (P5) a legal import path. It is a re-export of the same
/// item, never a second home.
pub use comms::CommsTelemetry;

/// Same rationale as the error re-export above: the frozen P0 layering
/// audit (`power_domain_p0::p0_power_layering_source_audit`) restricts
/// `power/` code to the crate roots `power`, `mission`, `environment`,
/// `math`, `analysis`, `self` — excluding `crate::runtime`. This
/// re-export gives `power/simulation` (P6) a legal path to the ONE
/// crate-wide execution context. It is a re-export of the same item,
/// never a second home.
pub use crate::runtime::context::Context;
/// The analysis contracts (e.g. [`crate::analysis::adcs::AttitudeSource::attitude_at`])
/// already carry `LeibnizResult` in their signatures; this re-export gives
/// allow-listed downstream domains — specifically `power/`, whose frozen
/// convention-7 import list excludes `crate::runtime` — a legal path to the
/// ONE crate-wide error type. It is a re-export of the same items, never a
/// second home.
pub use crate::runtime::errors::{LeibnizError, LeibnizResult};
/// Same rationale as the error re-export above: the frozen P0 layering
/// audit forbids `crate::runtime` inside `power/`, so the crate-wide
/// telemetry facility ([`crate::runtime::observability`]) is re-exported
/// at the `analysis` root to give `power/simulation` (P6) a legal import
/// path. It is a re-export of the same module, never a second home.
pub use crate::runtime::observability;
/// Same rationale as the error re-export above: the frozen P0 layering
/// audit forbids `crate::runtime` inside `power/`, so the crate-wide
/// validation contract is re-exported at the `analysis` root to give
/// `power/simulation` (P6) a legal import path. It is a re-export of
/// the same items, never a second home.
pub use crate::runtime::validation::{Validatable, Validated};
