//! RPO attitude guidance modes (M9): the rpo-facing re-export of the
//! target-pointing and port-alignment [`AttitudeGuidance`] modes.
//!
//! The implementations live in `adcs/guidance/rpo_modes.rs` — the adcs
//! guidance layer owns them because `GuidanceModeConfig` carries their
//! config variants and `GuidanceModeRegistry` constructs them, and the
//! frozen layering rule is rpo -> adcs, never the reverse (the adcs layer
//! must build and be reasoned about without the RPO module). This module
//! keeps the `dynamics::rpo::attitude_modes` path stable for RPO
//! consumers.
//!
//! [`AttitudeGuidance`]: crate::adcs::guidance::AttitudeGuidance

pub use crate::adcs::guidance::rpo_modes::{PortAlignment, TargetPointing};
