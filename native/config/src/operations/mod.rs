//! Per-operation implementations.
//!
//! Each operation module deserializes the envelope `spec` into its mirror DTO,
//! lowers it into core types via [`crate::translate`], runs the core service,
//! and shapes the result into an [`crate::registry::OperationOutput`].

pub(crate) mod adcs;
pub mod analysis;
pub mod assess;
pub mod comms;
pub mod cr3bp;
pub mod dynamics;
pub mod planning;
pub mod power;
pub(crate) mod rpo;
pub mod simulate;
pub mod transfers;
