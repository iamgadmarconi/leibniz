//! Communications domain: link math, RF hardware composition.
//!
//! Frozen conventions: dB math single home `comms/link/units.rs`;
//! `margin_db = achieved - required`; time is TDB `et` seconds.

pub mod link;
pub mod network;

pub use link::GainPattern;
pub use network::GroundTerminalSpec;
