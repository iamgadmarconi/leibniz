//! Comms DTO family: python-facing argument and result classes for the
//! communications analysis surface (C10).
//!
//! FROZEN conventions carried by every DTO in this family:
//! - angle units: degrees at the python boundary for ARGUMENT DTOs
//!   (constructors convert to radians for core); RESULT channels stay
//!   in core units — angles rad (`azimuth_rad`, `elevation_rad`,
//!   `off_boresight_rad`, …), epochs TDB `et` seconds — result getters
//!   never convert back (see comms.md, "result channels stay in core
//!   units");
//! - dB discipline: all link math lives in core `comms/link/units.rs`,
//!   these DTOs never compute chains themselves;
//! - margin sign: `margin_db = achieved - required`; a link closes iff
//!   `margin_db >= closure_threshold_db`;
//! - link direction: uplink = ground to space, downlink = space to
//!   ground, crosslink = space to space; every link selection is
//!   unidirectional (duplex = two selections);
//! - Doppler sign: `f_rx = f_tx * (1 - range_rate/c)` with positive
//!   range rate = opening;
//! - antenna frame: `{position_b, boresight_b, reference_b}` body-frame
//!   vectors (position in meters, axes unit within 1e-9);
//! - time is TDB `et` seconds past J2000 everywhere (UTC only at the
//!   SPICE boundary).

pub mod modem;
pub mod power;
pub mod results;
pub mod specs;
