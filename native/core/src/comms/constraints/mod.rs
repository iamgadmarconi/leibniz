//! Comms access-constraint home (C2, plan DOMAIN layer): RF feasibility
//! expressed as `AccessConstraint` switching functions consumed by the
//! unchanged access engine.
//!
//! FROZEN conventions: the link-closure switching function is
//! `g = closure_threshold_db - margin_db` with `g < 0` = access (the link
//! closes iff `margin_db >= closure_threshold_db`);
//! `margin_db = achieved - required`; the C4 `doppler_trackable`
//! switching function is the max over the configured `TrackingLimits`
//! excesses (absolute Doppler and Doppler rate against their bounds)
//! with `g < 0` = trackable = access; constraints never panic and return
//! `f64::INFINITY` on any backing failure (fail-safe: maximally violated,
//! no access).

pub mod doppler;
pub mod link_closure;

pub use doppler::DopplerTrackableConstraint;
pub use link_closure::LinkClosureConstraint;
