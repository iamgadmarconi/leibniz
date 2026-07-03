//! Comms access-constraint home (C2, plan DOMAIN layer): RF feasibility
//! expressed as `AccessConstraint` switching functions consumed by the
//! unchanged access engine.
//!
//! FROZEN conventions: the link-closure switching function is
//! `g = closure_threshold_db - margin_db` with `g < 0` = access (the link
//! closes iff `margin_db >= closure_threshold_db`);
//! `margin_db = achieved - required`; constraints never panic and return
//! `f64::INFINITY` on any backing failure (fail-safe: maximally violated,
//! no access).

pub mod link_closure;

pub use link_closure::LinkClosureConstraint;
