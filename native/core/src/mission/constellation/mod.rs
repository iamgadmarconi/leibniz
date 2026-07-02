//! Constellation sizing and repeat-ground-track analysis.
//!
//! This module groups the analytic tools used to size satellite constellations
//! and design repeat ground track (RGT) orbits:
//!
//! - [`walker`]: Walker-delta / Streets-of-Coverage constellation sizing
//!   ([`walker::size_walker`]), computing the number of planes and satellites
//!   per plane required to meet a coverage requirement.
//! - [`cgt`]: Common Ground Track (CGT) constellation sizing
//!   ([`cgt::size_cgt`]) plus the supporting Bezout subcycle table
//!   ([`cgt::bezout_subcycles`]) and the J2-corrected RGT semi-major-axis
//!   solver ([`cgt::rgt_sma_j2`]).
//! - [`secular`]: secular J2 rate helpers (nodal period / nodal day) shared by
//!   the RGT sizing routines.
//!
//! # Panics
//!
//! [`cgt::bezout_subcycles`] returns an empty table for degenerate
//! revolution/day counts rather than panicking, and [`cgt::rgt_sma_j2`] reports
//! non-convergence via its result flag rather than panicking. [`cgt::size_cgt`]
//! still requires a non-zero `days` (it forms `revolutions / days`), so callers
//! must validate physically meaningful revolution/day counts before invoking it.

pub mod cgt;
pub mod secular;
pub mod walker;
