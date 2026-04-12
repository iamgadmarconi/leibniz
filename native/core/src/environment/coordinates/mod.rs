/// Analytical, ephemeris-free utilities for dynamical models.
///
/// This module provides purely mathematical frame transforms, unit-system
/// conversions, and system characterisation functions (energy, potential,
/// conserved quantities) that carry no SPICE or integrator dependencies.
/// SPICE-backed epoch-dependent transforms (body-fixed, J2000 via ephemeris)
/// remain in `crate::environment::frames`.
///
/// # Submodules
///
/// - [`cr3bp`] — CR3BP frame rotations, unit conversions, energy / potential
///   functions, and Jacobi-constant utilities.
pub mod cr3bp;
