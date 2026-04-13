/// Hamiltonian normal-form computations for CR3BP libration points.
///
/// # Module structure
///
/// - `point`        - libration point data types (collinear, triangular)
/// - `recurrences`  - T/R/A polynomial recurrence builders
/// - `assembly`     - kinetic, potential, rotation, and full Hamiltonian assembly
/// - `shared`       - shared term-selection logic for Lie normalization
/// - `transforms`   - coordinate system changes (complexification, local/modal/synodic)
/// - `lie`          - core Lie series operations (homological equation, exp(L_G))
/// - `center`       - center-manifold partial normalization
/// - `normal`       - full normal-form reduction

/// Coefficient magnitude below which a polynomial term is treated as zero.
pub(crate) const COEFF_ZERO_TOL: f64 = 1e-14;

/// Small-divisor guard: denominators below this threshold are skipped
/// in the homological equation to avoid numerical blow-up.
#[allow(dead_code)]
pub(crate) const SMALL_DIVISOR_TOL: f64 = 1e-30;

pub mod assembly;
pub mod center;
pub mod lie;
// NOTE: Retained as the full-DOF normal-form counterpart to `center`, pending integration.
#[allow(dead_code)]
pub mod normal;
pub mod point;
mod recurrences;
mod shared;
pub mod transforms;

pub(super) fn factorial(n: usize) -> f64 {
    let mut f = 1.0_f64;
    for i in 2..=n {
        f *= i as f64;
    }
    f
}
