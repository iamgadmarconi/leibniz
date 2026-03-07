/// Hamiltonian normal-form computations for CR3BP libration points.
///
/// # Module structure
///
/// - `point`        – libration point data types (collinear, triangular)
/// - `construction` – build polynomial Hamiltonians (T/R/A recurrences, potential, kinetic, Coriolis)
/// - `transforms`   – coordinate system changes (complexification, local/modal/synodic)
/// - `lie`          – core Lie series operations (homological equation, exp(L_G))
/// - `center`       – center-manifold partial normalization
/// - `normal`       – full normal-form reduction

#[allow(dead_code, unused_imports)]
pub mod center;
#[allow(dead_code, unused_imports)]
pub mod construction;
#[allow(dead_code, unused_imports)]
pub mod lie;
#[allow(dead_code, unused_imports)]
pub mod normal;
#[allow(dead_code, unused_imports)]
pub mod point;
#[allow(dead_code, unused_imports)]
pub mod transforms;

pub(super) fn factorial(n: usize) -> f64 {
    let mut f = 1.0_f64;
    for i in 2..=n {
        f *= i as f64;
    }
    f
}
