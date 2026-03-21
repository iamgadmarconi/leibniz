/// Perturbation sources for GVE integration.
///
/// All perturbations provide RTN acceleration at a given orbital state and time.
/// J2, third-body, and low-thrust perturbations can be added later as separate
/// `Perturbation` implementations without changing the kernel.

/// All perturbation sources return RTN acceleration at a given state and time.
pub trait Perturbation {
    fn acceleration_rtn(&self, state: &[f64; 6], t: f64, mu: f64) -> [f64; 3];
}

/// Impulsive delta-v (Dirac-like). Used for sensitivity analysis,
/// not for ODE integration.
pub struct ImpulsiveDv {
    pub dv_rtn: [f64; 3],
}

impl Perturbation for ImpulsiveDv {
    fn acceleration_rtn(&self, _state: &[f64; 6], _t: f64, _mu: f64) -> [f64; 3] {
        self.dv_rtn
    }
}
