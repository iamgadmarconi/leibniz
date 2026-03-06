use num_complex::Complex;

pub type C64 = Complex<f64>;

/// Geometric and spectral data for a collinear libration point (L1, L2, L3).
///
/// Carries the minimal information the Hamiltonian construction and
/// normal-form routines need, without importing any domain model.
pub struct CollinearPointData {
    /// Mass parameter mu = m2 / (m1 + m2), in (0, 1).
    pub mu: f64,
    /// Characteristic length (distance from equilibrium to nearest primary).
    pub gamma: f64,
    /// Sign convention: +1 or -1 depending on which side of the primary the
    /// equilibrium sits.
    pub sign: f64,
    /// Equilibrium offset along x-axis in the synodic frame.
    pub a: f64,
    /// Pre-computed Legendre coefficients c_n for n = 0 .. max_deg+1.
    /// `cn(n)` returns `cn_coeffs[n]`.
    pub cn_coeffs: Vec<f64>,
    /// Linear eigenvalues: (lambda, omega_1, omega_2).
    pub linear_modes: (f64, f64, f64),
    /// Eigenvector-based symplectic transform C (local -> real-modal).
    pub nf_transform: [[C64; 6]; 6],
    /// Inverse transform C^{-1} (real-modal -> local).
    pub nf_transform_inv: [[C64; 6]; 6],
}

impl CollinearPointData {
    /// Potential expansion coefficient c_n.
    #[inline]
    pub fn cn(&self, n: usize) -> f64 {
        if n < self.cn_coeffs.len() {
            self.cn_coeffs[n]
        } else {
            0.0
        }
    }
}

/// Geometric and spectral data for a triangular libration point (L4, L5).
pub struct TriangularPointData {
    /// Mass parameter mu = m2 / (m1 + m2).
    pub mu: f64,
    /// +1 for L4, -1 for L5.
    pub sign: f64,
    /// Linear eigenvalues: (lambda, omega_1, omega_2).
    pub linear_modes: (f64, f64, f64),
    /// Eigenvector-based symplectic transform C.
    pub nf_transform: [[C64; 6]; 6],
    /// Inverse transform C^{-1}.
    pub nf_transform_inv: [[C64; 6]; 6],
}

/// Unified enum for dispatch inside construction / transform routines.
pub enum LibrationPoint {
    Collinear(CollinearPointData),
    Triangular(TriangularPointData),
}

impl LibrationPoint {
    #[inline]
    pub fn linear_modes(&self) -> (f64, f64, f64) {
        match self {
            Self::Collinear(p) => p.linear_modes,
            Self::Triangular(p) => p.linear_modes,
        }
    }

    #[inline]
    pub fn nf_transform(&self) -> &[[C64; 6]; 6] {
        match self {
            Self::Collinear(p) => &p.nf_transform,
            Self::Triangular(p) => &p.nf_transform,
        }
    }

    #[inline]
    pub fn nf_transform_inv(&self) -> &[[C64; 6]; 6] {
        match self {
            Self::Collinear(p) => &p.nf_transform_inv,
            Self::Triangular(p) => &p.nf_transform_inv,
        }
    }

    #[inline]
    pub fn mu(&self) -> f64 {
        match self {
            Self::Collinear(p) => p.mu,
            Self::Triangular(p) => p.mu,
        }
    }

    /// Which canonical pairs are elliptic and should be complexified.
    /// Collinear: pairs 1,2 (index 0 is hyperbolic).
    /// Triangular: all three pairs 0,1,2.
    #[inline]
    pub fn mix_pairs(&self) -> &[usize] {
        match self {
            Self::Collinear(_) => &[1, 2],
            Self::Triangular(_) => &[0, 1, 2],
        }
    }

    #[inline]
    pub fn is_triangular(&self) -> bool {
        matches!(self, Self::Triangular(_))
    }
}
