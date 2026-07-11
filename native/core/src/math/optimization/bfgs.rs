/// Damped BFGS Hessian approximation for SQP.
///
/// Maintains a dense symmetric positive-definite approximation B to the
/// Lagrangian Hessian.  Uses Powell's damped update to guarantee positive
/// definiteness even when the curvature condition is not met.

/// Dense BFGS approximation stored as a flat row-major n x n matrix.
use crate::math::numerics::math::dot;
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub(crate) struct BfgsHessian {
    /// Row-major n x n matrix.
    pub data: Vec<f64>,
    pub n: usize,
}

impl BfgsHessian {
    /// Initialize to a scaled identity matrix.
    pub(crate) fn identity(n: usize, scale: f64) -> LeibnizResult<Self> {
        if !scale.is_finite() || scale <= 0.0 {
            return Err(LeibnizError::validation(
                "BFGS identity scale must be finite and positive",
            ));
        }
        let cells = n
            .checked_mul(n)
            .ok_or_else(|| LeibnizError::validation("BFGS Hessian shape arithmetic overflowed"))?;
        if cells > super::budget::MAX_OPTIMIZATION_DENSE_CELLS {
            return Err(LeibnizError::validation(format!(
                "BFGS Hessian has {cells} cells, exceeding ceiling {}",
                super::budget::MAX_OPTIMIZATION_DENSE_CELLS
            )));
        }
        let mut data = vec![0.0; cells];
        for i in 0..n {
            data[i * n + i] = scale;
        }
        Ok(Self { data, n })
    }

    /// Access element (i, j).
    #[inline]
    fn get(&self, i: usize, j: usize) -> f64 {
        self.data[i * self.n + j]
    }

    /// Set element (i, j).
    #[inline]
    fn set(&mut self, i: usize, j: usize, v: f64) {
        self.data[i * self.n + j] = v;
    }

    /// Perform a damped BFGS update.
    ///
    /// `s` = x_{k+1} - x_k  (step vector)
    /// `y` = grad_L_{k+1} - grad_L_k  (Lagrangian gradient difference)
    /// `damping_threshold` = theta threshold (typically 0.2)
    ///
    /// The update preserves positive definiteness by damping `y` toward `B*s`
    /// when the curvature condition s^T y < theta * s^T B s is not satisfied.
    pub fn update(&mut self, s: &[f64], y: &[f64], damping_threshold: f64) {
        let n = self.n;
        debug_assert_eq!(s.len(), n);
        debug_assert_eq!(y.len(), n);

        // Compute B*s
        let bs = self.matvec(s);

        let s_bs = dot(s, &bs);
        if s_bs.abs() < 1.0e-30 {
            return; // skip degenerate update
        }

        let s_y = dot(s, y);

        // Powell damping: choose theta so that r = theta*y + (1-theta)*Bs
        // satisfies s^T r >= damping_threshold * s^T B s
        let theta = if s_y >= damping_threshold * s_bs {
            1.0
        } else {
            (1.0 - damping_threshold) * s_bs / (s_bs - s_y)
        };

        // Damped gradient difference r = theta*y + (1-theta)*Bs
        let mut r = vec![0.0; n];
        for i in 0..n {
            r[i] = theta * y[i] + (1.0 - theta) * bs[i];
        }

        let s_r = dot(s, &r);
        if s_r.abs() < 1.0e-30 {
            return;
        }

        // BFGS update: B <- B - (Bs)(Bs)^T / (s^T Bs) + r r^T / (s^T r)
        for i in 0..n {
            for j in 0..n {
                let val = self.get(i, j) - bs[i] * bs[j] / s_bs + r[i] * r[j] / s_r;
                self.set(i, j, val);
            }
        }
    }

    /// Matrix-vector product B * v.
    pub fn matvec(&self, v: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut result = vec![0.0; n];
        for i in 0..n {
            let mut sum = 0.0;
            for j in 0..n {
                sum += self.get(i, j) * v[j];
            }
            result[i] = sum;
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn identity_matvec() {
        let b = BfgsHessian::identity(3, 1.0).unwrap();
        let v = [2.0, 3.0, 4.0];
        let result = b.matvec(&v);
        assert!((result[0] - 2.0).abs() < 1.0e-15);
        assert!((result[1] - 3.0).abs() < 1.0e-15);
        assert!((result[2] - 4.0).abs() < 1.0e-15);
    }

    #[test]
    fn update_preserves_symmetry() {
        let mut b = BfgsHessian::identity(3, 1.0).unwrap();
        let s = [1.0, 0.5, -0.3];
        let y = [2.0, 1.0, 0.5];
        b.update(&s, &y, 0.2);
        for i in 0..3 {
            for j in (i + 1)..3 {
                assert!(
                    (b.get(i, j) - b.get(j, i)).abs() < 1.0e-14,
                    "asymmetry at ({i},{j})"
                );
            }
        }
    }

    #[test]
    fn update_preserves_positive_definiteness() {
        let mut b = BfgsHessian::identity(2, 1.0).unwrap();
        // Negative curvature case: s^T y < 0
        let s = [1.0, 0.0];
        let y = [-0.5, 0.0];
        b.update(&s, &y, 0.2);
        // Check eigenvalues via trace and determinant
        let trace = b.get(0, 0) + b.get(1, 1);
        let det = b.get(0, 0) * b.get(1, 1) - b.get(0, 1) * b.get(1, 0);
        assert!(trace > 0.0, "trace should be positive: {trace}");
        assert!(det > 0.0, "determinant should be positive: {det}");
    }
}
