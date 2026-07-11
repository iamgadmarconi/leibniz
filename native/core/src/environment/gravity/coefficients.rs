use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Maximum degree present in the supported EGM2008 coefficient source.
pub const EGM2008_SOURCE_MAX_DEGREE: usize = 2_190;
/// Maximum order present in the supported EGM2008 coefficient source.
pub const EGM2008_SOURCE_MAX_ORDER: usize = 2_159;

/// Maximum spherical-harmonic degree/order admitted to the propagation kernel.
///
/// EGM2008 contains higher degrees, but the current evaluator allocates two
/// rectangular associated-Legendre workspaces per force evaluation. Capping the
/// execution truncation at 360 bounds each workspace to at most 130,321 values.
pub const SPHERICAL_HARMONIC_EXECUTION_MAX_DEGREE: usize = 360;

/// Validated degree/order and derived allocation work for one gravity model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SphericalHarmonicTruncation {
    degree: u16,
    order: u16,
    rectangular_len: usize,
    coefficient_count: usize,
}

impl SphericalHarmonicTruncation {
    /// Validate one explicit spherical-harmonic degree/order pair.
    pub fn new(degree: usize, order: usize) -> LeibnizResult<Self> {
        if degree < 2 {
            return Err(LeibnizError::validation(
                "spherical harmonic degree must be at least 2",
            ));
        }
        if degree > SPHERICAL_HARMONIC_EXECUTION_MAX_DEGREE {
            return Err(LeibnizError::validation(format!(
                "spherical harmonic degree {degree} exceeds the kernel execution ceiling of \
                 {SPHERICAL_HARMONIC_EXECUTION_MAX_DEGREE} (the EGM2008 source supports up to \
                 degree {EGM2008_SOURCE_MAX_DEGREE})",
            )));
        }
        if order > degree {
            return Err(LeibnizError::validation(format!(
                "spherical harmonic order {order} must be less than or equal to degree {degree}",
            )));
        }

        let rows = degree.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("spherical harmonic degree overflows allocation dimensions")
        })?;
        let stride = order.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("spherical harmonic order overflows allocation dimensions")
        })?;
        let rectangular_len = rows.checked_mul(stride).ok_or_else(|| {
            LeibnizError::validation("spherical harmonic workspace dimensions overflow")
        })?;

        let mut coefficient_count = 0_usize;
        for n in 2..=degree {
            let row_count = n.min(order).checked_add(1).ok_or_else(|| {
                LeibnizError::validation("spherical harmonic coefficient row width overflows")
            })?;
            coefficient_count = coefficient_count.checked_add(row_count).ok_or_else(|| {
                LeibnizError::validation("spherical harmonic coefficient count overflows")
            })?;
        }

        Ok(Self {
            degree: degree as u16,
            order: order as u16,
            rectangular_len,
            coefficient_count,
        })
    }

    /// Validate a declaration whose omitted order means full order.
    pub fn from_optional_order(degree: usize, order: Option<usize>) -> LeibnizResult<Self> {
        Self::new(degree, order.unwrap_or(degree))
    }

    pub const fn degree(self) -> usize {
        self.degree as usize
    }

    pub const fn order(self) -> usize {
        self.order as usize
    }

    pub const fn row_count(self) -> usize {
        self.degree() + 1
    }

    pub const fn stride(self) -> usize {
        self.order() + 1
    }

    pub const fn rectangular_len(self) -> usize {
        self.rectangular_len
    }

    pub const fn coefficient_count(self) -> usize {
        self.coefficient_count
    }

    pub(crate) fn coefficient_index(self, n: usize, m: usize) -> Option<usize> {
        if n < 2 || n > self.degree() || m > n || m > self.order() {
            return None;
        }

        let order = self.order();
        let triangular_end = (n - 1).min(order);
        let triangular_count = if triangular_end >= 2 {
            (triangular_end + 1) * (triangular_end + 2) / 2 - 3
        } else {
            0
        };
        let constant_start = order.saturating_add(1).max(2);
        let constant_count = n.saturating_sub(constant_start).saturating_mul(order + 1);
        let index = triangular_count + constant_count + m;
        (index < self.coefficient_count).then_some(index)
    }
}

/// Complete finite coefficient table for one validated truncation.
#[derive(Debug)]
pub(crate) struct SphericalHarmonicCoefficients {
    truncation: SphericalHarmonicTruncation,
    values: Box<[[f64; 2]]>,
}

impl SphericalHarmonicCoefficients {
    pub(crate) fn from_complete_values(
        truncation: SphericalHarmonicTruncation,
        values: Vec<[f64; 2]>,
    ) -> Result<Self, String> {
        if values.len() != truncation.coefficient_count() {
            return Err(format!(
                "spherical harmonic coefficient count {} does not match required count {}",
                values.len(),
                truncation.coefficient_count(),
            ));
        }
        if let Some((index, values)) = values
            .iter()
            .enumerate()
            .find(|(_, values)| !values[0].is_finite() || !values[1].is_finite())
        {
            return Err(format!(
                "spherical harmonic coefficient pair at compact index {index} must be finite, \
                 got C={} S={}",
                values[0], values[1],
            ));
        }
        Ok(Self {
            truncation,
            values: values.into_boxed_slice(),
        })
    }

    pub(crate) const fn truncation(&self) -> SphericalHarmonicTruncation {
        self.truncation
    }

    pub(crate) fn coefficient(&self, n: usize, m: usize) -> [f64; 2] {
        let index = self
            .truncation
            .coefficient_index(n, m)
            .expect("validated evaluator indices must lie inside the coefficient table");
        self.values[index]
    }
}

#[cfg(test)]
mod tests {
    use super::SphericalHarmonicTruncation;

    #[test]
    fn compact_indices_cover_every_required_coefficient_exactly_once() {
        for order in [0, 1, 2, 3, 8] {
            let truncation = SphericalHarmonicTruncation::new(8, order)
                .expect("bounded truncation should validate");
            let mut indices = Vec::new();
            for n in 2..=truncation.degree() {
                for m in 0..=n.min(truncation.order()) {
                    indices.push(
                        truncation
                            .coefficient_index(n, m)
                            .expect("required coefficient should have an index"),
                    );
                }
            }

            assert_eq!(
                indices,
                (0..truncation.coefficient_count()).collect::<Vec<_>>()
            );
        }
    }

    #[test]
    fn spherical_harmonic_truncation_rejects_unsupported_or_overflowing_dimensions_before_allocation()
     {
        for degree in [361, usize::MAX] {
            let error = SphericalHarmonicTruncation::new(degree, 0)
                .expect_err("unsupported dimensions must fail before allocation");
            assert!(
                error.to_string().contains("execution ceiling"),
                "unexpected error for degree {degree}: {error}",
            );
        }
    }

    #[test]
    fn spherical_harmonic_coefficients_are_valid_by_construction() {
        let truncation =
            SphericalHarmonicTruncation::new(2, 1).expect("bounded truncation should validate");
        let wrong_count = super::SphericalHarmonicCoefficients::from_complete_values(
            truncation,
            vec![[0.0, 0.0]],
        )
        .expect_err("incomplete compact storage must fail");
        assert!(wrong_count.contains("does not match required count"));

        let nonfinite = super::SphericalHarmonicCoefficients::from_complete_values(
            truncation,
            vec![[0.0, 0.0], [f64::NAN, 0.0]],
        )
        .expect_err("non-finite compact storage must fail");
        assert!(nonfinite.contains("must be finite"));
    }
}
