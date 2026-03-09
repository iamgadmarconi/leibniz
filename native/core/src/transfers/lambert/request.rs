use crate::errors::{LeibnizError, LeibnizResult};

use super::types::{LambertSpec, MultiRevBranch, TransferPath};

#[derive(Debug, Clone, PartialEq)]
pub struct LambertRequest {
    pub r1: [f64; 3],
    pub r2: [f64; 3],
    pub tof_seconds: f64,
    pub revolutions: usize,
    pub mu: f64,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

impl LambertRequest {
    pub fn from_spec(spec: LambertSpec) -> LeibnizResult<Self> {
        let request = Self {
            r1: spec.r1,
            r2: spec.r2,
            tof_seconds: spec.tof_seconds,
            revolutions: spec.revolutions,
            mu: spec.mu,
            path: spec.path,
            branch: spec.branch,
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        fn validate_vec(label: &str, values: &[f64; 3]) -> LeibnizResult<()> {
            if values.iter().all(|value| value.is_finite()) {
                Ok(())
            } else {
                Err(LeibnizError::validation(format!(
                    "{label} must contain only finite values"
                )))
            }
        }

        validate_vec("r1", &self.r1)?;
        validate_vec("r2", &self.r2)?;
        if !self.tof_seconds.is_finite() || self.tof_seconds <= 0.0 {
            return Err(LeibnizError::validation(
                "Lambert time of flight must be positive and finite",
            ));
        }
        if !self.mu.is_finite() || self.mu <= 0.0 {
            return Err(LeibnizError::validation(
                "Lambert gravitational parameter must be positive and finite",
            ));
        }
        let r1_norm2 = self.r1.iter().map(|value| value * value).sum::<f64>();
        let r2_norm2 = self.r2.iter().map(|value| value * value).sum::<f64>();
        if r1_norm2 <= 0.0 || r2_norm2 <= 0.0 {
            return Err(LeibnizError::validation(
                "Lambert endpoint position vectors must be non-zero",
            ));
        }
        Ok(())
    }
}
