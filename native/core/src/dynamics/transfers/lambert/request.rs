use super::types::{LambertSpec, MultiRevBranch, TransferPath};
use crate::{
    dynamics::transfers::budget::TransferWorkBudget,
    math::numerics::math::norm3,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_all_finite, require_positive_finite},
    },
};

#[derive(Debug, Clone, PartialEq)]
pub struct LambertRequest {
    pub r1: [f64; 3],
    pub r2: [f64; 3],
    pub tof_seconds: f64,
    pub revolutions: usize,
    pub mu: f64,
    pub prograde: bool,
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
            prograde: spec.prograde,
            path: spec.path,
            branch: spec.branch,
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        TransferWorkBudget::default().validate_revolutions(self.revolutions)?;
        require_all_finite(&self.r1, "r1")?;
        require_all_finite(&self.r2, "r2")?;
        require_positive_finite(self.tof_seconds, "Lambert time of flight")?;
        require_positive_finite(self.mu, "Lambert gravitational parameter")?;
        let r1_norm2 = norm3(self.r1).powi(2);
        let r2_norm2 = norm3(self.r2).powi(2);
        if r1_norm2 <= 0.0 || r2_norm2 <= 0.0 {
            return Err(LeibnizError::validation(
                "Lambert endpoint position vectors must be non-zero",
            ));
        }
        Ok(())
    }
}
