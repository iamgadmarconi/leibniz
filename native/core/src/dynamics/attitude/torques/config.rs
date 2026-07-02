use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Pure-data torque model configuration (M2 adds Magnetic/Aero/Srp variants).
#[derive(Debug, Clone, PartialEq)]
pub enum TorqueModelConfig {
    GravityGradient { mu_km3_s2: f64 },
}

impl TorqueModelConfig {
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            TorqueModelConfig::GravityGradient { mu_km3_s2 } => {
                if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "gravity-gradient torque config: mu_km3_s2 must be \
                         finite and positive (got {mu_km3_s2})",
                    )));
                }
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validate_rejects_non_positive_and_non_finite_mu() {
        for mu in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(
                TorqueModelConfig::GravityGradient { mu_km3_s2: mu }
                    .validate()
                    .is_err(),
                "mu = {mu} must be rejected",
            );
        }
        assert!(
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: 398600.4418,
            }
            .validate()
            .is_ok(),
        );
    }
}
