use crate::errors::{LeibnizError, LeibnizResult};

use super::types::{LambertSpec, MultiRevBranch, TransferPath};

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

#[derive(Debug, Clone, PartialEq)]
pub struct LambertPorkchopRequest {
    pub departure_states: Vec<[f64; 6]>,
    pub arrival_states: Vec<[f64; 6]>,
    pub departure_ets: Vec<f64>,
    pub arrival_ets: Vec<f64>,
    pub mu: f64,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

impl LambertPorkchopRequest {
    pub fn validate(&self) -> LeibnizResult<()> {
        fn validate_states(label: &str, states: &[[f64; 6]]) -> LeibnizResult<()> {
            if states.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label} must contain at least one sample"
                )));
            }
            for (idx, state) in states.iter().enumerate() {
                if state.iter().any(|value| !value.is_finite()) {
                    return Err(LeibnizError::validation(format!(
                        "{label}[{idx}] must contain only finite values"
                    )));
                }
            }
            Ok(())
        }

        fn validate_times(label: &str, times: &[f64]) -> LeibnizResult<()> {
            if times.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label} must contain at least one sample"
                )));
            }
            if times.iter().any(|value| !value.is_finite()) {
                return Err(LeibnizError::validation(format!(
                    "{label} must contain only finite values"
                )));
            }
            for window in times.windows(2) {
                if window[1] <= window[0] {
                    return Err(LeibnizError::validation(format!(
                        "{label} must be strictly increasing"
                    )));
                }
            }
            Ok(())
        }

        validate_states("departure_states", &self.departure_states)?;
        validate_states("arrival_states", &self.arrival_states)?;
        validate_times("departure_ets", &self.departure_ets)?;
        validate_times("arrival_ets", &self.arrival_ets)?;

        if self.departure_states.len() != self.departure_ets.len() {
            return Err(LeibnizError::validation(
                "departure_states and departure_ets must have the same length",
            ));
        }
        if self.arrival_states.len() != self.arrival_ets.len() {
            return Err(LeibnizError::validation(
                "arrival_states and arrival_ets must have the same length",
            ));
        }
        if !self.mu.is_finite() || self.mu <= 0.0 {
            return Err(LeibnizError::validation(
                "Lambert gravitational parameter must be positive and finite",
            ));
        }
        Ok(())
    }
}
