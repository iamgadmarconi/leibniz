use crate::errors::{LeibnizError, LeibnizResult};

pub const DEFAULT_ACCEL_DIAGNOSTIC_POINTS: usize = 4_000;
pub const MAX_ACCEL_DIAGNOSTIC_POINTS: usize = 50_000;

#[derive(Debug, Clone, Copy)]
pub struct DiagnosticsOptions {
    pub return_accel_diagnostics: bool,
    pub max_points: usize,
}

impl Default for DiagnosticsOptions {
    fn default() -> Self {
        Self {
            return_accel_diagnostics: false,
            max_points: DEFAULT_ACCEL_DIAGNOSTIC_POINTS,
        }
    }
}

impl DiagnosticsOptions {
    pub fn validate(self) -> LeibnizResult<Self> {
        if self.max_points == 0 {
            return Err(LeibnizError::validation(
                "diagnostics max_points must be greater than zero",
            ));
        }
        if self.max_points > MAX_ACCEL_DIAGNOSTIC_POINTS {
            return Err(LeibnizError::validation(format!(
                "diagnostics max_points ({}) exceeds the supported limit of {}",
                self.max_points, MAX_ACCEL_DIAGNOSTIC_POINTS
            )));
        }
        Ok(self)
    }
}
