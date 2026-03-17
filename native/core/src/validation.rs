use crate::errors::{LeibnizError, LeibnizResult};

/// Require that a scalar value is finite (not NaN or ±infinity).
#[inline]
pub fn require_finite(v: f64, label: &str) -> LeibnizResult<()> {
    if !v.is_finite() {
        return Err(LeibnizError::validation(format!("{label} must be finite")));
    }
    Ok(())
}

/// Require that a scalar value is finite and strictly positive (> 0).
#[inline]
pub fn require_positive_finite(v: f64, label: &str) -> LeibnizResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and > 0"
        )));
    }
    Ok(())
}

/// Require that a scalar value is finite and strictly greater than `threshold`.
#[inline]
pub fn require_finite_gt(v: f64, threshold: f64, label: &str) -> LeibnizResult<()> {
    if !v.is_finite() || v <= threshold {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and > {threshold}"
        )));
    }
    Ok(())
}

/// Require that a scalar value is finite and in the open interval (lo, hi).
#[inline]
pub fn require_in_open_interval(v: f64, lo: f64, hi: f64, label: &str) -> LeibnizResult<()> {
    if !v.is_finite() || v <= lo || v >= hi {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and in ({lo}, {hi})"
        )));
    }
    Ok(())
}

/// Require that every element of a slice is finite.
#[inline]
pub fn require_all_finite(slice: &[f64], label: &str) -> LeibnizResult<()> {
    if slice.iter().any(|v| !v.is_finite()) {
        return Err(LeibnizError::validation(format!(
            "{label} must contain only finite values"
        )));
    }
    Ok(())
}

/// Require that a slice is finite and strictly increasing.
pub fn require_strictly_increasing(slice: &[f64], label: &str) -> LeibnizResult<()> {
    for w in slice.windows(2) {
        if !w[0].is_finite() || !w[1].is_finite() || w[1] <= w[0] {
            return Err(LeibnizError::validation(format!(
                "{label} must be finite and strictly increasing"
            )));
        }
    }
    Ok(())
}

/// Require that an optional value is finite when present.
#[inline]
pub fn require_optional_finite(v: Option<f64>, label: &str) -> LeibnizResult<()> {
    if let Some(v) = v
        && !v.is_finite()
    {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite when provided"
        )));
    }
    Ok(())
}

/// Require that an optional value is finite and > 0 when present.
#[inline]
pub fn require_optional_positive_finite(v: Option<f64>, label: &str) -> LeibnizResult<()> {
    if let Some(v) = v
        && (!v.is_finite() || v <= 0.0)
    {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and > 0 when provided"
        )));
    }
    Ok(())
}
