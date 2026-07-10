use std::ops::Deref;

use crate::{
    math::numerics::{
        math::{is_finite_vec3, norm3, normalize3},
        quaternion::{quat_norm, quat_normalize},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Tolerance on the deviation of a direction-vector or quaternion norm from
/// unity, shared by [`require_unit_vec3`] and [`require_unit_quat`].
const UNIT_NORM_TOL: f64 = 1.0e-9;

/// A request that has passed validation. Cannot be constructed
/// without calling `Validatable::validate()`.
#[derive(Debug, Clone)]
pub struct Validated<T>(T);

impl<T> Validated<T> {
    /// Wrap a value that has been validated.
    ///
    /// This is `pub(crate)` so only `Validatable` implementations
    /// within the crate can construct a `Validated` wrapper.
    pub(crate) fn new(value: T) -> Self {
        Self(value)
    }

    /// Access the validated inner value.
    pub fn inner(&self) -> &T {
        &self.0
    }

    /// Consume the wrapper, returning the inner value.
    pub fn into_inner(self) -> T {
        self.0
    }
}

impl<T> AsRef<T> for Validated<T> {
    fn as_ref(&self) -> &T {
        self.inner()
    }
}

impl<T> Deref for Validated<T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        self.inner()
    }
}

/// Trait for types that can be validated to produce a `Validated<Self>`.
pub trait Validatable: Sized {
    fn validate(self) -> LeibnizResult<Validated<Self>>;
}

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

/// Require that a scalar value is finite and non-negative (>= 0).
#[inline]
pub fn require_non_negative_finite(v: f64, label: &str) -> LeibnizResult<()> {
    if !v.is_finite() || v < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and >= 0"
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

/// Require that a 3-vector is finite and unit-norm within [`UNIT_NORM_TOL`];
/// returns the EXACTLY-normalized vector (normalize after the tolerance check
/// so downstream math is exactly unit). Single home for body-axis and
/// direction-vector validation across the ADCS guidance, RPO, and analysis
/// packages. Validate-only callers ignore the returned vector (`?`).
#[inline]
pub fn require_unit_vec3(v: [f64; 3], label: &str) -> LeibnizResult<[f64; 3]> {
    if !is_finite_vec3(v) {
        return Err(LeibnizError::validation(format!(
            "{label} components must be finite, got {v:?}"
        )));
    }
    let norm = norm3(v);
    if (norm - 1.0).abs() > UNIT_NORM_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit vector within {UNIT_NORM_TOL:e} (got {v:?}, norm {norm})"
        )));
    }
    normalize3(v)
        .ok_or_else(|| LeibnizError::validation(format!("{label} norm {norm} is degenerate")))
}

/// Require that a scalar-first Hamilton quaternion `[qw, qx, qy, qz]` is
/// finite and unit-norm within [`UNIT_NORM_TOL`]. Single home for
/// quaternion-parameter validation.
#[inline]
pub fn require_unit_quat(q: [f64; 4], label: &str) -> LeibnizResult<()> {
    normalized_unit_quat(q, label).map(drop)
}

/// Require a finite, near-unit quaternion and return its exactly normalized value.
#[inline]
pub fn normalized_unit_quat(q: [f64; 4], label: &str) -> LeibnizResult<[f64; 4]> {
    let norm = quat_norm(q);
    if !norm.is_finite() || (norm - 1.0).abs() > UNIT_NORM_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit quaternion within {UNIT_NORM_TOL:e} (got {q:?}, norm {norm})"
        )));
    }
    quat_normalize(q)
        .ok_or_else(|| LeibnizError::validation(format!("{label} norm {norm} is degenerate")))
}
