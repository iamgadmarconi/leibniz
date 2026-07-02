//! Linear interpolation over uniformly-strided sampled series.
//!
//! An [`InterpolationSegment`] is produced by [`interpolation_segment`] against
//! a specific `times` slice and encodes the two sample indices (`lo`, `hi`) that
//! bracket a query time plus the interpolation fraction `frac`. The
//! `interpolate_*` helpers then read `values` at those indices.
//!
//! # Contract
//!
//! The `interpolate_*` helpers assume the caller pairs a `segment` with a
//! `values`/`stride` (and, for the series variants, `samples_per_series` and
//! `series_index`) describing the **same** series the segment was computed
//! against. Concretely, `values.len()` must be at least
//! `(segment.hi + 1) * stride` for [`interpolate_stride`]/[`interpolate_array`],
//! at least `base + (segment.hi + 1) * stride` for the series variants (where
//! `base = series_index * samples_per_series * stride`), and at least
//! `segment.hi + 1` for [`interpolate_scalar`]. Because a segment is normally
//! obtained from the very slice being interpolated, this holds by construction;
//! violating it (e.g. reusing a segment against a shorter series) panics via an
//! out-of-bounds index. See the `# Panics` section on each helper.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InterpolationSegment {
    pub lo: usize,
    pub hi: usize,
    pub frac: f64,
}

pub fn validate_sampled_series_len(
    sample_name: &str,
    value_len: usize,
    expected_len: usize,
) -> LeibnizResult<()> {
    if value_len != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "{sample_name} length ({value_len}) != expected length ({expected_len})"
        )));
    }
    Ok(())
}

pub fn validate_strictly_increasing_times(times: &[f64], label: &str) -> LeibnizResult<()> {
    if times.len() < 2 {
        return Err(LeibnizError::ValueError(format!(
            "{label} requires at least 2 time samples"
        )));
    }
    for w in times.windows(2) {
        if !w[0].is_finite() || !w[1].is_finite() || w[1] <= w[0] {
            return Err(LeibnizError::ValueError(format!(
                "{label} must be strictly increasing"
            )));
        }
    }
    Ok(())
}

pub fn validate_non_empty_sample_times(
    times: &[f64],
    label: &str,
    max_points: usize,
) -> LeibnizResult<()> {
    if times.is_empty() {
        return Err(LeibnizError::ValueError(format!(
            "{label} must be non-empty"
        )));
    }
    if times.len() > max_points {
        return Err(LeibnizError::ValueError(format!(
            "{label} length ({}) exceeds the supported limit of {}",
            times.len(),
            max_points
        )));
    }
    if times.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::ValueError(format!(
            "{label} must contain only finite values"
        )));
    }
    for window in times.windows(2) {
        if window[1] <= window[0] {
            return Err(LeibnizError::ValueError(format!(
                "{label} must be strictly increasing"
            )));
        }
    }
    Ok(())
}

pub fn validate_finite_slice(values: &[f64], label: &str) -> LeibnizResult<()> {
    if values.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::ValueError(format!(
            "{label} must contain only finite values"
        )));
    }
    Ok(())
}

pub fn interpolation_segment(times: &[f64], t: f64) -> InterpolationSegment {
    if times.len() <= 1 {
        return InterpolationSegment {
            lo: 0,
            hi: 0,
            frac: 0.0,
        };
    }
    let n = times.len();
    let last = n - 1;
    let lo = if t <= times[0] {
        0
    } else if t >= times[last] {
        last - 1
    } else {
        let mut lo = 0usize;
        let mut hi = last;
        while hi - lo > 1 {
            let mid = lo + (hi - lo) / 2;
            if times[mid] <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    };
    let hi = lo + 1;
    let dt = times[hi] - times[lo];
    let frac = if dt > 0.0 {
        ((t - times[lo]) / dt).clamp(0.0, 1.0)
    } else {
        0.0
    };
    InterpolationSegment { lo, hi, frac }
}

/// Linearly interpolate a single strided record into `out`.
///
/// # Panics
///
/// Panics if `values.len() < (segment.hi + 1) * stride`, i.e. if `segment` was
/// computed against a longer series than `values` describes. See the
/// module-level contract.
pub fn interpolate_stride(
    values: &[f64],
    stride: usize,
    segment: InterpolationSegment,
    out: &mut [f64],
) {
    debug_assert_eq!(stride, out.len());
    let b0 = segment.lo * stride;
    let b1 = segment.hi * stride;
    for axis in 0..stride {
        out[axis] = values[b0 + axis] + segment.frac * (values[b1 + axis] - values[b0 + axis]);
    }
}

/// Linearly interpolate a single strided record from series `series_index`
/// into `out`.
///
/// # Panics
///
/// Panics if `values.len() < series_index * samples_per_series * stride
/// + (segment.hi + 1) * stride`, i.e. if `segment`, `samples_per_series`, or
/// `series_index` do not match the layout of `values`. See the module-level
/// contract.
pub fn interpolate_series_stride(
    values: &[f64],
    samples_per_series: usize,
    stride: usize,
    series_index: usize,
    segment: InterpolationSegment,
    out: &mut [f64],
) {
    debug_assert_eq!(stride, out.len());
    let base = series_index * samples_per_series * stride;
    let b0 = base + segment.lo * stride;
    let b1 = base + segment.hi * stride;
    for axis in 0..stride {
        out[axis] = values[b0 + axis] + segment.frac * (values[b1 + axis] - values[b0 + axis]);
    }
}

/// Linearly interpolate a single `STRIDE`-wide record and return it.
///
/// # Panics
///
/// Panics if `values.len() < (segment.hi + 1) * STRIDE`. See the module-level
/// contract.
pub fn interpolate_array<const STRIDE: usize>(
    values: &[f64],
    segment: InterpolationSegment,
) -> [f64; STRIDE] {
    let mut out = [0.0; STRIDE];
    interpolate_stride(values, STRIDE, segment, &mut out);
    out
}

/// Linearly interpolate a single `STRIDE`-wide record from series
/// `series_index` and return it.
///
/// # Panics
///
/// Panics if `values.len() < series_index * samples_per_series * STRIDE
/// + (segment.hi + 1) * STRIDE`. See the module-level contract.
pub fn interpolate_series_array<const STRIDE: usize>(
    values: &[f64],
    samples_per_series: usize,
    series_index: usize,
    segment: InterpolationSegment,
) -> [f64; STRIDE] {
    let mut out = [0.0; STRIDE];
    interpolate_series_stride(
        values,
        samples_per_series,
        STRIDE,
        series_index,
        segment,
        &mut out,
    );
    out
}

/// Linearly interpolate a scalar series at `segment`.
///
/// Returns `0.0` for an empty `values`.
///
/// # Panics
///
/// Panics if `values.len() <= segment.hi` for a non-empty `values` (for
/// example, reusing a `segment` whose `hi == 1` against a single-element
/// series). See the module-level contract.
pub fn interpolate_scalar(values: &[f64], segment: InterpolationSegment) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values[segment.lo] + segment.frac * (values[segment.hi] - values[segment.lo])
}
