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

pub fn interpolate_array<const STRIDE: usize>(
    values: &[f64],
    segment: InterpolationSegment,
) -> [f64; STRIDE] {
    let mut out = [0.0; STRIDE];
    interpolate_stride(values, STRIDE, segment, &mut out);
    out
}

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

pub fn interpolate_scalar(values: &[f64], segment: InterpolationSegment) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values[segment.lo] + segment.frac * (values[segment.hi] - values[segment.lo])
}
