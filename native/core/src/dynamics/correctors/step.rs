use super::types::LineSearchOptions;
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub(crate) fn infinity_norm(values: &[f64]) -> f64 {
    values
        .iter()
        .fold(0.0_f64, |acc, value| acc.max(value.abs()))
}

pub(crate) fn cap_delta_in_place(delta: &mut [f64], max_delta: Option<f64>) {
    let Some(limit) = max_delta else {
        return;
    };
    let norm = infinity_norm(delta);
    if norm > limit && norm.is_finite() && limit.is_finite() {
        let scale = limit / norm;
        for value in delta.iter_mut() {
            *value *= scale;
        }
    }
}

pub(crate) fn plain_step(x: &[f64], delta: &[f64], max_delta: Option<f64>) -> Vec<f64> {
    let mut bounded = delta.to_vec();
    cap_delta_in_place(&mut bounded, max_delta);
    x.iter()
        .zip(bounded.iter())
        .map(|(xi, di)| xi + di)
        .collect()
}

pub(crate) fn armijo_step<F>(
    x: &[f64],
    delta: &[f64],
    current_norm: f64,
    max_delta: Option<f64>,
    options: LineSearchOptions,
    mut residual_fn: F,
) -> LeibnizResult<(Vec<f64>, f64, f64)>
where
    F: FnMut(&[f64]) -> LeibnizResult<Vec<f64>>,
{
    let mut bounded = delta.to_vec();
    cap_delta_in_place(&mut bounded, max_delta);

    let mut alpha = 1.0_f64;
    let mut best_x = x.to_vec();
    let mut best_norm = current_norm;
    let mut best_alpha = 0.0_f64;

    while alpha >= options.min_alpha {
        let x_trial: Vec<f64> = x
            .iter()
            .zip(bounded.iter())
            .map(|(xi, di)| xi + alpha * di)
            .collect();
        let r_trial = match residual_fn(&x_trial) {
            Ok(residual) => residual,
            Err(_) => {
                alpha *= options.alpha_reduction;
                continue;
            }
        };
        let norm_trial = infinity_norm(&r_trial);
        if norm_trial <= (1.0 - options.armijo_c * alpha) * current_norm {
            return Ok((x_trial, norm_trial, alpha));
        }
        if norm_trial < best_norm {
            best_x = x_trial;
            best_norm = norm_trial;
            best_alpha = alpha;
        }
        alpha *= options.alpha_reduction;
    }

    if best_alpha > 0.0 {
        return Ok((best_x, best_norm, best_alpha));
    }

    Err(LeibnizError::Runtime(
        "Armijo line search failed to find a productive step".into(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn caps_plain_step_by_infinity_norm() {
        let x = [0.0, 0.0];
        let delta = [2.0, -1.0];
        let next = plain_step(&x, &delta, Some(1.0));
        assert!((next[0] - 1.0).abs() < 1.0e-12);
        assert!((next[1] + 0.5).abs() < 1.0e-12);
    }
}
