use crate::errors::{LeibnizError, LeibnizResult};

#[derive(Debug, Clone)]
pub(crate) struct StepProposal {
    pub prediction: Vec<f64>,
    pub step_hint: Option<Vec<f64>>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct SecantSupport {
    tangent: Option<Vec<f64>>,
}

impl SecantSupport {
    pub(crate) fn seed(&mut self, tangent: Option<Vec<f64>>) {
        self.tangent = tangent;
    }

    pub(crate) fn tangent(&self) -> Option<&[f64]> {
        self.tangent.as_deref()
    }

    pub(crate) fn on_accept(&mut self, prev_repr: &[f64], curr_repr: &[f64]) {
        if prev_repr.len() != curr_repr.len() {
            self.tangent = None;
            return;
        }
        let diff: Vec<f64> = curr_repr
            .iter()
            .zip(prev_repr)
            .map(|(&curr, &prev)| curr - prev)
            .collect();
        self.tangent = normalize(&diff);
    }
}

pub(crate) fn seed_secant_tangent(
    seed_repr: &[f64],
    initial_step: &[f64],
    parameter_indices: Option<&[usize]>,
) -> LeibnizResult<Option<Vec<f64>>> {
    let proposal = natural_predict(seed_repr, initial_step, parameter_indices)?;
    let diff: Vec<f64> = proposal
        .prediction
        .iter()
        .zip(seed_repr)
        .map(|(&prediction, &seed)| prediction - seed)
        .collect();
    Ok(normalize(&diff))
}

pub(crate) fn natural_predict(
    last_solution: &[f64],
    step: &[f64],
    parameter_indices: Option<&[usize]>,
) -> LeibnizResult<StepProposal> {
    let mut prediction = last_solution.to_vec();
    match parameter_indices {
        Some(indices) => {
            if indices.len() != step.len() {
                return Err(LeibnizError::validation(
                    "natural predictor step length must match the parameter index count",
                ));
            }
            for (&index, &delta) in indices.iter().zip(step) {
                prediction[index] += delta;
            }
        }
        None => {
            if prediction.len() != step.len() {
                return Err(LeibnizError::validation(
                    "natural predictor step length must match the state dimension",
                ));
            }
            for (value, &delta) in prediction.iter_mut().zip(step) {
                *value += delta;
            }
        }
    }
    Ok(StepProposal {
        prediction,
        step_hint: Some(step.to_vec()),
    })
}

pub(crate) fn secant_predict(
    last_solution: &[f64],
    step: &[f64],
    tangent: Option<&[f64]>,
) -> StepProposal {
    let step_scalar = secant_step_scalar(step);
    let mut prediction = last_solution.to_vec();
    match tangent {
        Some(tangent) if tangent.len() == prediction.len() => {
            for (value, &direction) in prediction.iter_mut().zip(tangent) {
                *value += direction * step_scalar;
            }
        }
        _ => {
            if let Some(first) = prediction.first_mut() {
                *first += step_scalar;
            }
        }
    }
    StepProposal {
        prediction,
        step_hint: Some(step.to_vec()),
    }
}

pub(crate) fn accept_step(
    step: &[f64],
    proposal: &StepProposal,
    step_min: f64,
    step_max: f64,
) -> Vec<f64> {
    clamp_step(
        proposal.step_hint.as_deref().unwrap_or(step),
        step_min,
        step_max,
    )
}

pub(crate) fn reject_step(
    step: &[f64],
    shrink_factor: f64,
    step_min: f64,
    step_max: f64,
) -> Vec<f64> {
    let shrunk: Vec<f64> = step.iter().map(|value| value * shrink_factor).collect();
    clamp_step(&shrunk, step_min, step_max)
}

pub(crate) fn clamp_step(step: &[f64], step_min: f64, step_max: f64) -> Vec<f64> {
    step.iter()
        .map(|&value| {
            let magnitude = value.abs().clamp(step_min, step_max);
            value.signum() * magnitude
        })
        .collect()
}

fn secant_step_scalar(step: &[f64]) -> f64 {
    if step.len() == 1 {
        step[0]
    } else {
        step.iter().map(|value| value * value).sum::<f64>().sqrt()
    }
}

fn normalize(values: &[f64]) -> Option<Vec<f64>> {
    let norm = values.iter().map(|value| value * value).sum::<f64>().sqrt();
    if norm == 0.0 || !norm.is_finite() {
        return None;
    }
    Some(values.iter().map(|value| value / norm).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn natural_predictor_updates_selected_state_components() {
        let proposal = natural_predict(&[1.0, 2.0, 3.0, 4.0], &[0.5, -0.25], Some(&[0, 2]))
            .expect("natural prediction should succeed");
        assert_eq!(proposal.prediction, vec![1.5, 2.0, 2.75, 4.0]);
    }

    #[test]
    fn secant_predictor_uses_seeded_tangent() {
        let tangent = seed_secant_tangent(&[1.0, 0.0, 3.0], &[0.5], Some(&[0]))
            .expect("initial tangent should compute")
            .expect("tangent should be nonzero");
        let proposal = secant_predict(&[1.0, 0.0, 3.0], &[0.25], Some(&tangent));
        assert!((proposal.prediction[0] - 1.25).abs() < 1.0e-12);
        assert!((proposal.prediction[1] - 0.0).abs() < 1.0e-12);
        assert!((proposal.prediction[2] - 3.0).abs() < 1.0e-12);
    }

    #[test]
    fn rejection_shrinks_and_clamps_step() {
        let step = reject_step(&[0.2, -0.01], 0.5, 0.02, 0.5);
        assert_eq!(step, vec![0.1, -0.02]);
    }
}
