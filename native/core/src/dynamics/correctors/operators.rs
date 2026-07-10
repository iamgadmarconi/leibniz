use crate::{dynamics::events::SectionHit, runtime::errors::LeibnizResult};

#[derive(Debug, Clone)]
pub(crate) struct DenseJacobian {
    pub rows: usize,
    pub cols: usize,
    pub values: Vec<f64>,
}

pub(crate) trait CorrectionOperator {
    fn initial_guess(&self) -> LeibnizResult<Vec<f64>>;
    fn residual(&self, params: &[f64]) -> LeibnizResult<Vec<f64>>;
    fn analytic_jacobian(&self, params: &[f64]) -> LeibnizResult<Option<DenseJacobian>> {
        let _ = params;
        Ok(None)
    }
    fn reconstruct_state(&self, params: &[f64]) -> LeibnizResult<Vec<f64>>;
    fn event_hit(&self, params: &[f64]) -> LeibnizResult<SectionHit>;
}
