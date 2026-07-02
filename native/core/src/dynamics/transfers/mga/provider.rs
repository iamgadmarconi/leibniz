use std::sync::Arc;

use super::{
    custom_target::CustomTargetStateAdapter, ephemeris::BodyEphemerisTable,
    problem::MgaCustomTargetSpec,
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub trait MgaStateProvider: Send + Sync {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable>;
    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]>;
}

#[derive(Debug, Clone)]
pub struct TableStateProvider {
    pub bodies: Vec<BodyEphemerisTable>,
}

impl TableStateProvider {
    pub fn new(bodies: Vec<BodyEphemerisTable>) -> Self {
        Self { bodies }
    }
}

impl MgaStateProvider for TableStateProvider {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        self.bodies
            .get(idx)
            .ok_or_else(|| LeibnizError::validation(format!("body index {idx} is out of range")))
    }

    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]> {
        Ok(self.body(idx)?.state_at(et))
    }
}

pub type SharedStateProvider = Arc<dyn MgaStateProvider>;

/// Creates the appropriate MgaStateProvider based on whether a custom
/// target is specified. Called from MgaProblemDefinition::from_explicit_ephemeris.
///
/// The ephemeris-only path uses [`TableStateProvider`], which performs plain
/// body lookups; custom-target logic lives in `CustomTargetStateAdapter`.
pub(crate) fn create_state_provider(
    bodies: Vec<BodyEphemerisTable>,
    custom_target: Option<MgaCustomTargetSpec>,
) -> SharedStateProvider {
    match custom_target {
        Some(spec) => Arc::new(CustomTargetStateAdapter::new(bodies, spec)),
        None => Arc::new(TableStateProvider::new(bodies)),
    }
}
