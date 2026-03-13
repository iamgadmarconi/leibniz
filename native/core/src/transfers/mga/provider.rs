use std::sync::Arc;

use crate::errors::{LeibnizError, LeibnizResult};

use super::ephemeris::BodyEphemerisTable;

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
