use std::sync::Arc;

use super::{ephemeris::BodyEphemerisTable, problem::MgaCustomTargetSpec};
use crate::{
    runtime::errors::{LeibnizError, LeibnizResult},
    dynamics::transfers::kepler::propagate_keplerian_elements,
};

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

#[derive(Debug, Clone)]
pub(crate) struct ExactStateProvider {
    bodies: Vec<BodyEphemerisTable>,
    custom_target: Option<CustomTargetState>,
}

#[derive(Debug, Clone)]
struct CustomTargetState {
    spec: MgaCustomTargetSpec,
    body_index: usize,
}

impl CustomTargetState {
    fn state_at(&self, et: f64) -> [f64; 6] {
        const AU_KM: f64 = 149_597_870.66;
        const MU_SUN: f64 = 1.327_124_28e11;
        const DEG2RAD: f64 = std::f64::consts::PI / 180.0;

        let a_km = self.spec.keplerian[0] * AU_KM;
        let e = self.spec.keplerian[1];
        let i = self.spec.keplerian[2] * DEG2RAD;
        let raan = self.spec.keplerian[3] * DEG2RAD;
        let aop = self.spec.keplerian[4] * DEG2RAD;
        let mean_anomaly_0 = self.spec.keplerian[5] * DEG2RAD;
        let dt = et - self.spec.epoch;

        let (r, v) =
            propagate_keplerian_elements(a_km, e, i, raan, aop, mean_anomaly_0, dt, MU_SUN);
        [r[0], r[1], r[2], v[0], v[1], v[2]]
    }
}

impl ExactStateProvider {
    pub(crate) fn new(
        mut bodies: Vec<BodyEphemerisTable>,
        custom_target: Option<MgaCustomTargetSpec>,
    ) -> Self {
        let custom_target = custom_target.map(|spec| {
            let body_index = bodies.len();
            bodies.push(BodyEphemerisTable {
                body_id: spec.body_id.clone(),
                mu: spec.mu,
                radius_km: spec.radius_km,
                soi_radius_km: 0.0,
                min_flyby_altitude_km: spec.min_flyby_altitude_km,
                times: Vec::new(),
                positions: Vec::new(),
                velocities: Vec::new(),
            });
            CustomTargetState { spec, body_index }
        });
        Self {
            bodies,
            custom_target,
        }
    }
}

impl MgaStateProvider for ExactStateProvider {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        self.bodies
            .get(idx)
            .ok_or_else(|| LeibnizError::validation(format!("body index {idx} is out of range")))
    }

    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]> {
        if let Some(custom_target) = &self.custom_target
            && idx == custom_target.body_index
        {
            return Ok(custom_target.state_at(et));
        }
        Ok(self.body(idx)?.state_at(et))
    }
}
