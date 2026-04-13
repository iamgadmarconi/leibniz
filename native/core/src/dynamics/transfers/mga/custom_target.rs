/// Adapter for MGA sequences that include a custom propagated target.
///
/// Holds both standard body ephemeris tables (for non-custom legs)
/// AND the custom target state (for the custom-target leg). This is
/// necessary because a single MGA sequence may mix standard gravity-
/// assist legs with a custom-target arrival.
use super::{
    ephemeris::BodyEphemerisTable, problem::MgaCustomTargetSpec, provider::MgaStateProvider,
};
use crate::{
    dynamics::transfers::kepler::{MeanOrbitalElements, propagate_mean_orbital_elements},
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone)]
pub(crate) struct CustomTargetStateAdapter {
    bodies: Vec<BodyEphemerisTable>,
    custom: CustomTargetState,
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
        let elements = MeanOrbitalElements::new(a_km, e, i, raan, aop, mean_anomaly_0);

        let (r, v) = propagate_mean_orbital_elements(elements, dt, MU_SUN);
        [r[0], r[1], r[2], v[0], v[1], v[2]]
    }
}

impl CustomTargetStateAdapter {
    pub(crate) fn new(mut bodies: Vec<BodyEphemerisTable>, spec: MgaCustomTargetSpec) -> Self {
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
        Self {
            bodies,
            custom: CustomTargetState { spec, body_index },
        }
    }
}

impl MgaStateProvider for CustomTargetStateAdapter {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        self.bodies
            .get(idx)
            .ok_or_else(|| LeibnizError::validation(format!("body index {idx} is out of range")))
    }

    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]> {
        if idx == self.custom.body_index {
            return Ok(self.custom.state_at(et));
        }
        Ok(self.body(idx)?.state_at(et))
    }
}
