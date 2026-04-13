use crate::{
    dynamics::trajectory::Trajectory, mission::scenario::BodyId, runtime::validation::Validated,
};

#[derive(Debug, Clone)]
pub enum AccessEndpointSpec {
    Body(BodyId),
    Trajectory(Trajectory),
    SurfacePoint {
        body: BodyId,
        lat_deg: f64,
        lon_deg: f64,
        alt_km: f64,
    },
}

#[derive(Debug, Clone)]
pub struct ScenarioAccessRequest {
    pub scenario: Validated<crate::mission::scenario::ScenarioSpec>,
    pub observer: AccessEndpointSpec,
    pub target: AccessEndpointSpec,
    pub time_span: (f64, f64),
    pub sample_step_s: f64,
    pub config: super::AccessConfig,
}
