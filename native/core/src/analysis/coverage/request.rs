use crate::{
    analysis::coverage::{CoverageGridSpec, SensorSpec},
    dynamics::trajectory::Trajectory,
    mission::scenario::BodyId,
    runtime::validation::Validated,
};

#[derive(Clone, Debug)]
pub struct GroundTrackRequest {
    pub scenario: Validated<crate::mission::scenario::ScenarioSpec>,
    pub trajectory: Trajectory,
    pub reference_body: Option<BodyId>,
}

#[derive(Clone, Debug)]
pub struct CoverageGridRequest {
    pub scenario: Validated<crate::mission::scenario::ScenarioSpec>,
    pub trajectory: Trajectory,
    pub sensor: SensorSpec,
    pub reference_body: Option<BodyId>,
    pub grid: CoverageGridSpec,
    pub time_span: Option<(f64, f64)>,
    pub sample_step_s: f64,
}
