use crate::{
    analysis::coverage::{CoverageGridSpec, ValidatedSensorSpec},
    dynamics::trajectory::Trajectory,
    mission::scenario::BodyRegistryKey,
    runtime::validation::Validated,
};

#[derive(Clone, Debug)]
pub struct GroundTrackRequest {
    pub scenario: Validated<crate::mission::scenario::ScenarioSpec>,
    pub trajectory: Trajectory,
    pub reference_body: Option<BodyRegistryKey>,
}

#[derive(Clone, Debug)]
pub struct CoverageGridRequest {
    pub scenario: Validated<crate::mission::scenario::ScenarioSpec>,
    pub trajectory: Trajectory,
    pub sensor: ValidatedSensorSpec,
    pub reference_body: Option<BodyRegistryKey>,
    pub grid: CoverageGridSpec,
    pub time_span: Option<(f64, f64)>,
    pub sample_step_s: f64,
}
