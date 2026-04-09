use crate::{scenario::BodyId, trajectory::Trajectory, validation::Validated};

#[derive(Clone, Debug)]
pub struct GroundTrackRequest {
    pub scenario: Validated<crate::scenario::ScenarioSpec>,
    pub trajectory: Trajectory,
    pub reference_body: Option<BodyId>,
}
