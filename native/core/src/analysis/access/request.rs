use crate::{
    dynamics::trajectory::Trajectory,
    environment::frames::{Frame, FrameAxes, FrameOrigin},
    mission::scenario::{BodyRegistryKey, ScenarioOrigin, ScenarioSpec},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
};

#[derive(Debug, Clone)]
pub enum AccessEndpointSpec {
    Body(BodyRegistryKey),
    Trajectory(Trajectory),
    SurfacePoint {
        body: BodyRegistryKey,
        lat_deg: f64,
        lon_deg: f64,
        alt_km: f64,
    },
}

impl AccessEndpointSpec {
    /// Exact coordinate system returned by the provider this endpoint resolves
    /// to under `scenario`.
    pub fn output_frame(&self, scenario: &ScenarioSpec) -> LeibnizResult<Frame> {
        match self {
            Self::Body(_) => scenario_provider_frame(scenario),
            Self::Trajectory(trajectory) => Ok(super::provider::StateProvider::frame(trajectory)),
            Self::SurfacePoint { body, .. } => Ok(Frame::body_j2000(body)),
        }
    }
}

fn scenario_provider_frame(scenario: &ScenarioSpec) -> LeibnizResult<Frame> {
    let axes = match FrameAxes::from_spice_name(scenario.frame())? {
        axes @ FrameAxes::Inertial(_) => axes,
        axes => {
            return Err(LeibnizError::validation(format!(
                "scenario access body providers require inertial axes, got '{axes}'"
            )));
        }
    };
    let origin = match scenario.origin()? {
        ScenarioOrigin::CentralBody(body) => FrameOrigin::CentralBody(body),
        ScenarioOrigin::SystemBarycenter { primary, secondary } => {
            FrameOrigin::SystemBarycenter { primary, secondary }
        }
    };
    Ok(Frame::new(origin, axes))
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
