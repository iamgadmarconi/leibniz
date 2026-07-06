use native_core::{
    adcs::{AocsSimulationRequest, AocsSimulationResponse},
    dynamics::{
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        rpo::{RpoSimulationRequest, RpoSimulationResponse},
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    mission::{
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
    simulation::{
        SimulatedObjectId, SimulatedSpacecraft, SimulationService, SimulationSpec,
        SpacecraftComponentSpec,
    },
};

#[derive(Clone, Copy)]
struct HarnessSpice;

impl SpiceBackend for HarnessSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok([
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ])
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime(
            "HarnessSpice does not provide ephemeris states",
        ))
    }
}

fn scenario(
    t_start_s: f64,
) -> LeibnizResult<native_core::runtime::validation::Validated<ScenarioSpec>> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(t_start_s),
        Some(BodyId::new("earth")?),
        vec![BodyId::new("earth")?],
        Vec::new(),
    )
}

fn lane_object(
    id: &str,
    t_start_s: f64,
    components: Vec<SpacecraftComponentSpec>,
) -> LeibnizResult<SimulatedSpacecraft> {
    let spacecraft = Spacecraft::new(PhysicalProperties::new(1.0, 0.0, 0.0, 0.0)?)?;
    let initial_state = SpacecraftState::translational(
        TimeTag::EphemerisTime(t_start_s),
        FrameSpec::physical("J2000"),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
    )?;
    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id)?,
        spacecraft,
        initial_state,
        components,
    )
}

fn options(
    t_start_s: f64,
    t_end_s: f64,
    integrator: native_core::dynamics::integrators::IntegratorConfig,
) -> LeibnizResult<PropagationOptions> {
    PropagationOptions::new(
        vec![t_start_s, t_end_s],
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
}

pub fn run_adcs_component(request: AocsSimulationRequest) -> LeibnizResult<AocsSimulationResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, request.integrator.clone())?;
    let object = lane_object(
        "adcs",
        t_start_s,
        vec![SpacecraftComponentSpec::adcs("adcs", request)?],
    )?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = SimulationService::run(spec, ctx)?;
    run.spacecraft_by_id("adcs")
        .and_then(|object| object.adcs())
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("ADCS component produced no output"))
}

pub fn run_rpo_component(request: RpoSimulationRequest) -> LeibnizResult<RpoSimulationResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = options(t_start_s, t_end_s, request.integrator.clone())?;
    let object = lane_object(
        "rpo",
        t_start_s,
        vec![SpacecraftComponentSpec::rpo("rpo", request)?],
    )?;
    let spec = SimulationSpec::new(scenario(t_start_s)?, vec![object], options)?;
    let spice = HarnessSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = SimulationService::run(spec, ctx)?;
    run.spacecraft_by_id("rpo")
        .and_then(|object| object.rpo())
        .cloned()
        .ok_or_else(|| LeibnizError::runtime("RPO component produced no output"))
}
