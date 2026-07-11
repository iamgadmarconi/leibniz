use leibniz_config::{
    dto::analysis::{AccessDto, AnalysisPropagationDto},
    registry,
    translate::analysis_simulation_into_core,
};
use native_core::{
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
    simulation::Simulation,
};

struct NoSpice;

impl SpiceBackend for NoSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Err(LeibnizError::runtime("unexpected kernel load"))
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Err(LeibnizError::runtime("unexpected frame lookup"))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Err(LeibnizError::runtime("unexpected frame transform"))
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Err(LeibnizError::runtime("unexpected state transform"))
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime("unexpected ephemeris lookup"))
    }
}

fn example_analysis_payload() -> AnalysisPropagationDto {
    let envelope = registry::example("access").expect("access example should exist");
    let access: AccessDto = serde_json::from_value(envelope["spec"].clone())
        .expect("access example should deserialize");
    access.propagation
}

#[test]
fn analysis_and_comms_execute_through_simulation_run() {
    let lowered = analysis_simulation_into_core(example_analysis_payload(), "/spec/propagation")
        .expect("analysis payload should lower to a simulation");
    let (spec, _scenario, object_id) = lowered.into_parts();
    let spice = NoSpice;
    let bodies = BodyRegistry::default_solar_system();

    let run = Simulation::run(spec, Context::new(&spice, &bodies), None)
        .expect("two-body analysis simulation should run without SPICE");
    let lane = run
        .spacecraft_by_id(object_id.as_str())
        .expect("canonical analysis lane should exist");
    let trajectory = run
        .trajectory_analysis()
        .trajectory(object_id.as_str())
        .expect("trajectory adapter should resolve valid lane truth");
    let valid_until_s = lane
        .valid_until_s()
        .expect("successful simulation lane should be sealed");

    assert!(
        trajectory
            .times()
            .iter()
            .all(|time_s| *time_s <= valid_until_s),
        "analysis adapter must not expose samples after lane validity"
    );
}

#[test]
fn production_source_has_no_direct_propagation_service_calls() {
    let forbidden = ["Propagation", "Service::", "propagate"].concat();
    for (path, source) in [
        (
            "operations/analysis.rs",
            include_str!("../src/operations/analysis.rs"),
        ),
        (
            "operations/comms.rs",
            include_str!("../src/operations/comms.rs"),
        ),
        (
            "operations/comms/contacts.rs",
            include_str!("../src/operations/comms/contacts.rs"),
        ),
        (
            "operations/comms/link_budget.rs",
            include_str!("../src/operations/comms/link_budget.rs"),
        ),
        (
            "operations/comms/schedule.rs",
            include_str!("../src/operations/comms/schedule.rs"),
        ),
    ] {
        assert!(
            !source.contains(&forbidden),
            "{path} bypasses Simulation::run through the scalar propagation service"
        );
    }
}
