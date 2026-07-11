//! The `assess-payload` operation (owned by the assess-config-transport
//! package): deserialize the envelope `spec` through the single frozen schema
//! in `dto/assess.rs`, run the embedded closed-loop AOCS component on its lane
//! dynamics, fan out to the core payload-assessment service, and shape the
//! response via `output/assess.rs`.
//!
//! Like the embedded ADCS component, NO backend-capability gap check is needed:
//! the observer comes from the embedded simulation run and the target is
//! analytic, so the registry entry declares
//! `backend_requirement: analytic_or_full`.
//!
//! # FROZEN op convention: the access epoch axis IS simulation time
//!
//! The embedded simulation is SPICE-free — telemetry `times_s` are RELATIVE
//! simulation seconds (`k * control_dt_s` from the run start: the embedded
//! scenario anchors its epoch at `t_start_s`, and the kernel's frozen input
//! time-axis normalization — `dynamics/propagation/time_axis.rs` — rebases
//! the run onto the epoch-relative axis). The truth orbit is sampled on the
//! same relative axis. The assessment request therefore sets
//! `epoch0_et = 0.0` (the observer offset is zero), and every access window
//! epoch in the output is a simulation-relative second.

use native_core::{
    analysis::{
        access::{AccessConfig, StateProvider},
        adcs::{
            AccessAssessmentSpec, FixedTargetProvider, PayloadAssessmentRequest,
            PayloadAssessmentService, ReferenceOrbitProvider,
        },
    },
    dynamics::{
        attitude::ReferenceOrbit,
        integrators::IntegratorConfig,
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    mission::{
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{context::Context, errors::LeibnizResult},
    simulation::{
        AdcsComponentConfig, AdcsSpacecraftConfig, LaneDynamicsSpec, SimulatedObjectId,
        SimulatedSpacecraft, Simulation, SimulationRun, SimulationSpec, SpacecraftComponentSpec,
    },
};
use serde_json::{Value, json};

use crate::{
    dto::assess::{AccessTargetDto, AssessLowered, assess_dto_from_value, assess_lowered_from_dto},
    error::CliError,
    output::assess::build_assess_output,
    registry::{Backend, OperationOutput, OutputProjection},
};

const ASSESSED_SPACECRAFT_ID: &str = "assessed-spacecraft";
const ADCS_COMPONENT_ID: &str = "adcs";

/// Build the single-spacecraft simulated object for the embedded assessment
/// run: the assessed spacecraft, its rigid-body initial state, the single ADCS
/// FSW component, and the lane dynamics supplying truth.
fn build_assessed_object(
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    lane_dynamics: LaneDynamicsSpec,
    adcs: AdcsSpacecraftConfig,
) -> LeibnizResult<SimulatedSpacecraft> {
    SimulatedSpacecraft::new(
        SimulatedObjectId::new(ASSESSED_SPACECRAFT_ID)?,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs(
            ADCS_COMPONENT_ID,
            AdcsComponentConfig::from_spacecraft(adcs),
        )?],
        lane_dynamics,
    )
}

/// Run the embedded closed-loop ADCS simulation. `integrator` is the
/// truth-segment integrator lowered from `/spec/simulate/integrator` (K5: the
/// truth integrator is a lane/simulation property, not an FSW run control —
/// omitted specs get the frozen DOP853 default from `dto/assess.rs`).
///
/// The embedded scenario anchors its epoch at `t_start_s`, but the kernel
/// clock and ADCS guidance timeline both ride the epoch-RELATIVE axis
/// (guidance starts are authored as `0`, `100`, …). Feed a relative
/// `t_eval = [0, span]` so the FROZEN input time-axis normalization is a
/// no-op and relative guidance starts stay on the clock — an absolute
/// `[t_start, t_end]` grid would still leave relative guidance intact after
/// the selective rebase, but the relative form is the op's native axis.
fn run_embedded_adcs_component(
    object: SimulatedSpacecraft,
    t_start_s: f64,
    t_end_s: f64,
    integrator: IntegratorConfig,
    ctx: Context<'_>,
) -> LeibnizResult<SimulationRun> {
    let span_s = t_end_s - t_start_s;
    let options = PropagationOptions::new(
        vec![0.0, span_s],
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )?;
    let scenario = ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(t_start_s),
        Some(BodyRegistryKey::new("earth")?),
        vec![BodyRegistryKey::new("earth")?],
        Vec::new(),
    )?;
    let spec = SimulationSpec::new(scenario, vec![object], options)?;
    Simulation::run(spec, ctx, None)
}

/// Run an `assess-payload` operation: lower the spec through the frozen
/// schema, run the embedded simulation (which re-validates the config
/// internally), and assess the payload metrics from that run's canonical
/// trajectory and telemetry.
pub fn run(spec: Value, ctx: Context<'_>, _backend: Backend) -> Result<OperationOutput, CliError> {
    run_with_projection(spec, ctx, _backend, OutputProjection::CanonicalJson)
}

/// Run an assessment while constructing only the selected transport output.
pub(crate) fn run_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto = assess_dto_from_value(spec)?;
    let lowered = assess_lowered_from_dto(dto)?;

    // Capture the run clock before the lowered pieces move into the embedded
    // run.
    let t_start_s = lowered.t_start_s;
    let control_dt_s = lowered.adcs.control_dt_s;
    let tick_count = lowered.adcs.tick_count;
    let t_end_s = t_start_s + tick_count as f64 * control_dt_s;
    let AssessLowered {
        spacecraft,
        initial_state,
        lane_dynamics,
        t_start_s: _,
        integrator,
        adcs,
        payload,
        pointing,
        agility,
        budgets,
        access,
    } = lowered;

    let object = build_assessed_object(spacecraft, initial_state, lane_dynamics, adcs)
        .map_err(|e| CliError::from(e).at("/spec/simulate"))?;
    let simulation_run =
        run_embedded_adcs_component(object, t_start_s, t_end_s, integrator, ctx.clone())
            .map_err(|e| CliError::from(e).at("/spec/simulate"))?;
    let telemetry = simulation_run
        .spacecraft_by_id(ASSESSED_SPACECRAFT_ID)
        .and_then(|object| object.adcs_component(ADCS_COMPONENT_ID))
        .map(|response| response.telemetry.clone())
        .ok_or_else(|| {
            CliError::from(native_core::runtime::errors::LeibnizError::runtime(
                "assess-payload embedded ADCS component produced no ADCS output",
            ))
            .at("/spec/simulate")
        })?;

    let access = match access {
        Some(access) => {
            let access_path = "/spec/metrics/access";
            // FROZEN op convention: the access epoch axis is RELATIVE
            // simulation time in seconds (see the module docs). The run
            // adapter preserves the canonical flown trajectory and frame,
            // changing only the analysis-axis epoch from the scenario anchor
            // to zero. Attitude-only lanes resolve their run-retained
            // reference-orbit truth through that same adapter.
            let observer = simulation_run
                .trajectory_analysis()
                .state_provider_with_epoch(ASSESSED_SPACECRAFT_ID, 0.0)
                .map_err(|e| CliError::from(e).at("/spec/simulate"))?;
            let access_frame = observer.frame();
            let target: Box<dyn StateProvider> = match access.target {
                AccessTargetDto::Kepler {
                    mu_km3_s2,
                    r0_km,
                    v0_km_s,
                } => Box::new(
                    ReferenceOrbitProvider::new(
                        ReferenceOrbit::Kepler {
                            mu_km3_s2,
                            r0_km,
                            v0_km_s,
                        },
                        0.0,
                        access_frame.clone(),
                    )
                    .map_err(|e| CliError::from(e).at(access_path))?,
                ),
                AccessTargetDto::Fixed { state } => Box::new(
                    FixedTargetProvider::new(state, access_frame.clone())
                        .map_err(|e| CliError::from(e).at(access_path))?,
                ),
            };
            // Default span: the full run on the RELATIVE simulation axis
            // (telemetry times run `0 ..= tick_count * dt`).
            let time_span_et = match access.time_span_s {
                Some([start_s, end_s]) => (start_s, end_s),
                None => (0.0, tick_count as f64 * control_dt_s),
            };
            let mut config = AccessConfig::default();
            if let Some(brent_tol_s) = access.brent_tol_s {
                config.brent_tol_s = brent_tol_s;
            }
            config
                .validate()
                .map_err(|error| CliError::from(error).at(access_path))?;
            Some(AccessAssessmentSpec {
                observer,
                target,
                time_span_et,
                sample_step_s: access.sample_step_s,
                config,
            })
        }
        None => None,
    };

    let request = PayloadAssessmentRequest {
        telemetry,
        payload,
        epoch0_et: 0.0,
        pointing,
        agility,
        budgets,
        access,
    };
    let report = PayloadAssessmentService::assess(request, &ctx)
        .map_err(|e| CliError::from(e).at("/spec/metrics"))?;
    build_assess_output(report, projection)
}

/// Validate an `assess-payload` spec without running the service: the
/// identical deserialize+lower chain (which enforces the metric
/// prerequisites — pointing requires a boresight; access requires boresight
/// plus FOV and the statically checkable access preconditions), plus the core
/// ADCS/lane-dynamics validation gate (via building the simulated object),
/// result discarded. The observer trajectory is an execution result, so its
/// dynamic invariants remain owned by [`run`].
pub fn validate(spec: Value) -> Result<(), CliError> {
    let dto = assess_dto_from_value(spec)?;
    let lowered = assess_lowered_from_dto(dto)?;

    let AssessLowered {
        spacecraft,
        initial_state,
        lane_dynamics,
        adcs,
        ..
    } = lowered;
    build_assessed_object(spacecraft, initial_state, lane_dynamics, adcs)
        .map(|_| ())
        .map_err(|e| CliError::from(e).at("/spec/simulate"))
}

/// Canonical example envelope for `assess-payload`: an attitude-only ADCS lane
/// (a Kepler reference-orbit `dynamics` block under gravity-gradient torque)
/// with the canonical FSW-only ADCS component embedded under `simulate.adcs`, a
/// circular-FOV camera payload with an accuracy+stability pointing requirement,
/// and the pointing/budgets/achieved-access metrics selected.
pub fn example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "assess-payload",
        "spec": {
            "simulate": {
                "spacecraft": crate::operations::adcs::example_spacecraft(),
                "initial_state": crate::operations::adcs::example_initial_state(),
                "dynamics": crate::operations::adcs::example_dynamics(),
                "t_start_s": 0.0,
                "adcs": crate::operations::adcs::example()
            },
            "payload": {
                "name": "camera",
                "boresight_b": [1.0, 0.0, 0.0],
                "fov": { "type": "circular", "half_angle_rad": 0.35 },
                "pointing": {
                    "accuracy_rad": 0.05,
                    "stability": {
                        "window_s": 20.0,
                        "max_rate_rms_rad_s": 0.05
                    }
                }
            },
            "metrics": {
                "pointing": {},
                "budgets": {},
                "access": {
                    "target": {
                        "type": "kepler",
                        "mu_km3_s2": 398600.4418,
                        "r0_km": [6800.0, 0.0, 0.0],
                        "v0_km_s": [0.0, 7.656220477, 0.0]
                    },
                    "sample_step_s": 30.0
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn example_spec() -> Value {
        example()["spec"].clone()
    }

    #[test]
    fn validate_accepts_the_example_spec() {
        validate(example_spec()).expect("the canonical example spec validates");
    }

    #[test]
    fn validate_rejects_unknown_fields() {
        let mut spec = example_spec();
        spec["not_a_field"] = json!(1);
        validate(spec).expect_err("deny_unknown_fields must reject unknown keys");
    }

    #[test]
    fn simulate_subtree_errors_are_rebased_under_spec_simulate() {
        let mut spec = example_spec();
        // Break the embedded simulate spec structurally but past serde: a zero
        // tick_count fails the core lowering/validation.
        spec["simulate"]["adcs"]["run"]["tick_count"] = json!(0);
        let err = validate(spec).expect_err("tick_count 0 must be rejected");
        let path = err.path.as_deref().unwrap_or_default();
        assert!(
            path.starts_with("/spec/simulate"),
            "embedded simulate errors must be rebased under /spec/simulate, got {path:?}",
        );
    }
}
