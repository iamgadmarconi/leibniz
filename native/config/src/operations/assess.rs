//! The `assess-payload` operation (owned by the assess-config-transport
//! package): deserialize the envelope `spec` through the single frozen schema
//! in `dto/assess.rs`, run the embedded closed-loop AOCS component on its lane
//! dynamics, fan out to the core payload-assessment service, and shape the
//! response via `output/assess.rs`.
//!
//! Like the embedded ADCS component, NO backend-capability gap check is needed:
//! the truth orbit and target ephemeris are analytic, so the registry entry
//! declares `needs_spice: false`.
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
    adcs::AocsComponentRunResponse,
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
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{context::Context, errors::LeibnizResult},
    simulation::{
        AdcsComponentConfig, AdcsSpacecraftConfig, LaneDynamicsModel, LaneDynamicsSpec,
        SimulatedObjectId, SimulatedSpacecraft, SimulationKernel, SimulationSpec,
        SpacecraftComponentSpec,
    },
};
use serde_json::{Value, json};

use crate::{
    dto::assess::{AccessTargetDto, AssessLowered, assess_dto_from_value, assess_lowered_from_dto},
    error::CliError,
    output::assess::build_assess_output,
    registry::{Backend, OperationOutput},
};

/// Truth orbit the observer provider samples — `(orbit, epoch0_s)` where
/// `epoch0_s` anchors the orbit's internal clock on the simulation-seconds
/// axis — re-derived from the lane dynamics model BEFORE the lowered pieces
/// move into the embedded run.
///
/// - Reference-orbit model: the declared orbit clone, anchored at 0 — exact by
///   construction (the truth samples that same analytic orbit at absolute
///   simulation time).
/// - Two-body model: `ReferenceOrbit::Kepler` from the model `mu` and the
///   coupled initial `r0/v0`, anchored at 0 — the coupled simulation seeds
///   its translational state with `r0/v0` AT the run start, and the kernel's
///   epoch-relative clock puts that start at telemetry time 0, so the flown
///   truth at telemetry time `t` is `kepler(r0, v0, t)`. The Kepler
///   reconstruction is exact: RCS desaturation under a two-body lane (the one
///   configuration that would perturb the orbit away from this arc) is rejected
///   with the access metric at the lowering gate (`dto/assess.rs`).
/// - Scenario model: no analytic orbit (`None`); the access metric rejects a
///   scenario-model lane at validate time.
fn observer_orbit(lowered: &AssessLowered) -> LeibnizResult<Option<(ReferenceOrbit, f64)>> {
    match &lowered.lane_dynamics.model {
        LaneDynamicsModel::ReferenceOrbit { orbit } => Ok(Some((orbit.clone(), 0.0))),
        LaneDynamicsModel::TwoBody { mu_km3_s2 } => {
            let (r0_km, v0_km_s) = lowered.initial_state.translational_components()?;
            Ok(Some((
                ReferenceOrbit::Kepler {
                    mu_km3_s2: *mu_km3_s2,
                    r0_km,
                    v0_km_s,
                },
                0.0,
            )))
        }
        LaneDynamicsModel::Scenario => Ok(None),
    }
}

/// Build the single-spacecraft simulated object for the embedded assessment
/// run: the assessed spacecraft, its rigid-body initial state, the single ADCS
/// FSW component, and the lane dynamics supplying truth.
fn build_assessed_object(
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    lane_dynamics: LaneDynamicsSpec,
    adcs: AdcsSpacecraftConfig,
) -> LeibnizResult<SimulatedSpacecraft> {
    let object = SimulatedSpacecraft::new(
        SimulatedObjectId::new("assessed-spacecraft")?,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs(
            "adcs",
            AdcsComponentConfig::from_spacecraft(adcs),
        )?],
    )?;
    object.with_dynamics(lane_dynamics)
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
) -> LeibnizResult<AocsComponentRunResponse> {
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
        Some(BodyId::new("earth")?),
        vec![BodyId::new("earth")?],
        Vec::new(),
    )?;
    let spec = SimulationSpec::new(scenario, vec![object], options)?;
    let run = SimulationKernel::run(spec, ctx, None)?;
    run.spacecraft_by_id("assessed-spacecraft")
        .and_then(|object| object.component_payload::<AocsComponentRunResponse>("adcs"))
        .cloned()
        .ok_or_else(|| {
            native_core::runtime::errors::LeibnizError::runtime(
                "assess-payload embedded ADCS component produced no ADCS output",
            )
        })
}

/// Run an `assess-payload` operation: lower the spec through the frozen
/// schema, run the embedded simulation (which re-validates the config
/// internally), and assess the payload metrics.
pub fn run(spec: Value, ctx: Context<'_>, _backend: Backend) -> Result<OperationOutput, CliError> {
    let dto = assess_dto_from_value(spec)?;
    let lowered = assess_lowered_from_dto(dto)?;

    // Capture the run clock and re-derive the observer orbit before the lowered
    // pieces move into the embedded run.
    let t_start_s = lowered.t_start_s;
    let control_dt_s = lowered.adcs.control_dt_s;
    let tick_count = lowered.adcs.tick_count;
    let t_end_s = t_start_s + tick_count as f64 * control_dt_s;
    let truth_orbit =
        observer_orbit(&lowered).map_err(|e| CliError::from(e).at("/spec/simulate"))?;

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
    let response = run_embedded_adcs_component(object, t_start_s, t_end_s, integrator, ctx)
        .map_err(|e| CliError::from(e).at("/spec/simulate"))?;

    let access = match access {
        Some(access) => {
            let access_path = "/spec/metrics/access";
            let (orbit, orbit_epoch0_s) = truth_orbit.ok_or_else(|| {
                CliError::validation(
                    "the access metric needs an analytic observer orbit, but the lane \
                     dynamics model is scenario-derived (assess stays analytic — use a \
                     reference_orbit or two_body lane dynamics model)",
                )
                .at(access_path)
            })?;
            // FROZEN op convention: the access epoch axis is RELATIVE
            // simulation time in seconds (see the module docs) —
            // `orbit_epoch0_s` anchors the reconstructed orbit's internal
            // clock on that axis (0 for both lane models: the kernel's
            // epoch-relative clock puts the run start at 0).
            let observer = ReferenceOrbitProvider::new(orbit, orbit_epoch0_s)
                .map_err(|e| CliError::from(e).at("/spec/simulate"))?;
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
                    )
                    .map_err(|e| CliError::from(e).at(access_path))?,
                ),
                AccessTargetDto::Fixed { state } => Box::new(
                    FixedTargetProvider::new(state)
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
            Some(AccessAssessmentSpec {
                observer: Box::new(observer),
                target,
                time_span_et,
                sample_step_s: access.sample_step_s,
                config,
            })
        }
        None => None,
    };

    let request = PayloadAssessmentRequest {
        telemetry: response.telemetry,
        payload,
        epoch0_et: 0.0,
        pointing,
        agility,
        budgets,
        access,
    };
    let report = PayloadAssessmentService::assess(request, &ctx)
        .map_err(|e| CliError::from(e).at("/spec/metrics"))?;
    build_assess_output(report)
}

/// Validate an `assess-payload` spec without running the service: the
/// identical deserialize+lower chain (which enforces the metric
/// prerequisites — pointing requires a boresight; access requires boresight
/// plus FOV, the statically checkable access preconditions, and no
/// two-body-lane RCS desaturation), the analytic-observer requirement for the
/// access metric, plus the core ADCS/lane-dynamics validation gate (via
/// building the simulated object), result discarded.
pub fn validate(spec: Value) -> Result<(), CliError> {
    let dto = assess_dto_from_value(spec)?;
    let lowered = assess_lowered_from_dto(dto)?;

    // The access metric needs an analytic observer orbit; a scenario-model lane
    // cannot supply one (assess stays analytic). Reject at validate time.
    if lowered.access.is_some()
        && observer_orbit(&lowered)
            .map_err(|e| CliError::from(e).at("/spec/simulate"))?
            .is_none()
    {
        return Err(CliError::validation(
            "the access metric needs an analytic observer orbit, but the lane dynamics \
             model is scenario-derived (assess stays analytic — use a reference_orbit or \
             two_body lane dynamics model)",
        )
        .at("/spec/metrics/access"));
    }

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
