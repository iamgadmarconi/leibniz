//! The `assess-payload` operation (owned by the assess-config-transport
//! package): deserialize the envelope `spec` through the single frozen schema
//! in `dto/assess.rs`, run the embedded closed-loop AOCS component, fan out
//! to the core payload-assessment service, and shape the response via
//! `output/assess.rs`.
//!
//! Like the embedded ADCS component, NO backend-capability gap check is needed:
//! the truth orbit and target ephemeris are analytic, so the registry entry
//! declares `needs_spice: false`.
//!
//! # FROZEN op convention: the access epoch axis IS simulation time
//!
//! The embedded simulation is SPICE-free — telemetry `times_s` are absolute
//! simulation seconds (`t_start_s + k * control_dt_s`), and the truth orbit
//! is sampled at absolute simulation time. The assessment request therefore
//! sets `epoch0_et = 0.0` (the observer offset is zero), and every access
//! window epoch in the output is a simulation-relative second.

use native_core::{
    adcs::{AocsComponentRunRequest, AocsComponentRunResponse},
    analysis::{
        access::{AccessConfig, StateProvider},
        adcs::{
            AccessAssessmentSpec, FixedTargetProvider, PayloadAssessmentRequest,
            PayloadAssessmentService, ReferenceOrbitProvider,
        },
    },
    dynamics::{
        attitude::ReferenceOrbit,
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    mission::{
        attitude::AttitudeSubsystem,
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
    simulation::{
        AdcsComponentConfig, AdcsSpacecraftConfig, AdcsTruthConfig, SimulatedObjectId,
        SimulatedSpacecraft, SimulationKernel, SimulationSpec, SpacecraftComponentSpec,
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
/// axis — reconstructed from the lowered component-run request BEFORE the
/// request moves into the service.
///
/// - Attitude-only truth: the declared `rigid_body.reference_orbit` clone,
///   anchored at 0 — exact by construction (the truth samples that same
///   orbit at absolute simulation time).
/// - Coupled truth: `ReferenceOrbit::Kepler` from the coupled config's
///   `mu/r0/v0`, anchored at `t_start_s` — the coupled simulation seeds its
///   translational state with `r0/v0` AT `t_start`, so the flown truth at
///   simulation time `t` is `kepler(r0, v0, t - t_start)`. The Kepler
///   reconstruction is exact: RCS desaturation under coupled truth (the one
///   configuration that would perturb the orbit away from this arc) is
///   rejected with the access metric at the lowering gate (`dto/assess.rs`).
fn observer_orbit(lowered: &AssessLowered) -> Option<(ReferenceOrbit, f64)> {
    if let Some(orbit) = &lowered.simulate.rigid_body.reference_orbit {
        return Some((orbit.clone(), 0.0));
    }
    lowered.simulate.coupled.as_ref().map(|coupled| {
        (
            ReferenceOrbit::Kepler {
                mu_km3_s2: coupled.mu_km3_s2,
                r0_km: coupled.r0_km,
                v0_km_s: coupled.v0_km_s,
            },
            lowered.simulate.t_start_s,
        )
    })
}

fn spacecraft_from_adcs_request(request: &AocsComponentRunRequest) -> LeibnizResult<Spacecraft> {
    let actuators = request.rigid_body.actuators.as_ref();
    let mut attitude = AttitudeSubsystem::new(request.rigid_body.mass_properties.clone());
    if let Some(actuators) = actuators {
        attitude = attitude
            .with_reaction_wheels(actuators.reaction_wheels.clone())?
            .with_cmgs(actuators.cmgs.clone())?
            .with_magnetorquers(actuators.magnetorquers.clone())?;
    }
    attitude = attitude
        .with_gyros(request.sensors.gyros.clone())?
        .with_star_trackers(request.sensors.star_trackers.clone())?
        .with_magnetometers(request.sensors.magnetometers.clone())?
        .with_sun_sensors(request.sensors.sun_sensors.clone())?;
    if let Some(orbit_knowledge) = request.sensors.orbit.clone() {
        attitude = attitude.with_orbit_knowledge(orbit_knowledge)?;
    }

    let mass_kg = request
        .coupled
        .as_ref()
        .and_then(|coupled| coupled.mass0_kg)
        .unwrap_or(1.0);
    let mut spacecraft = Spacecraft::new(PhysicalProperties::new(mass_kg, 0.0, 0.0, 0.0)?)?
        .with_attitude(attitude)?;
    if let Some(propulsion) = actuators.and_then(|actuators| actuators.rcs.clone()) {
        spacecraft = spacecraft.with_propulsion(propulsion)?;
    }
    Ok(spacecraft)
}

fn initial_state_from_adcs_request(
    request: &AocsComponentRunRequest,
) -> LeibnizResult<SpacecraftState> {
    let translational_km = request
        .coupled
        .as_ref()
        .map(|coupled| (coupled.r0_km, coupled.v0_km_s));
    let mass_kg = request
        .coupled
        .as_ref()
        .and_then(|coupled| coupled.mass0_kg);
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(request.t_start_s),
        FrameSpec::physical("J2000"),
        request.rigid_body.layout,
        translational_km,
        mass_kg,
        request.q0_bi,
        request.omega0_b_rad_s,
        request.wheel_momenta0_nms.clone(),
        vec![0.0; request.rigid_body.layout.gimbal_count()],
    )
}

fn adcs_component_config_from_request(
    request: &AocsComponentRunRequest,
) -> LeibnizResult<AdcsComponentConfig> {
    let truth = if let Some(coupled) = &request.coupled {
        AdcsTruthConfig::Coupled {
            mu_km3_s2: coupled.mu_km3_s2,
        }
    } else {
        AdcsTruthConfig::AttitudeOnly {
            reference_orbit: request.rigid_body.reference_orbit.clone().ok_or_else(|| {
                native_core::runtime::errors::LeibnizError::validation(
                    "assess-payload ADCS adapter requires reference_orbit for attitude-only truth",
                )
            })?,
        }
    };
    Ok(AdcsSpacecraftConfig {
        truth,
        torques: request.rigid_body.torques.clone(),
        control_dt_s: request.control_dt_s,
        tick_count: request.tick_count,
        estimator: request.estimator.clone(),
        environment: request.environment.clone(),
        truth_magnetic_field: request
            .rigid_body
            .actuators
            .as_ref()
            .and_then(|actuators| actuators.magnetic_field),
        guidance: request.guidance.clone(),
        controller: request.controller.clone(),
        allocator: request.allocator.clone(),
        integrator: request.integrator,
        slew: request.slew.clone(),
        cmg_allocator: request.cmg_allocator.clone(),
        momentum_manager: request.momentum_manager.clone(),
        seed: request.seed,
    }
    .into())
}

fn run_embedded_adcs_component(
    request: AocsComponentRunRequest,
    ctx: Context<'_>,
) -> LeibnizResult<AocsComponentRunResponse> {
    let t_start_s = request.t_start_s;
    let t_end_s = request.t_start_s + request.tick_count as f64 * request.control_dt_s;
    let options = PropagationOptions::new(
        vec![t_start_s, t_end_s],
        request.integrator,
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
    let spacecraft = spacecraft_from_adcs_request(&request)?;
    let initial_state = initial_state_from_adcs_request(&request)?;
    let component_config = adcs_component_config_from_request(&request)?;
    let object = SimulatedSpacecraft::new(
        SimulatedObjectId::new("assessed-spacecraft")?,
        spacecraft,
        initial_state,
        vec![SpacecraftComponentSpec::adcs("adcs", component_config)?],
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
/// schema, run the embedded simulation (which re-validates the request
/// internally), and assess the payload metrics.
pub fn run(spec: Value, ctx: Context<'_>, _backend: Backend) -> Result<OperationOutput, CliError> {
    let dto = assess_dto_from_value(spec)?;
    let lowered = assess_lowered_from_dto(dto)?;

    // Capture the pieces of the simulate request the assessment needs before
    // the request moves into the service.
    let t_start_s = lowered.simulate.t_start_s;
    let control_dt_s = lowered.simulate.control_dt_s;
    let tick_count = lowered.simulate.tick_count;
    let truth_orbit = observer_orbit(&lowered);

    let AssessLowered {
        simulate,
        payload,
        pointing,
        agility,
        budgets,
        access,
    } = lowered;

    let response = run_embedded_adcs_component(simulate, ctx)
        .map_err(|e| CliError::from(e).at("/spec/simulate"))?;

    let access = match access {
        Some(access) => {
            let access_path = "/spec/metrics/access";
            let (orbit, orbit_epoch0_s) = truth_orbit.ok_or_else(|| {
                // Unreachable after the simulate request validated (coupled
                // xor reference-orbit is enforced there); kept as a guard.
                CliError::validation(
                    "the access metric needs a truth orbit, but the simulate \
                     spec declares neither a reference orbit nor a coupled \
                     truth config",
                )
                .at(access_path)
            })?;
            // FROZEN op convention: the access epoch axis is simulation time
            // in seconds (see the module docs) — `orbit_epoch0_s` anchors
            // the reconstructed orbit's internal clock on that axis (0 for
            // a declared reference orbit, t_start_s for a coupled truth).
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
            let time_span_et = match access.time_span_s {
                Some([start_s, end_s]) => (start_s, end_s),
                None => (t_start_s, t_start_s + tick_count as f64 * control_dt_s),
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
/// coupled-truth RCS desaturation), plus the core `AocsComponentRunRequest`
/// validation gate, result discarded.
pub fn validate(spec: Value) -> Result<(), CliError> {
    let dto = assess_dto_from_value(spec)?;
    let lowered = assess_lowered_from_dto(dto)?;
    lowered
        .simulate
        .validate()
        .map(|_| ())
        .map_err(|e| CliError::from(e).at("/spec/simulate"))
}

/// Canonical example envelope for `assess-payload`: the canonical
/// ADCS component spec embedded under `simulate` (single source), a
/// circular-FOV camera payload with an accuracy+stability pointing
/// requirement, and the pointing/budgets/achieved-access metrics selected.
pub fn example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "assess-payload",
        "spec": {
            "simulate": crate::operations::adcs::example(),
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
        // Break the embedded simulate spec structurally but past serde: an
        // empty guidance timeline fails the core lowering.
        spec["simulate"]["run"]["tick_count"] = json!(0);
        let err = validate(spec).expect_err("tick_count 0 must be rejected");
        let path = err.path.as_deref().unwrap_or_default();
        assert!(
            path.starts_with("/spec/simulate"),
            "embedded simulate errors must be rebased under /spec/simulate, got {path:?}",
        );
    }
}
