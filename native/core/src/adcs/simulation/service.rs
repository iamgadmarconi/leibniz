//! AOCS closed-loop simulation service (M4): mirrors the propagation
//! service's validated-request + prepare/run split
//! (`dynamics/propagation/service.rs`), wrapped in
//! `run_observed("adcs.simulate", ...)`.

use std::sync::Arc;

use super::{
    request::{AocsSimulationRequest, EstimatorConfig},
    telemetry::AocsTelemetryRecorder,
};
use crate::{
    adcs::{
        allocation::WheelPseudoinverseAllocator,
        control::ControllerRegistry,
        estimation::{AttitudeEstimator, AttitudeTruth, PerfectNav},
        guidance::ModeManager,
        pipeline::FswPipeline,
        sensors::AttitudeSensor,
    },
    analysis::adcs::AdcsTelemetryView,
    dynamics::{
        attitude::{
            commands::{ActuatorCommandSource, ActuatorCommands},
            composition::build_attitude_only_rigid_body,
            reference_orbit::ReferenceOrbit,
            rigid_body::RigidBodyDynamics,
            state,
        },
        integrators::IntegratorConfig,
        maneuvers::segment::propagate_segment,
        propagation::EventOptions,
    },
    math::numerics::quaternion::quat_normalize,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        rigid_body_layout::RigidBodyLayout,
        validation::{Validatable, Validated},
    },
};

/// Closed-loop simulation response.
#[derive(Debug, Clone)]
pub struct AocsSimulationResponse {
    /// Recorded telemetry (frozen SoA contract, `analysis/adcs` — the
    /// frozen FSW-analysis seam).
    pub telemetry: AdcsTelemetryView,
    /// Final truth state in the canonical flat layout order.
    pub final_state_flat: Vec<f64>,
    /// Final simulation time, seconds.
    pub t_final_s: f64,
    /// Master determinism seed the run used.
    pub seed: u64,
}

/// Constant per-segment command source: one command set for ALL `t`, no
/// discontinuities.
///
/// A constant source per segment IS the exact ZOH. The M3 endpoint-leakage
/// hazard (see the `ZohCommandSchedule` module docs in
/// `dynamics/attitude/commands.rs`: a raw right-continuous lookup hands the
/// NEXT command to integrator stages evaluated exactly at a segment's
/// closed right endpoint) cannot occur here, because the source never
/// changes inside a segment — the service swaps it only BETWEEN segments
/// via `RigidBodyDynamics::set_command_source`.
struct HeldCommands(ActuatorCommands);

impl ActuatorCommandSource for HeldCommands {
    fn commands_at(&self, _t: f64) -> Option<&ActuatorCommands> {
        Some(&self.0)
    }

    fn discontinuity_times(&self) -> &[f64] {
        &[]
    }
}

/// Prepared (compiled) closed-loop simulation. Internal representation is
/// owned by the adcs-simulation package.
pub struct PreparedAocsSimulation {
    /// Concrete truth dynamics (concrete so `set_command_source` is
    /// reachable between segments).
    dynamics: RigidBodyDynamics,
    /// Assembled FSW pipeline.
    pipeline: FswPipeline,
    /// Attitude-only rigid-body layout.
    layout: RigidBodyLayout,
    /// Reference orbit sampled for guidance context per tick.
    reference_orbit: ReferenceOrbit,
    /// Initial flat truth state, canonical order [q(4), omega(3), h_wheels(N)].
    state0: Vec<f64>,
    /// Simulation start time, seconds.
    t_start_s: f64,
    /// Control tick length, seconds.
    control_dt_s: f64,
    /// Number of control ticks.
    tick_count: usize,
    /// Truth-segment integrator configuration.
    integrator: IntegratorConfig,
    /// Master determinism seed.
    seed: u64,
}

/// Closed-loop AOCS simulation orchestration boundary.
pub struct AocsSimulationService;

impl AocsSimulationService {
    /// Validate, prepare, and run a closed-loop simulation.
    pub fn simulate(request: AocsSimulationRequest) -> LeibnizResult<AocsSimulationResponse> {
        run_observed("adcs.simulate", || {
            let validated = request.validate()?;
            let prepared = Self::prepare(validated)?;
            Self::run(prepared)
        })
    }

    /// Compile a validated request into a prepared simulation.
    pub fn prepare(
        validated: Validated<AocsSimulationRequest>,
    ) -> LeibnizResult<PreparedAocsSimulation> {
        let request = validated.into_inner();
        let layout = request.rigid_body.layout;

        // Validated unit within 1e-9, so this is a projection onto the unit
        // sphere; a degenerate norm is defensive.
        let q0 = quat_normalize(request.q0_bi).ok_or_else(|| {
            LeibnizError::validation("aocs simulation prepare: q0_bi norm is degenerate")
        })?;

        // Concrete dynamics (not the boxed wrapper) so the run loop can
        // swap the held command source between segments. M4 truth is
        // attitude-only: no environment, and no initial command source.
        let dynamics = build_attitude_only_rigid_body(&request.rigid_body, None, None)?;

        // Compile-checked closed set (no wildcard arm): a new
        // EstimatorConfig variant must not compile until it gets an arm.
        let estimator: Box<dyn AttitudeEstimator> = match &request.estimator {
            EstimatorConfig::PerfectNav => Box::new(PerfectNav::new()),
        };
        let mode_manager = ModeManager::new(&request.guidance)?;
        let controller = ControllerRegistry::build(&request.controller)?;
        let actuators = request.rigid_body.actuators.as_ref().ok_or_else(|| {
            // Unreachable: request validation enforces a wheel suite.
            LeibnizError::validation(
                "aocs simulation prepare: rigid_body.actuators must declare a \
                 reaction-wheel suite",
            )
        })?;
        let allocator =
            WheelPseudoinverseAllocator::new(&actuators.reaction_wheels, request.allocator)?;
        // Frozen per-sensor substream convention: the pipeline derives one
        // stream per sensor, `substream(seed, "adcs.sensors.<name>")`. No
        // sensors (and thus no streams, no draws) exist in M4; the seed
        // plumbing is frozen for M5.
        let sensors: Vec<Box<dyn AttitudeSensor>> = Vec::new();
        let mut pipeline = FswPipeline::new(
            sensors,
            estimator,
            mode_manager,
            controller,
            Box::new(allocator),
            request.seed,
        )?;
        // C9: hand the guidance environment facet to the pipeline so the
        // closed-loop tracking modes can resolve their targets per tick
        // (request validation has already required it for tracking
        // timelines).
        if let Some(targets) = &request.guidance_targets {
            pipeline = pipeline.with_guidance_targets(Arc::clone(targets));
        }

        let reference_orbit = request.rigid_body.reference_orbit.clone().ok_or_else(|| {
            // Unreachable: RigidBodySpec::validate enforces the orbit for
            // attitude-only layouts.
            LeibnizError::validation(
                "aocs simulation prepare: attitude-only rigid_body requires a \
                 reference orbit",
            )
        })?;

        // Encode the initial flat state in the canonical attitude-only
        // order [q(4), omega(3), h_wheels(N)] via the RigidBodyState codec.
        let state0 = state::RigidBodyState {
            position_km: [0.0; 3],
            velocity_km_s: [0.0; 3],
            mass_kg: None,
            q_bi: q0,
            omega_b_rad_s: request.omega0_b_rad_s,
            wheel_momenta_nms: request.wheel_momenta0_nms,
            gimbal_angles_rad: Vec::new(),
        }
        .encode(layout)?;

        Ok(PreparedAocsSimulation {
            dynamics,
            pipeline,
            layout,
            reference_orbit,
            state0,
            t_start_s: request.t_start_s,
            control_dt_s: request.control_dt_s,
            tick_count: request.tick_count,
            integrator: request.integrator,
            seed: request.seed,
        })
    }

    /// Run a prepared simulation to completion: one truth segment per
    /// control tick, the held command source swapped between segments.
    pub fn run(mut prepared: PreparedAocsSimulation) -> LeibnizResult<AocsSimulationResponse> {
        let layout = prepared.layout;
        let t_start = prepared.t_start_s;
        let dt = prepared.control_dt_s;
        let wheel_count = layout.wheel_count();
        let event_options = EventOptions::default();

        let mut recorder = AocsTelemetryRecorder::new(wheel_count, prepared.tick_count + 1);
        let mut state = std::mem::take(&mut prepared.state0);

        prepared.pipeline.initialize(t_start)?;

        for k in 0..prepared.tick_count {
            // Multiplicative tick times, never accumulated: the same k
            // always yields the bit-identical t_k (determinism contract).
            let t_k = t_start + k as f64 * dt;
            let t_next = t_start + (k + 1) as f64 * dt;

            // (a) Decode truth from the current flat state via the state.rs
            // readers; sample the reference orbit for the guidance context.
            let q_true = state::normalized_quat(layout, &state)?;
            let omega_true = state::read_omega(layout, &state);
            let wheels = state::read_wheel_momenta(layout, &state).to_vec();
            let (position_i_km, velocity_i_km_s) = prepared.reference_orbit.state_at(t_k)?;
            let truth = AttitudeTruth {
                t_s: t_k,
                q_bi: q_true,
                omega_b_rad_s: omega_true,
                wheel_momenta_nms: wheels,
                position_i_km,
                velocity_i_km_s,
            };

            // (b) One FSW tick in the frozen order.
            let tick_output = prepared.pipeline.tick(&truth, dt)?;

            // (c) Record the pre-segment truth plus the tick output.
            recorder.record_tick(
                t_k,
                q_true,
                omega_true,
                &truth.wheel_momenta_nms,
                &tick_output,
            )?;

            // (d) Swap the held command source BETWEEN segments — never
            // during one (the exclusive borrow makes an in-flight swap
            // statically impossible).
            prepared
                .dynamics
                .set_command_source(Some(Arc::new(HeldCommands(
                    tick_output.allocation.commands.clone(),
                ))))?;

            // (e) One truth segment per control tick (two-point t_eval).
            let segment = propagate_segment(
                &prepared.dynamics,
                &state,
                &[t_k, t_next],
                prepared.integrator,
                None,
                &event_options,
            )?;
            state = segment.final_state;

            // (f) Renormalize the quaternion block between segments — the
            // frozen renormalize-between-segments hook (mirror of
            // `renormalize_rigid_body_handoff` in propagation/service.rs).
            renormalize_quat_block(&mut state, layout)?;
        }

        // Terminal sample: the command channels repeat the last tick
        // (commands are ZOH-held, so the terminal sample carries the
        // still-active hold), while the REFERENCE is re-evaluated at
        // t_final by the active guidance mode — repeating the previous
        // tick's reference would pair fresh truth with a one-tick-stale
        // reference and manufacture a spurious n*dt pointing-error sample
        // for rotating references (e.g. LVLH).
        let t_final_s = t_start + prepared.tick_count as f64 * dt;
        let q_true = state::normalized_quat(layout, &state)?;
        let omega_true = state::read_omega(layout, &state);
        let wheels = state::read_wheel_momenta(layout, &state).to_vec();
        let (position_i_km, velocity_i_km_s) = prepared.reference_orbit.state_at(t_final_s)?;
        let terminal_truth = AttitudeTruth {
            t_s: t_final_s,
            q_bi: q_true,
            omega_b_rad_s: omega_true,
            wheel_momenta_nms: wheels,
            position_i_km,
            velocity_i_km_s,
        };
        let terminal_reference = prepared.pipeline.terminal_reference(&terminal_truth)?;
        recorder.record_terminal(
            t_final_s,
            q_true,
            omega_true,
            &terminal_truth.wheel_momenta_nms,
            &terminal_reference,
        )?;
        let telemetry = recorder.finish()?;

        Ok(AocsSimulationResponse {
            telemetry,
            final_state_flat: state,
            t_final_s,
            seed: prepared.seed,
        })
    }
}

/// Renormalize the quaternion block of a segment-handoff state in place
/// (frozen scalar-first Hamilton convention, homed in
/// `math/numerics/quaternion.rs`; mirrors `renormalize_rigid_body_handoff`
/// in `dynamics/propagation/service.rs`).
fn renormalize_quat_block(state: &mut [f64], layout: RigidBodyLayout) -> LeibnizResult<()> {
    let offset = layout.quat_offset();
    if state.len() < offset + 4 {
        return Err(LeibnizError::validation(format!(
            "aocs simulation: segment state length {} is shorter than the \
             layout quaternion block end {}",
            state.len(),
            offset + 4
        )));
    }
    let q = [
        state[offset],
        state[offset + 1],
        state[offset + 2],
        state[offset + 3],
    ];
    let normalized = quat_normalize(q).ok_or_else(|| {
        LeibnizError::validation(
            "aocs simulation: rigid-body quaternion norm degenerated at a \
             control-tick segment boundary",
        )
    })?;
    state[offset..offset + 4].copy_from_slice(&normalized);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            allocation::WheelAllocatorConfig,
            control::{ControllerConfig, PdGains},
            guidance::{GuidanceModeConfig, ModeTimeline, ModeTimelineEntry},
        },
        dynamics::attitude::{ActuatorSuiteSpec, RigidBodySpec},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::attitude::{MassProperties, ReactionWheelSpec},
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn request(tick_count: usize) -> AocsSimulationRequest {
        let mass_properties = MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds");
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: axes
                .iter()
                .enumerate()
                .map(|(i, &axis)| {
                    ReactionWheelSpec::new(format!("rw-{i}"), axis, 0.2, 50.0, 0.05)
                        .expect("wheel spec builds")
                })
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
        };
        AocsSimulationRequest {
            rigid_body: RigidBodySpec {
                mass_properties,
                layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
                torques: Vec::new(),
                reference_orbit: Some(ReferenceOrbit::Kepler {
                    mu_km3_s2: MU_EARTH_KM3_S2,
                    r0_km: [7000.0, 0.0, 0.0],
                    v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
                }),
                actuators: Some(actuators),
            },
            q0_bi: QUAT_IDENTITY,
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; 3],
            t_start_s: 0.0,
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
            guidance: ModeTimeline::new(vec![ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            }])
            .expect("timeline builds"),
            guidance_targets: None,
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                    kd_nms_per_rad: [1.99, 1.99, 1.59],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsSimulationRequest::default_integrator(),
            seed: 42,
        }
    }

    #[test]
    fn held_commands_source_is_constant_for_all_times() {
        let commands = ActuatorCommands {
            wheel_torques_nm: vec![0.1, -0.2, 0.3],
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
        };
        let source = HeldCommands(commands.clone());
        for t in [-1.0e9, -1.0, 0.0, 1.0e-9, 42.0, 1.0e9] {
            assert_eq!(
                source.commands_at(t),
                Some(&commands),
                "held command must be active at t = {t}",
            );
        }
        assert!(
            source.discontinuity_times().is_empty(),
            "a constant source has no discontinuities",
        );
    }

    #[test]
    fn simulate_smoke_run_produces_tick_plus_one_samples() {
        let tick_count = 3;
        let response =
            AocsSimulationService::simulate(request(tick_count)).expect("smoke run succeeds");
        assert_eq!(response.telemetry.len(), tick_count + 1);
        assert_eq!(response.t_final_s, tick_count as f64);
        assert_eq!(response.seed, 42);
        assert_eq!(
            response.final_state_flat.len(),
            RigidBodyLayout::new(false, false, 3, 0)
                .expect("layout builds")
                .dim(),
        );
        response
            .telemetry
            .validate()
            .expect("response telemetry validates");
    }

    #[test]
    fn prepare_then_run_matches_simulate_bitwise() {
        let via_simulate = AocsSimulationService::simulate(request(2)).expect("simulate succeeds");
        let validated = request(2).validate().expect("request validates");
        let prepared = AocsSimulationService::prepare(validated).expect("prepare succeeds");
        let via_prepare = AocsSimulationService::run(prepared).expect("run succeeds");

        assert_eq!(
            via_simulate.final_state_flat.len(),
            via_prepare.final_state_flat.len()
        );
        for (i, (a, b)) in via_simulate
            .final_state_flat
            .iter()
            .zip(&via_prepare.final_state_flat)
            .enumerate()
        {
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "final_state_flat[{i}] must be bit-identical across entry points",
            );
        }
    }
}
