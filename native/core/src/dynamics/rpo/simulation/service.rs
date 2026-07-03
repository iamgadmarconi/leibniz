//! Closed-loop RPO simulation service (M9), owned by the
//! rpo-simulation-service package; shapes frozen by the M9 scaffold.
//!
//! Mirrors `AocsSimulationService` (`adcs/simulation/service.rs` — the
//! frozen skeleton this service extends): a validated
//! [`RpoSimulationRequest`] compiles via [`RpoSimulationService::prepare`]
//! into a [`PreparedRpoSimulation`], then [`RpoSimulationService::run`]
//! drives one chaser truth segment per control tick, sampling the target
//! ephemeris, running relative navigation, the phase sequencer, the
//! translational guidance, the burn executor, and the chaser `FswPipeline`
//! per tick. The whole entry point is wrapped in
//! `run_observed("rpo.simulate", ...)`.
//!
//! # FROZEN per-tick order (violations are defects)
//!
//! For tick `k` at `t_k = t_start + k as f64 * dt` (multiplicative, never
//! accumulated — the same frozen formula as `build_segment_t_eval`):
//!
//! (a) Boundary truth = the LAST pending truth sample (PRE-burn).
//! (b) Target ephemeris sample at `t_k` (state, attitude, angular rate).
//! (c) Relative navigation estimate from the PRE-burn boundary truth and
//!     the target sample (burns plan from PRE-burn estimates — frozen).
//! (d) Sequencer step. Completion/abort end the run at `t_k`; a phase
//!     change rebuilds the translational guidance (activation anchored at
//!     `t_k` with the step's relative estimate) and swaps in a fresh
//!     single-entry `ModeManager` plus a controller reset. Cross-phase
//!     attitude transitions are NOT slew-wrapped in v1: a `ModeManager`
//!     first activation never slews (slew shaping applies only to
//!     transitions WITHIN one manager's timeline).
//! (e) Translational guidance command, then burn execution: an `Impulse`
//!     executes directly; a `VelocitySetpoint` executes the corrective
//!     delta-v `v_setpoint - v_rel` as a `VelocityMatch` burn; `Coast`
//!     does nothing. Either burn kind is SKIPPED (coasts) below `1e-15`
//!     km/s — numerically-null commands (an arrival null impulse over an
//!     underflowing relative velocity, an exact-equilibrium transfer)
//!     must coast, not error. The impulse mutates the CHASER flat-state
//!     inertial velocity BEFORE the truth segment — tick-boundary,
//!     right-continuous (frozen).
//! (f) The per-tick RPO guidance-target slot is set from the target sample
//!     and the pipeline ticks on the PRE-burn pending truths (the attitude
//!     FSW never sees the instantaneous delta-v; it re-synchronizes from
//!     the next segment's truth).
//! (g) Recorders: the adcs telemetry row (boundary truth + tick output),
//!     the navigation row + events, and the RPO row (PRE-burn relative
//!     estimate, active phase, target/chaser inertial truth).
//! (h) Held-command swap, truth segment on the interior gyro sub-grid from
//!     the POST-burn state, row-count check, decode into the next pending
//!     truths, quaternion-block renormalization — identical to the adcs
//!     run loop.
//!
//! # Model posture (documented, frozen for v1)
//!
//! CW ([`CwModel`]) is a guidance/planning model ONLY and assumes a
//! near-circular target; truth is always full nonlinear propagation, and
//! closed-loop re-targeting (each burn re-plans from the current
//! navigation estimate) absorbs the CW model error. ONE central-body `mu`
//! (`target.mu_km3_s2`) drives the target truth, the chaser truth base,
//! and the CW mean motion (the frozen single-mu decision).

use std::sync::Arc;

use super::{
    super::{
        burns::{BurnExecutor, BurnKind},
        cw::CwModel,
        guidance::{
            PhaseActivation, TranslationalCommand, TranslationalGuidance,
            TranslationalGuidanceContext, TranslationalGuidanceRegistry,
        },
        navigation::{RelativeNavigation, build_relative_navigation},
        sequencer::{ExitReason, PhaseTransitionRecord, RpoSequencer},
        target_ephemeris::{TargetAttitudeSource, TargetEphemeris, TrajectoryTargetEphemeris},
    },
    request::{RpoSimulationRequest, RpoTargetAttitudeConfig},
    telemetry::{RpoRunOutcome, RpoSimulationResponse, RpoTelemetryRecorder},
};
use crate::{
    adcs::{
        EstimatorConfig, FswPipeline, GuidanceModeConfig, ModeManager, ModeTimeline,
        ModeTimelineEntry, RpoGuidanceTarget, SlewConfig, TargetPortGeometry,
        allocation::{
            CmgSteeringAllocator, CompositeAllocator, MtqAllocator, RcsAllocator,
            RcsAllocatorConfig, TorqueAllocator, WheelPseudoinverseAllocator,
        },
        control::{ControllerRegistry, MomentumManager},
        estimation::{AttitudeEstimator, Mekf, PerfectNav},
        sensors::{build_aocs_environment, build_sensor_suite},
        simulation::{
            AocsTelemetryRecorder, HeldCommands, NavTelemetryRecorder, SuiteShapedPrimary,
            build_segment_t_eval, decode_truth, record_nav_tick, renormalize_quat_block,
        },
    },
    dynamics::{
        attitude::{composition::build_coupled_rigid_body, rigid_body::RigidBodyDynamics, state},
        dynamics::{ModelFactory, ModelSpec, context::UnitSystem, service::align_state_layout},
        integrators::IntegratorConfig,
        maneuvers::segment::propagate_segment,
        propagation::EventOptions,
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::{Frame, rsw_basis_from_rv},
    math::numerics::{
        math::{add3, cross3, dot3, norm3, scale3, sub3, transpose_mul_mat3_vec3},
        quaternion::quat_normalize,
    },
    mission::spacecraft::DockingPort,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        rigid_body_layout::RigidBodyLayout,
        state_layout::StateLayout,
        units::GravParam,
        validation::{Validatable, Validated},
    },
};

/// Minimum commanded burn magnitude, km/s (matches the burn executor's
/// null-burn floor): `Impulse` and `VelocitySetpoint` corrections below
/// this are skipped instead of executed (the burn executor rejects null
/// burns; a numerically-zero command must coast, not error the run).
const MIN_COMMAND_DV_KM_S: f64 = 1e-15;

/// Prepared (compiled) closed-loop RPO simulation. Internal representation
/// is owned by the rpo-simulation-service package.
pub struct PreparedRpoSimulation {
    /// Trajectory-backed target ephemeris over the full run span.
    ephemeris: TrajectoryTargetEphemeris,
    /// Concrete chaser truth dynamics (concrete so `set_command_source` is
    /// reachable between segments).
    dynamics: RigidBodyDynamics,
    /// Assembled chaser FSW pipeline.
    pipeline: FswPipeline,
    /// Chaser rigid-body layout (always coupled).
    layout: RigidBodyLayout,
    /// Tick-driven RPO phase sequencer.
    sequencer: RpoSequencer,
    /// Impulsive burn executor plus delta-v ledger.
    executor: BurnExecutor,
    /// Relative navigation seam.
    navigation: Box<dyn RelativeNavigation>,
    /// CW guidance/planning model (target mean motion from vis-viva).
    cw: CwModel,
    /// Translational guidance law of the INITIAL phase (rebuilt per phase
    /// transition inside the run loop).
    guidance: Box<dyn TranslationalGuidance>,
    /// Slew shaping applied to each phase's fresh mode manager.
    slew: Option<SlewConfig>,
    /// Delta-v abort budget (for the aborted-outcome reason string).
    dv_budget_km_s: Option<f64>,
    /// Initial flat chaser truth state in the canonical layout order.
    state0: Vec<f64>,
    /// Simulation start time, seconds.
    t_start_s: f64,
    /// Control tick length, seconds.
    control_dt_s: f64,
    /// Number of control ticks.
    tick_count: usize,
    /// Interior gyro multiplicity `m` (truth sub-samples per control tick;
    /// 1 when no gyros).
    interior_multiplicity: usize,
    /// Truth-segment integrator configuration.
    integrator: IntegratorConfig,
    /// Master determinism seed.
    seed: u64,
}

/// Closed-loop RPO simulation orchestration boundary.
pub struct RpoSimulationService;

impl RpoSimulationService {
    /// Validate, prepare, and run a closed-loop RPO simulation.
    pub fn simulate(request: RpoSimulationRequest) -> LeibnizResult<RpoSimulationResponse> {
        run_observed("rpo.simulate", || {
            let validated = request.validate()?;
            let prepared = Self::prepare(validated)?;
            Self::run(prepared)
        })
    }

    /// Compile a validated request into a prepared simulation
    /// (target-first, frozen order: CW mean motion, target ephemeris,
    /// chaser truth, FSW pipeline, sequencer/executor/navigation, initial
    /// state).
    pub fn prepare(
        validated: Validated<RpoSimulationRequest>,
    ) -> LeibnizResult<PreparedRpoSimulation> {
        let request = validated.into_inner();
        let mu = request.target.mu_km3_s2;
        let layout = request.chaser.rigid_body.layout;

        // (1) CW mean motion from vis-viva about the SINGLE request mu:
        // a = 1 / (2/|r0| - v0.v0/mu). CW assumes a near-circular target;
        // closed-loop re-targeting absorbs the model error (frozen v1
        // posture, see the module docs).
        let radius_km = norm3(request.target.r0_km);
        let inv_sma = 2.0 / radius_km - dot3(request.target.v0_km_s, request.target.v0_km_s) / mu;
        if !inv_sma.is_finite() || inv_sma <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rpo simulation prepare: the target orbit is not elliptical \
                 (vis-viva 1/a = {inv_sma} 1/km must be positive finite); the \
                 CW guidance model needs a well-defined mean motion",
            )));
        }
        let sma_km = 1.0 / inv_sma;
        let cw = CwModel::new((mu / (sma_km * sma_km * sma_km)).sqrt())?;

        // (2) Target ephemeris: two-body truth propagated ONCE over the
        // whole span on the tick grid t_start + k * dt for k in
        // 0..=tick_count (multiplicative, never accumulated — the frozen
        // determinism formula shared with build_segment_t_eval), wrapped
        // in a Hermite-interpolating trajectory with analytic two-body
        // derivative rows [v, -mu r / |r|^3].
        let target_model = ModelFactory::build(&ModelSpec::TwoBody {
            mu: GravParam::new(mu),
        })?;
        let t_eval: Vec<f64> = (0..=request.tick_count)
            .map(|k| request.t_start_s + k as f64 * request.control_dt_s)
            .collect();
        let mut target_y0 = [0.0; 6];
        target_y0[..3].copy_from_slice(&request.target.r0_km);
        target_y0[3..].copy_from_slice(&request.target.v0_km_s);
        let segment = propagate_segment(
            &*target_model,
            &target_y0,
            &t_eval,
            request.integrator,
            None,
            &EventOptions::default(),
        )?;
        let rows = request.tick_count + 1;
        if segment.times.len() != rows || segment.states_flat.len() != rows * 6 {
            return Err(LeibnizError::validation(format!(
                "rpo simulation prepare: target ephemeris propagation returned \
                 {} sample rows, expected {rows} (an event-free segment must \
                 evaluate the full tick grid)",
                segment.times.len(),
            )));
        }
        let mut derivatives = Vec::with_capacity(rows * 6);
        for row in segment.states_flat.chunks_exact(6) {
            let r = [row[0], row[1], row[2]];
            let r_norm = norm3(r);
            let accel = scale3(r, -mu / (r_norm * r_norm * r_norm));
            derivatives.extend_from_slice(&[row[3], row[4], row[5]]);
            derivatives.extend_from_slice(&accel);
        }
        let trajectory = Trajectory::new(
            segment.times,
            segment.states_flat,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            Some(derivatives),
        )?;
        let RpoTargetAttitudeConfig::Scripted(mode) = &request.target.attitude;
        let ephemeris = TrajectoryTargetEphemeris::new(
            Arc::new(trajectory),
            TargetAttitudeSource::Scripted(mode.clone()),
            request.target.port.clone(),
        )?;

        // (3) Chaser truth: the initial inertial state realizes the
        // requested LVLH offset (the exact inverse of the RelativeState
        // frame construction: rows of C_LI are R, S, W in inertial axes and
        // the LVLH frame rotates at omega_I = r x v / |r|^2, so
        // dr_I = C_LI^T dr_L and dv_I = C_LI^T dv_L + omega_I x dr_I), then
        // exactly the coupled arm of AocsSimulationService::prepare.
        let c_li = rsw_basis_from_rv(request.target.r0_km, request.target.v0_km_s);
        let dr_i = transpose_mul_mat3_vec3(&c_li, request.chaser.r0_lvlh_km);
        let omega_i = scale3(
            cross3(request.target.r0_km, request.target.v0_km_s),
            1.0 / (radius_km * radius_km),
        );
        let dv_i = add3(
            transpose_mul_mat3_vec3(&c_li, request.chaser.v0_lvlh_km_s),
            cross3(omega_i, dr_i),
        );
        let chaser_r0_km = add3(request.target.r0_km, dr_i);
        let chaser_v0_km_s = add3(request.target.v0_km_s, dv_i);

        let base = ModelFactory::build(&ModelSpec::TwoBody {
            mu: GravParam::new(mu),
        })?;
        let base = if layout.has_mass() {
            align_state_layout(base, StateLayout::TranslationalMass7)?
        } else {
            base
        };
        let dynamics = build_coupled_rigid_body(&request.chaser.rigid_body, base, None, None)?;

        // (4) FSW pipeline: identical assembly to
        // AocsSimulationService::prepare (compile-checked estimator set,
        // suite-shaped allocator chain, per-sensor substreams derived by
        // the pipeline from the master seed — the determinism contract).
        let estimator: Box<dyn AttitudeEstimator> = match &request.chaser.estimator {
            EstimatorConfig::PerfectNav => Box::new(PerfectNav::new()),
            EstimatorConfig::Mekf(config) => Box::new(Mekf::new(config.clone())?),
        };
        // The attitude mode manager holds a SINGLE-entry timeline — the
        // FIRST phase's attitude mode anchored at t_start; the run loop
        // swaps in a fresh single-entry manager on every phase transition.
        let mode_manager = build_phase_mode_manager(
            request.t_start_s,
            &request.phases[0].attitude,
            request.chaser.slew.clone(),
        )?;
        let controller = ControllerRegistry::build(&request.chaser.controller)?;
        let actuators = request
            .chaser
            .rigid_body
            .actuators
            .as_ref()
            .ok_or_else(|| {
                // Unreachable: request validation enforces an actuator suite.
                LeibnizError::validation(
                    "rpo simulation prepare: chaser.rigid_body.actuators must \
                 declare an actuator suite",
                )
            })?;
        let primary: Box<dyn TorqueAllocator> = match &request.chaser.cmg_allocator {
            Some(config) => Box::new(CmgSteeringAllocator::new(&actuators.cmgs, config.clone())?),
            None => Box::new(WheelPseudoinverseAllocator::new(
                &actuators.reaction_wheels,
                request.chaser.allocator,
            )?),
        };
        let primary = SuiteShapedPrimary {
            inner: primary,
            wheel_count: layout.wheel_count(),
            gimbal_count: layout.gimbal_count(),
        };
        let mtq = if actuators.magnetorquers.is_empty() {
            None
        } else {
            Some(MtqAllocator::new(&actuators.magnetorquers)?)
        };
        let rcs = match (
            actuators.rcs.as_ref(),
            request
                .chaser
                .momentum_manager
                .as_ref()
                .and_then(|m| m.rcs.as_ref()),
        ) {
            (Some(system), Some(_)) => Some(RcsAllocator::new(
                system,
                request.chaser.rigid_body.mass_properties.com_offset_b_m(),
                RcsAllocatorConfig { min_duty: 0.0 },
            )?),
            _ => None,
        };
        let suite_rcs_thruster_count = actuators
            .rcs
            .as_ref()
            .map_or(0, |system| system.thrusters().len());
        let allocator = CompositeAllocator::new(
            Box::new(primary),
            layout.wheel_count(),
            layout.gimbal_count(),
            mtq,
            rcs,
            suite_rcs_thruster_count,
        );
        let momentum = match &request.chaser.momentum_manager {
            Some(config) => Some(MomentumManager::new(
                &actuators.reaction_wheels,
                config.clone(),
            )?),
            None => None,
        };
        let sensors = build_sensor_suite(&request.chaser.sensors, request.control_dt_s)?;
        let environment = build_aocs_environment(&request.chaser.environment)?;
        let pipeline = FswPipeline::new(
            sensors,
            estimator,
            mode_manager,
            controller,
            Box::new(allocator),
            momentum,
            environment,
            request.control_dt_s,
            request.seed,
        )?;

        // (5) Sequencer, burn executor, relative navigation, the initial
        // phase's translational guidance (activation anchored at t_start
        // with the request's LVLH state), and the encoded initial chaser
        // flat state (FROZEN as in M6: initial CMG gimbal angles are ZEROS
        // — there is deliberately no request field for them).
        let mut sequencer = RpoSequencer::new(request.phases.clone(), request.abort.clone())?;
        sequencer.initialize(request.t_start_s)?;
        let executor = BurnExecutor::new();
        let navigation = build_relative_navigation(&request.navigation)?;
        let activation = PhaseActivation {
            t_activation_s: request.t_start_s,
            state_lvlh_at_activation: [
                request.chaser.r0_lvlh_km[0],
                request.chaser.r0_lvlh_km[1],
                request.chaser.r0_lvlh_km[2],
                request.chaser.v0_lvlh_km_s[0],
                request.chaser.v0_lvlh_km_s[1],
                request.chaser.v0_lvlh_km_s[2],
            ],
        };
        let guidance = TranslationalGuidanceRegistry::build(
            &request.phases[0].translational,
            &cw,
            &activation,
            request.control_dt_s,
        )?;

        // Validated unit within 1e-9, so this is a projection onto the unit
        // sphere; a degenerate norm is defensive.
        let q0 = quat_normalize(request.chaser.q0_bi).ok_or_else(|| {
            LeibnizError::validation("rpo simulation prepare: chaser q0_bi norm is degenerate")
        })?;
        let state0 = state::RigidBodyState {
            position_km: chaser_r0_km,
            velocity_km_s: chaser_v0_km_s,
            mass_kg: request.chaser.mass0_kg,
            q_bi: q0,
            omega_b_rad_s: request.chaser.omega0_b_rad_s,
            wheel_momenta_nms: request.chaser.wheel_momenta0_nms.clone(),
            gimbal_angles_rad: vec![0.0; layout.gimbal_count()],
        }
        .encode(layout)?;

        // Interior gyro multiplicity from the FIRST gyro, exactly as the
        // adcs prepare (request/pipeline validation enforce integrality).
        let interior_multiplicity = request
            .chaser
            .sensors
            .gyros
            .first()
            .map(|gyro| (gyro.sample_rate_hz() * request.control_dt_s).round() as usize)
            .unwrap_or(1)
            .max(1);

        Ok(PreparedRpoSimulation {
            ephemeris,
            dynamics,
            pipeline,
            layout,
            sequencer,
            executor,
            navigation,
            cw,
            guidance,
            slew: request.chaser.slew,
            dv_budget_km_s: request.abort.dv_budget_km_s,
            state0,
            t_start_s: request.t_start_s,
            control_dt_s: request.control_dt_s,
            tick_count: request.tick_count,
            interior_multiplicity,
            integrator: request.integrator,
            seed: request.seed,
        })
    }

    /// Run a prepared simulation to completion (see the module docs for
    /// the FROZEN per-tick order).
    pub fn run(prepared: PreparedRpoSimulation) -> LeibnizResult<RpoSimulationResponse> {
        let PreparedRpoSimulation {
            ephemeris,
            mut dynamics,
            mut pipeline,
            layout,
            mut sequencer,
            mut executor,
            mut navigation,
            cw,
            mut guidance,
            slew,
            dv_budget_km_s,
            state0,
            t_start_s: t_start,
            control_dt_s: dt,
            tick_count,
            interior_multiplicity,
            integrator,
            seed,
        } = prepared;

        let interior_multiplicity = interior_multiplicity.max(1);
        let dim = layout.dim();
        let wheel_count = layout.wheel_count();
        let event_options = EventOptions::default();

        let mut recorder = AocsTelemetryRecorder::new(wheel_count, tick_count + 1);
        let mut nav_recorder = NavTelemetryRecorder::new(tick_count);
        let mut rpo_recorder = RpoTelemetryRecorder::new(tick_count + 1);
        let mut transitions: Vec<PhaseTransitionRecord> = Vec::new();
        let mut state = state0;

        pipeline.initialize(t_start)?;

        // Truth samples handed to the NEXT pipeline tick, exactly as the
        // adcs loop: tick 0 sees the initial state; tick k > 0 sees the m
        // sub-samples of segment k-1 plus the boundary truth at t_k.
        let mut pending_truths = vec![decode_truth(layout, &state, t_start, None)?];

        let mut active_phase = 0usize;
        let mut active_phase_name = sequencer.phases()[0].name.clone();
        let mut phase_entry_t_s = t_start;
        // Early termination: (t_final, outcome) captured when the sequencer
        // completes the sequence or aborts the run mid-span.
        let mut early: Option<(f64, RpoRunOutcome)> = None;

        for k in 0..tick_count {
            // (a) Multiplicative tick time (determinism contract) and the
            // PRE-burn boundary truth.
            let t_k = t_start + k as f64 * dt;
            let boundary = pending_truths.last().cloned().ok_or_else(|| {
                // Unreachable: pending_truths is rebuilt non-empty below.
                LeibnizError::validation(
                    "rpo simulation: no pending truth sample at a control tick",
                )
            })?;

            // (b) Target sample at t_k.
            let (target_r, target_v) = ephemeris.state_at(t_k)?;
            let target_q = ephemeris.attitude_at(t_k)?;
            let target_w = ephemeris.angular_rate_at(t_k)?;

            // (c) PRE-burn relative navigation estimate (frozen).
            let rel = navigation.estimate(&boundary, target_r, target_v, target_q, target_w)?;

            // (d) Sequencer step (budget abort first, then exit rules, then
            // phase timeout — frozen inside RpoSequencer::step).
            let step = sequencer.step(t_k, &rel, executor.total_dv_km_s())?;
            if let Some(record) = &step.transition {
                transitions.push(record.clone());
            }
            if step.complete {
                early = Some((t_k, RpoRunOutcome::SequenceComplete));
                break;
            }
            if step.aborted {
                // The sequencer names the aborting trigger on the latching
                // step (the budget trigger is one-shot, so the reason cannot
                // be reconstructed from the ledger total alone).
                let reason = match step.abort_trigger {
                    Some(ExitReason::DvBudgetExceeded) => {
                        let total = executor.total_dv_km_s();
                        let budget = dv_budget_km_s.unwrap_or(f64::NAN);
                        format!(
                            "delta-v budget {budget} km/s exceeded \
                             (total commanded {total} km/s)",
                        )
                    }
                    _ => format!(
                        "phase '{active_phase_name}' exceeded its max_duration_s \
                         without an exit rule firing",
                    ),
                };
                early = Some((t_k, RpoRunOutcome::Aborted { reason }));
                break;
            }
            if step.phase_changed {
                active_phase = step.phase_index;
                phase_entry_t_s = t_k;
                let phase = sequencer.phases()[active_phase].clone();
                active_phase_name = phase.name.clone();
                // Fresh translational guidance anchored at this tick's
                // PRE-burn relative estimate.
                let activation = PhaseActivation {
                    t_activation_s: t_k,
                    state_lvlh_at_activation: [
                        rel.position_lvlh_km[0],
                        rel.position_lvlh_km[1],
                        rel.position_lvlh_km[2],
                        rel.velocity_lvlh_km_s[0],
                        rel.velocity_lvlh_km_s[1],
                        rel.velocity_lvlh_km_s[2],
                    ],
                };
                guidance = TranslationalGuidanceRegistry::build(
                    &phase.translational,
                    &cw,
                    &activation,
                    dt,
                )?;
                // Fresh single-entry attitude mode manager plus controller
                // reset (cross-phase attitude transitions are not
                // slew-wrapped in v1: a first activation never slews).
                pipeline.replace_mode_manager(build_phase_mode_manager(
                    t_k,
                    &phase.attitude,
                    slew.clone(),
                )?);
                pipeline.reset_controller();
            }

            // (e) Translational guidance command and burn execution: the
            // impulse mutates the chaser flat-state velocity BEFORE the
            // segment (tick-boundary, right-continuous — frozen).
            let command = guidance.command(&TranslationalGuidanceContext {
                t_s: t_k,
                phase_elapsed_s: t_k - phase_entry_t_s,
                control_dt_s: dt,
                relative: &rel,
            })?;
            match command {
                TranslationalCommand::Coast => {}
                TranslationalCommand::Impulse { dv_lvlh_km_s } => {
                    // Numerically-null impulses coast instead of executing:
                    // guidance laws legitimately emit sub-threshold impulses
                    // (an arrival null impulse when the relative velocity
                    // underflows, a transfer activated exactly on its
                    // destination at rest), and the burn executor rejects
                    // null burns.
                    if norm3(dv_lvlh_km_s) >= MIN_COMMAND_DV_KM_S {
                        executor.execute(
                            t_k,
                            active_phase,
                            &active_phase_name,
                            BurnKind::Impulse,
                            dv_lvlh_km_s,
                            target_r,
                            target_v,
                            layout,
                            &mut state,
                        )?;
                    }
                }
                TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } => {
                    let dv = sub3(v_lvlh_km_s, rel.velocity_lvlh_km_s);
                    if norm3(dv) >= MIN_COMMAND_DV_KM_S {
                        executor.execute(
                            t_k,
                            active_phase,
                            &active_phase_name,
                            BurnKind::VelocityMatch,
                            dv,
                            target_r,
                            target_v,
                            layout,
                            &mut state,
                        )?;
                    }
                }
            }

            // (f) Guidance-target slot + one FSW tick on the PRE-burn
            // pending truths (the attitude FSW never sees the instantaneous
            // delta-v — documented in the module header).
            pipeline.set_guidance_target(Some(guidance_target(
                target_r,
                target_v,
                target_q,
                target_w,
                ephemeris.docking_port(),
            )));
            let mut tick_output = pipeline.tick(&pending_truths, dt)?;

            // (g) Recorders: adcs row from the boundary truth, nav row plus
            // events, and the RPO row (PRE-burn estimate, active phase, any
            // burn already pushed into the executor ledger above).
            recorder.record_tick(
                t_k,
                boundary.q_bi,
                boundary.omega_b_rad_s,
                &boundary.wheel_momenta_nms,
                &tick_output,
            )?;
            record_nav_tick(
                &mut nav_recorder,
                t_k,
                &tick_output,
                boundary.q_bi,
                &pipeline,
            )?;
            nav_recorder.record_events(
                std::mem::take(&mut tick_output.update_records),
                std::mem::take(&mut tick_output.dropouts),
            );
            rpo_recorder.record(
                t_k,
                &rel,
                active_phase,
                target_r,
                target_v,
                boundary.position_i_km,
                boundary.velocity_i_km_s,
            );

            // (h) Held-command swap, truth segment from the POST-burn state
            // on the interior gyro sub-grid — identical to the adcs loop.
            dynamics.set_command_source(Some(Arc::new(HeldCommands(
                tick_output.allocation.commands.clone(),
            ))))?;
            let t_eval = build_segment_t_eval(t_start, dt, k, interior_multiplicity);
            let segment =
                propagate_segment(&dynamics, &state, &t_eval, integrator, None, &event_options)?;
            if segment.times.len() != interior_multiplicity + 1
                || segment.states_flat.len() != (interior_multiplicity + 1) * dim
            {
                return Err(LeibnizError::validation(format!(
                    "rpo simulation: truth segment for tick {k} returned {} \
                     sample rows, expected {} (an event-free segment must \
                     evaluate the full sub-sample grid)",
                    segment.times.len(),
                    interior_multiplicity + 1,
                )));
            }
            pending_truths.clear();
            for j in 1..=interior_multiplicity {
                let row = &segment.states_flat[j * dim..(j + 1) * dim];
                pending_truths.push(decode_truth(layout, row, segment.times[j], None)?);
            }
            state = segment.final_state;
            renormalize_quat_block(&mut state, layout)?;
        }

        // Terminal (loop exhausted, sequence complete, or aborted): decode
        // the terminal truth from the current state (on early termination
        // that state IS the pre-burn boundary at t_k), re-sample the
        // target, refresh the guidance-target slot, and record the terminal
        // rows (fresh terminal reference; command channels ZOH-held).
        let (t_final_s, outcome) = match early {
            Some((t_k, outcome)) => (t_k, outcome),
            None => (
                t_start + tick_count as f64 * dt,
                RpoRunOutcome::SpanComplete,
            ),
        };
        let terminal_truth = decode_truth(layout, &state, t_final_s, None)?;
        let (target_r, target_v) = ephemeris.state_at(t_final_s)?;
        let target_q = ephemeris.attitude_at(t_final_s)?;
        let target_w = ephemeris.angular_rate_at(t_final_s)?;
        let rel_final =
            navigation.estimate(&terminal_truth, target_r, target_v, target_q, target_w)?;
        pipeline.set_guidance_target(Some(guidance_target(
            target_r,
            target_v,
            target_q,
            target_w,
            ephemeris.docking_port(),
        )));
        let terminal_reference = pipeline.terminal_reference(&terminal_truth)?;
        recorder.record_terminal(
            t_final_s,
            terminal_truth.q_bi,
            terminal_truth.omega_b_rad_s,
            &terminal_truth.wheel_momenta_nms,
            &terminal_reference,
        )?;
        rpo_recorder.record(
            t_final_s,
            &rel_final,
            active_phase,
            target_r,
            target_v,
            terminal_truth.position_i_km,
            terminal_truth.velocity_i_km_s,
        );

        let telemetry = rpo_recorder.finish()?;
        let adcs = recorder.finish()?;
        let nav = nav_recorder.finish()?;
        let total_dv_km_s = executor.total_dv_km_s();
        let burns = executor.into_records();

        Ok(RpoSimulationResponse {
            telemetry,
            adcs,
            nav,
            burns,
            transitions,
            outcome,
            total_dv_km_s,
            final_chaser_state_flat: state,
            t_final_s,
            seed,
        })
    }
}

/// Build the single-entry attitude mode manager for one RPO phase: the
/// phase's attitude mode anchored at its entry time, with the run-level
/// slew shaping. A fresh manager's first activation never slews (the
/// documented v1 cross-phase posture).
fn build_phase_mode_manager(
    start_s: f64,
    attitude: &GuidanceModeConfig,
    slew: Option<SlewConfig>,
) -> LeibnizResult<ModeManager> {
    let timeline = ModeTimeline::new(vec![ModeTimelineEntry {
        start_s,
        mode: attitude.clone(),
    }])?;
    ModeManager::new(&timeline, slew)
}

/// Assemble the per-tick RPO guidance-target slot from a target ephemeris
/// sample plus the ephemeris docking port (mapped onto the FSW-side
/// `TargetPortGeometry`).
fn guidance_target(
    position_i_km: [f64; 3],
    velocity_i_km_s: [f64; 3],
    q_bi: [f64; 4],
    omega_b_rad_s: [f64; 3],
    port: Option<&DockingPort>,
) -> RpoGuidanceTarget {
    RpoGuidanceTarget {
        position_i_km,
        velocity_i_km_s,
        q_bi,
        omega_b_rad_s,
        port: port.map(|port| TargetPortGeometry {
            position_b_m: port.position_b_m(),
            boresight_b: port.boresight_b(),
            reference_b: port.reference_b(),
        }),
    }
}
