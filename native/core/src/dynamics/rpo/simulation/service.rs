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
//! # FROZEN per-tick order (violations are defects; M10 additions in
//! CAPITALIZED step labels)
//!
//! For tick `k` at `t_k = t_start + k as f64 * dt` (multiplicative, never
//! accumulated — the same frozen formula as `build_segment_t_eval`):
//!
//! (a) Boundary truth = the LAST pending truth sample (PRE-burn).
//! (b) Target ephemeris sample at `t_k` (state, attitude, angular rate).
//! (B2) TRUTH relative state from the boundary truth plus the target
//!     sample — safety and capture consume TRUTH, never the nav estimate
//!     (frozen; when nav is `Truth` this equals the estimate).
//! (B3) Capture (docking configured): the TRUTH port-to-port relative
//!     state (a roll-reference-parallel validation error mid-run IS a run
//!     error), the five port telemetry channels, one capture-detector
//!     step. On capture: outcome `Captured { t_capture_s: t_k }`, break
//!     BEFORE the sequencer — a capture beats a same-tick phase exit
//!     (frozen precedence).
//! (B4) Safety boundary step (TRUTH): per-condition margins into the flat
//!     channel, crossing events appended chronologically. A
//!     Terminate-policy violation breaks with
//!     `KozViolation { condition_id, t_violation_s: t_k }`; an
//!     Abort-policy violation latches in the monitor and sets the forced
//!     abort consumed at step (d).
//! (c) Relative navigation estimate from the PRE-burn boundary truth and
//!     the target sample (burns plan from PRE-burn estimates — frozen).
//! (C2) Passive-abort screen (configured): minimum CW-coast keep-out
//!     margin of the NAV ESTIMATE — the screen is FSW-side prediction
//!     (frozen) — recorded every tick. A falling crossing to at or below
//!     0 ALWAYS records a `PassiveAbortPredicted` event, then the policy —
//!     `Log` nothing more, `Abort` forces the sequencer abort with id
//!     `passive_abort` (a boundary abort already pending this tick keeps
//!     its own routing and condition id), `Terminate` breaks with
//!     `KozViolation` (never suppressed by a same-tick pending abort).
//! (d) Sequencer step — or `force_abort(t_k, condition_id)` INSTEAD when
//!     a forced abort is pending (an abort-phase-resident safety breach
//!     terminates with the M9-frozen `Aborted` outcome whose reason names
//!     the condition). Completion/abort end the run at `t_k`; a phase
//!     change rebuilds the translational guidance (activation anchored at
//!     `t_k` with the step's relative estimate), CANCELS any active
//!     finite burn (including on the forced abort routing — the outgoing
//!     phase's plan must not keep thrusting through an abort response),
//!     and swaps in a fresh single-entry `ModeManager` plus a controller
//!     reset. Cross-phase attitude transitions are NOT slew-wrapped in
//!     v1: a `ModeManager` first activation never slews (slew shaping
//!     applies only to transitions WITHIN one manager's timeline).
//! (e) Translational guidance command, then burn execution. `Impulsive`
//!     model (M9, byte-identical): an `Impulse` executes directly; a
//!     `VelocitySetpoint` executes the corrective delta-v
//!     `v_setpoint - v_rel` as a `VelocityMatch` burn; `Coast` does
//!     nothing. Either burn kind is SKIPPED (coasts) below `1e-15` km/s —
//!     numerically-null commands (an arrival null impulse over an
//!     underflowing relative velocity, an exact-equilibrium transfer)
//!     must coast, not error. The impulse mutates the CHASER flat-state
//!     inertial velocity BEFORE the truth segment — tick-boundary,
//!     right-continuous (frozen). `RcsFinite` model (M10): the SAME
//!     commanded delta-v (same 1e-15 coast floor) rotates through the
//!     frozen LVLH-to-inertial transpose conversion, is planned through
//!     the TRUE boundary attitude `q_bi` and the LIVE boundary mass
//!     (plan-frozen 'through the current true attitude'; mass frozen at
//!     burn start), gets its own COMMANDED-delta-v ledger entry, and
//!     becomes the active burn. PREEMPTION (frozen for re-targeted
//!     impulse plans): a new nonnull `Impulse` command while a burn is
//!     active REPLACES it (closed-loop re-target; each plan gets its own
//!     ledger entry; no retro-annotation of the curtailed burn). A
//!     `VelocitySetpoint` correction instead DEFERS to an active burn —
//!     the setpoint law re-emits essentially the same correction every
//!     tick while the burn realizes it, and re-planning would ledger-count
//!     one physical maneuver once per tick — and re-plans from the
//!     post-burn residual once the burn completes. The chaser flat state
//!     is NOT mutated.
//! (f) The per-tick RPO guidance-target slot is set from the target sample
//!     and the pipeline ticks on the PRE-burn pending truths (the attitude
//!     FSW never sees the instantaneous delta-v; it re-synchronizes from
//!     the next segment's truth).
//! (F2) Active finite burn: its per-tick throttles OVERWRITE the FSW RCS
//!     throttles (REPLACE, frozen — a translational burn suppresses FSW
//!     RCS desaturation for its ticks), the burn advances one tick, and a
//!     finished burn is dropped.
//! (g) Recorders: the adcs telemetry row (boundary truth + tick output),
//!     the navigation row + events, and the RPO row (PRE-burn relative
//!     estimate, active phase, target/chaser inertial truth, plus the M10
//!     port / passive-margin / safety-margin channels).
//! (h) Held-command swap, truth segment on the interior gyro sub-grid from
//!     the POST-burn state. With a nonempty ARMED safety snapshot the
//!     segment runs under the frozen in-segment event arming
//!     (`EventFn::Custom` on the minimum armed margin, direction -1,
//!     terminal, xtol 1e-9 s, gtol 1e-12) with the tick-boundary
//!     BISECTION FALLBACK (frozen: when no event hit but the min armed
//!     margin flipped from above 0 at the segment start to at or below 0
//!     at the new boundary, bisect the crossing by re-propagating from the
//!     segment start). The segment-start margin is evaluated on the
//!     POST-burn state — the state the segment integrates — so a
//!     tick-boundary burn that discontinuously violates an armed rate
//!     margin at `t_k` starts the bracket nonpositive: no in-segment
//!     crossing exists to refine and the violation is detected at the
//!     next boundary step (B4). An event hit at `t_e` fires the ARGMIN-margin
//!     condition: Terminate records the terminal rows at `t_e` and breaks
//!     with `KozViolation`; Abort latches the condition, sets the forced
//!     abort for tick k+1, and COMPLETES the tick by re-propagating from
//!     `(t_e, event_state)` over `[t_e, remaining interior times, t_k+dt]`
//!     with the event REBUILT over the remaining armed snapshot (frozen
//!     stitching rule). Otherwise: row-count check, decode into the next
//!     pending truths, quaternion-block renormalization — identical to
//!     the adcs run loop.
//!
//! # Outcome precedence (frozen)
//!
//! `Captured` (B3) beats a same-tick sequencer exit; a Terminate-policy
//! safety stop yields `KozViolation` whatever the condition kind (KOZ,
//! corridor, rate envelope, or the passive screen — `condition_id` names
//! which); budget exhaustion KEEPS the M9-frozen `Aborted`-with-reason
//! mapping; `SequenceComplete` / `SpanComplete` / `Aborted` are the M9
//! outcomes, unchanged.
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
        burns::{BurnExecutor, BurnKind, lvlh_to_inertial_dv},
        cw::CwModel,
        docking::CaptureDetector,
        events::{
            SAFETY_BISECTION_MAX_ITER, SAFETY_EVENT_GTOL, SAFETY_EVENT_XTOL_S, SafetyEventKind,
            SafetyEventRecord, bisect_margin_crossing, build_safety_event_fn,
        },
        guidance::{
            PhaseActivation, TranslationalCommand, TranslationalGuidance,
            TranslationalGuidanceContext, TranslationalGuidanceRegistry,
        },
        navigation::{RelativeNavigation, build_relative_navigation},
        rcs_burns::{ActiveRcsBurn, RcsFiniteBurnPlanner, RpoBurnModelConfig},
        relative::{PortRelativeState, RelativeState},
        safety::{
            SafetyConfig, SafetyMonitor, ViolationPolicy, condition_margin,
            passive_abort_min_margin,
        },
        sequencer::{ExitReason, PhaseTransitionRecord, RpoSequencer},
        target_ephemeris::{TargetAttitudeSource, TargetEphemeris, TrajectoryTargetEphemeris},
    },
    request::{RpoSimulationRequest, RpoTargetAttitudeConfig},
    telemetry::{RpoRunOutcome, RpoSampleExtras, RpoSimulationResponse, RpoTelemetryRecorder},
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
        integrators::{EventFn, IntegratorConfig},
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
    /// M10 safety configuration (kept whole: the passive-abort screen
    /// config and the terminal margin row read it directly).
    safety: SafetyConfig,
    /// Tick-boundary safety monitor (`Some` iff the safety config is
    /// non-default; `None` reproduces the M9 behavior exactly).
    monitor: Option<SafetyMonitor>,
    /// Capture-detection context (`Some` iff docking is configured):
    /// detector plus the two cloned docking ports.
    capture: Option<CaptureContext>,
    /// RCS finite-burn planner (`Some` iff `burn_model` is `RcsFinite`;
    /// force-only — the thruster COM offset is irrelevant to the planned
    /// delta-v direction, parasitic torque realizes through the truth
    /// dynamics).
    planner: Option<RcsFiniteBurnPlanner>,
    /// M10 burn realization model (`Impulsive` = M9 behavior).
    burn_model: RpoBurnModelConfig,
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

/// Capture-detection context prepared from a docking configuration: the
/// hold-time detector plus the CHASER port (from the docking config) and
/// the REQUIRED target port (from the target config).
struct CaptureContext {
    /// Continuous hold-time capture detector over the TRUTH port state.
    detector: CaptureDetector,
    /// Chaser docking port (body frame, SI meters lever arm).
    chaser_port: DockingPort,
    /// Target docking port (body frame, SI meters lever arm).
    target_port: DockingPort,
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
        let navigation = build_relative_navigation(&request.navigation, request.seed)?;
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

        // (6) M10 seams: the safety monitor (skipped for the empty default
        // config — M9 behavior), the capture detector plus the two docking
        // ports, and the RcsFinite burn planner over the RCS suite (the
        // planner is force-only: the COM offset is irrelevant to the
        // planned delta-v, and the parasitic torque realizes through the
        // truth dynamics).
        let monitor =
            if request.safety.conditions.is_empty() && request.safety.passive_abort.is_none() {
                None
            } else {
                Some(SafetyMonitor::new(&request.safety)?)
            };
        let capture = request
            .docking
            .as_ref()
            .map(|docking| -> LeibnizResult<CaptureContext> {
                let target_port = request.target.port.clone().ok_or_else(|| {
                    // Unreachable: request validation pairs docking with
                    // target.port.
                    LeibnizError::validation(
                        "rpo simulation prepare: docking is configured but \
                         target.port is None",
                    )
                })?;
                Ok(CaptureContext {
                    detector: CaptureDetector::new(docking.criteria.clone())?,
                    chaser_port: docking.chaser_port.clone(),
                    target_port,
                })
            })
            .transpose()?;
        let planner = match &request.burn_model {
            RpoBurnModelConfig::Impulsive => None,
            RpoBurnModelConfig::RcsFinite { .. } => {
                let system = actuators.rcs.as_ref().ok_or_else(|| {
                    // Unreachable: request validation pairs RcsFinite with
                    // an RCS suite.
                    LeibnizError::validation(
                        "rpo simulation prepare: burn_model RcsFinite requires \
                         chaser.rigid_body.actuators.rcs",
                    )
                })?;
                Some(RcsFiniteBurnPlanner::new(system)?)
            }
        };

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
            safety: request.safety,
            monitor,
            capture,
            planner,
            burn_model: request.burn_model,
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
            safety,
            mut monitor,
            mut capture,
            planner,
            burn_model,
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
        // FROZEN M10 in-segment safety-event arming: falling positive-safe
        // margin, terminal, xtol 1e-9 s, gtol 1e-12.
        let safety_event_options = EventOptions {
            direction: -1,
            terminal: true,
            xtol: SAFETY_EVENT_XTOL_S,
            gtol: SAFETY_EVENT_GTOL,
        };

        let safety_condition_ids: Vec<String> = safety
            .conditions
            .iter()
            .enumerate()
            .map(|(index, condition)| condition.condition_id(index))
            .collect();
        let mut recorder = AocsTelemetryRecorder::new(wheel_count, tick_count + 1);
        let mut nav_recorder = NavTelemetryRecorder::new(tick_count);
        let mut rpo_recorder = RpoTelemetryRecorder::new(tick_count + 1, safety_condition_ids);
        let mut transitions: Vec<PhaseTransitionRecord> = Vec::new();
        let mut safety_events: Vec<SafetyEventRecord> = Vec::new();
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
        // completes the sequence or aborts the run mid-span, capture
        // latches, or a Terminate-policy safety condition fires.
        let mut early: Option<(f64, RpoRunOutcome)> = None;
        // Pending Abort-policy safety routing, consumed at step (d): set
        // same-tick by (B4)/(C2), or for the NEXT tick by an in-segment
        // armed event hit at step (h).
        let mut forced_abort: Option<String> = None;
        // Active RCS finite burn (RcsFinite model only; a new nonnull
        // Impulse command REPLACES it — frozen preemption; a
        // VelocitySetpoint correction DEFERS to it; a phase change,
        // including the forced safety-abort routing, CANCELS it).
        let mut active_burn: Option<ActiveRcsBurn> = None;
        // Previous passive-abort screen margin (the trigger fires on the
        // falling crossing to at or below zero, so an abort-phase retreat
        // that stays predicted-unsafe does not re-trigger every tick).
        let mut prev_passive_margin: Option<f64> = None;

        'ticks: for k in 0..tick_count {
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

            // (B2) TRUTH relative state — safety and capture consume TRUTH,
            // never the nav estimate (frozen; when nav is Truth this equals
            // the estimate). Computed only when a consumer exists so the
            // M9-default path stays byte-identical.
            let rel_truth = if monitor.is_some() || capture.is_some() {
                Some(RelativeState::compute(
                    target_r,
                    target_v,
                    boundary.position_i_km,
                    boundary.velocity_i_km_s,
                    target_q,
                    target_w,
                    boundary.q_bi,
                    boundary.omega_b_rad_s,
                )?)
            } else {
                None
            };

            // (B3) Capture detection on the TRUTH port relative state. A
            // mid-run port-geometry validation error (roll reference
            // parallel to the approach axis) IS a run error. A capture
            // breaks BEFORE the sequencer — capture beats a same-tick phase
            // exit (frozen precedence).
            let mut port_sample: Option<PortRelativeState> = None;
            if let Some(context) = capture.as_mut() {
                let port = PortRelativeState::compute(
                    target_r,
                    target_v,
                    boundary.position_i_km,
                    boundary.velocity_i_km_s,
                    target_q,
                    target_w,
                    boundary.q_bi,
                    boundary.omega_b_rad_s,
                    &context.chaser_port,
                    &context.target_port,
                )?;
                let capture_step = context.detector.step(t_k, &port)?;
                port_sample = Some(port);
                if capture_step.captured {
                    early = Some((t_k, RpoRunOutcome::Captured { t_capture_s: t_k }));
                    break 'ticks;
                }
            }

            // (B4) Safety boundary step on the TRUTH relative state:
            // per-condition margins for the flat telemetry channel, crossing
            // events, Terminate/Abort dispatch.
            let mut tick_margins: Option<Vec<f64>> = None;
            if let Some(monitor) = monitor.as_mut() {
                let rel_truth = rel_truth
                    .as_ref()
                    .expect("rel_truth is computed whenever a monitor exists");
                let boundary_step = monitor.boundary_step(t_k, rel_truth);
                safety_events.extend(boundary_step.events.iter().cloned());
                if let Some(index) = boundary_step.terminate {
                    let condition_id = monitor.condition_id(index);
                    // Guarantee a violation record accompanies the outcome
                    // even when the margin was already nonpositive at the
                    // previous boundary (no fresh crossing this step).
                    if !boundary_step
                        .events
                        .iter()
                        .any(|event| event.condition_index == index)
                    {
                        safety_events.push(SafetyEventRecord {
                            t_s: t_k,
                            condition_index: index,
                            condition_id: condition_id.clone(),
                            margin: boundary_step.margins[index],
                            policy: monitor.policy(index),
                            kind: SafetyEventKind::BoundaryCrossing,
                        });
                    }
                    early = Some((
                        t_k,
                        RpoRunOutcome::KozViolation {
                            condition_id,
                            t_violation_s: t_k,
                        },
                    ));
                    break 'ticks;
                }
                if let Some(index) = boundary_step.abort
                    && forced_abort.is_none()
                {
                    forced_abort = Some(monitor.condition_id(index));
                }
                tick_margins = Some(boundary_step.margins);
            }

            // (c) PRE-burn relative navigation estimate (frozen).
            let rel = navigation.estimate(&boundary, target_r, target_v, target_q, target_w)?;

            // (C2) Passive-abort screen: minimum CW-coast keep-out margin of
            // the NAV ESTIMATE (the screen is FSW-side prediction — frozen),
            // recorded every tick; the trigger fires on the falling crossing
            // to at or below zero. A crossing ALWAYS records its
            // PassiveAbortPredicted event and a Terminate policy ALWAYS
            // stops the run — a boundary abort pending from (B4) on the
            // same tick must not consume the crossing (the crossing latches
            // into prev_passive_margin and would otherwise never re-fire).
            // Only the Abort routing defers to an already-pending forced
            // abort, which keeps its condition id.
            let mut passive_margin_sample: Option<f64> = None;
            if let (Some(config), Some(monitor_ref)) =
                (safety.passive_abort.as_ref(), monitor.as_ref())
            {
                let margin = passive_abort_min_margin(&cw, &rel, monitor_ref, config)?;
                passive_margin_sample = Some(margin);
                let crossed = margin <= 0.0 && prev_passive_margin.is_none_or(|prev| prev > 0.0);
                prev_passive_margin = Some(margin);
                if crossed {
                    safety_events.push(SafetyEventRecord {
                        t_s: t_k,
                        // The passive screen is not a declared condition:
                        // its index is the one-past-the-end sentinel of the
                        // conditions list, its frozen id 'passive_abort'.
                        condition_index: safety.conditions.len(),
                        condition_id: "passive_abort".to_string(),
                        margin,
                        policy: config.policy,
                        kind: SafetyEventKind::PassiveAbortPredicted,
                    });
                    match config.policy {
                        ViolationPolicy::Log => {}
                        ViolationPolicy::Abort => {
                            if forced_abort.is_none() {
                                forced_abort = Some("passive_abort".to_string());
                            }
                        }
                        ViolationPolicy::Terminate => {
                            early = Some((
                                t_k,
                                RpoRunOutcome::KozViolation {
                                    condition_id: "passive_abort".to_string(),
                                    t_violation_s: t_k,
                                },
                            ));
                            break 'ticks;
                        }
                    }
                }
            }

            // (d) Sequencer step (budget abort first, then exit rules, then
            // phase timeout — frozen inside RpoSequencer::step) — or the
            // forced safety-abort routing INSTEAD (an abort-phase-resident
            // breach terminates with the M9 Aborted outcome whose reason
            // names the safety condition).
            let step = match forced_abort.take() {
                Some(condition_id) => sequencer.force_abort(t_k, condition_id)?,
                None => sequencer.step(t_k, &rel, executor.total_dv_km_s())?,
            };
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
                let reason = match &step.abort_trigger {
                    Some(ExitReason::DvBudgetExceeded) => {
                        let total = executor.total_dv_km_s();
                        let budget = dv_budget_km_s.unwrap_or(f64::NAN);
                        format!(
                            "delta-v budget {budget} km/s exceeded \
                             (total commanded {total} km/s)",
                        )
                    }
                    Some(ExitReason::SafetyViolation { condition_id }) => format!(
                        "safety condition '{condition_id}' violated with no \
                         abort routing available (already inside the abort \
                         phase, or no abort phase declared)",
                    ),
                    _ => format!(
                        "phase '{active_phase_name}' exceeded its max_duration_s \
                         without an exit rule firing",
                    ),
                };
                early = Some((t_k, RpoRunOutcome::Aborted { reason }));
                break;
            }
            if step.phase_changed {
                // A phase transition (INCLUDING the forced safety-abort
                // routing) CANCELS any in-progress finite burn: the
                // outgoing phase's plan must not keep thrusting through an
                // abort response (e.g. into a keep-out zone under a Coast
                // or HoldPoint abort posture) or into the next phase's
                // guidance.
                active_burn = None;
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

            // (e) Translational guidance command and burn execution.
            // Impulsive model (M9, byte-identical): the impulse mutates the
            // chaser flat-state velocity BEFORE the segment (tick-boundary,
            // right-continuous — frozen). RcsFinite model (M10): the SAME
            // commanded delta-v is planned through the TRUE boundary
            // attitude and the live boundary mass; the flat state is NOT
            // mutated (the truth dynamics realize the RCS forces).
            let command = guidance.command(&TranslationalGuidanceContext {
                t_s: t_k,
                phase_elapsed_s: t_k - phase_entry_t_s,
                control_dt_s: dt,
                relative: &rel,
            })?;
            match &burn_model {
                RpoBurnModelConfig::Impulsive => match command {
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
                },
                RpoBurnModelConfig::RcsFinite {
                    max_burn_ticks,
                    direction_tolerance_rad,
                } => {
                    // The commanded delta-v is EXACTLY the M9 computation
                    // (Impulse delta-v or VelocitySetpoint correction, same
                    // 1e-15 coast floor).
                    let dv_lvlh = match command {
                        TranslationalCommand::Coast => None,
                        TranslationalCommand::Impulse { dv_lvlh_km_s } => {
                            (norm3(dv_lvlh_km_s) >= MIN_COMMAND_DV_KM_S).then_some(dv_lvlh_km_s)
                        }
                        TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } => {
                            // A velocity-setpoint law re-emits (essentially)
                            // the SAME correction every tick while the
                            // active finite burn is still realizing it:
                            // re-planning here would append a full-residual
                            // ledger entry per tick (counting one physical
                            // maneuver many times over, corrupting budget
                            // aborts and total_dv) and preempt the burn
                            // into a fresh plan each tick. The correction
                            // therefore DEFERS to an active burn and
                            // re-plans from the post-burn residual once the
                            // burn completes. Impulse commands keep the
                            // frozen preemption (re-targeted impulse
                            // plans).
                            if active_burn.is_some() {
                                None
                            } else {
                                let dv = sub3(v_lvlh_km_s, rel.velocity_lvlh_km_s);
                                (norm3(dv) >= MIN_COMMAND_DV_KM_S).then_some(dv)
                            }
                        }
                    };
                    if let Some(dv_lvlh) = dv_lvlh {
                        let dv_inertial = lvlh_to_inertial_dv(target_r, target_v, dv_lvlh);
                        let planner = planner.as_ref().ok_or_else(|| {
                            // Unreachable: prepare pairs RcsFinite with a
                            // planner.
                            LeibnizError::validation(
                                "rpo simulation: RcsFinite burn commanded \
                                 without a prepared burn planner",
                            )
                        })?;
                        // The live boundary mass (layout.has_mass is forced
                        // by the rcs-requires-mass request rule; the plan
                        // freezes it at burn start — documented v1 posture).
                        let mass_kg =
                            layout
                                .mass_index()
                                .map(|index| state[index])
                                .ok_or_else(|| {
                                    // Unreachable: request validation forces
                                    // has_mass with an RCS suite.
                                    LeibnizError::validation(
                                        "rpo simulation: RcsFinite burns require a \
                                     live mass state on the chaser layout",
                                    )
                                })?;
                        // Plan through the TRUE boundary attitude at the
                        // burn tick (plan-frozen 'through the current true
                        // attitude').
                        let plan = planner.plan(
                            dv_inertial,
                            boundary.q_bi,
                            mass_kg,
                            dt,
                            *max_burn_ticks,
                            *direction_tolerance_rad,
                        )?;
                        executor.record_finite(
                            t_k,
                            active_phase,
                            &active_phase_name,
                            dv_lvlh,
                            dv_inertial,
                            plan.duration_s,
                        )?;
                        // PREEMPTION (frozen for re-targeted impulse
                        // plans): a new nonnull Impulse command REPLACES an
                        // active burn (closed-loop re-target; each plan
                        // gets its own ledger entry; no retro-annotation of
                        // the curtailed burn). VelocitySetpoint corrections
                        // never reach this line while a burn is active
                        // (deferral above).
                        active_burn = Some(ActiveRcsBurn::new(plan));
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

            // (F2) Active finite burn: its per-tick throttles OVERWRITE the
            // FSW RCS throttles (REPLACE, frozen — a translational burn
            // suppresses FSW RCS desaturation for its ticks).
            if let Some(burn) = active_burn.as_mut() {
                tick_output.allocation.commands.rcs_throttles = burn.throttles_for_next_tick();
                burn.advance();
            }
            if active_burn.as_ref().is_some_and(|burn| !burn.active()) {
                active_burn = None;
            }

            // (g) Recorders: adcs row from the boundary truth, nav row plus
            // events, and the RPO row (PRE-burn estimate, active phase, any
            // burn already pushed into the executor ledger above, plus the
            // M10 port / passive-margin / safety-margin channels).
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
                RpoSampleExtras {
                    port: port_sample.as_ref(),
                    passive_abort_margin: passive_margin_sample,
                    safety_margins: tick_margins.as_deref(),
                },
            );

            // (h) Held-command swap, truth segment from the POST-burn state
            // on the interior gyro sub-grid — identical to the adcs loop
            // when no safety condition is armed; the armed path adds the
            // frozen in-segment event and the bisection fallback.
            dynamics.set_command_source(Some(Arc::new(HeldCommands(
                tick_output.allocation.commands.clone(),
            ))))?;
            let t_eval = build_segment_t_eval(t_start, dt, k, interior_multiplicity);
            let armed = monitor
                .as_ref()
                .map(SafetyMonitor::armed_snapshot)
                .unwrap_or_default();
            if armed.is_empty() {
                // M9 event-free path, byte-identical.
                let segment = propagate_segment(
                    &dynamics,
                    &state,
                    &t_eval,
                    integrator,
                    None,
                    &event_options,
                )?;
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
            } else {
                // FROZEN M10 armed-event path: minimum armed positive-safe
                // margin as a falling terminal event, with the
                // tick-boundary bisection fallback and the frozen stitching
                // rule on an Abort-policy hit.
                let t_seg_end = *t_eval
                    .last()
                    .expect("build_segment_t_eval returns at least two rows");
                let mut snapshot = armed;
                let mut seg_start_t = t_k;
                let mut seg_start_state = state.clone();
                let mut seg_t_eval = t_eval.clone();
                // Min armed margin at the segment start, evaluated on the
                // POST-burn state at t_k with the SAME margin evaluator the
                // event probe and the bisection fallback use: a
                // tick-boundary impulse changes rate-dependent margins
                // (closing-rate envelopes) discontinuously, and the
                // fallback bracket must be consistent with the state the
                // segment actually integrates (the pre-burn B4 margins
                // would make the bracket's lower endpoint claim 'safe'
                // while the propagated state starts violated, degenerating
                // the bisection to t_k + xtol without a verified
                // crossing). When a burn drives an armed margin nonpositive
                // AT t_k the bracket starts violated: there is no
                // in-segment crossing to refine, and the violation is
                // detected at the NEXT boundary step (B4).
                let mut g_start = {
                    let eval = build_safety_event_fn(snapshot.clone(), &ephemeris, layout);
                    eval(seg_start_t, &seg_start_state)?
                };
                loop {
                    let expected_rows = seg_t_eval.len();
                    let margin_eval = build_safety_event_fn(snapshot.clone(), &ephemeris, layout);
                    // (1) Event-armed probe: the terminal falling-margin
                    // event refines the first in-segment violation. With an
                    // event armed the integrator returns per-step history
                    // (not the t_eval grid), so on a no-hit outcome the
                    // rows come from the M9-shaped streaming pass below.
                    let mut hit: Option<(f64, Vec<f64>)> = None;
                    if !snapshot.is_empty() {
                        let mut event_closure =
                            build_safety_event_fn(snapshot.clone(), &ephemeris, layout);
                        let mut event = EventFn::Custom(&mut event_closure);
                        let probe = propagate_segment(
                            &dynamics,
                            &seg_start_state,
                            &seg_t_eval,
                            integrator,
                            Some(&mut event),
                            &safety_event_options,
                        )?;
                        if probe.event_hit {
                            let t_e = probe.event_time.ok_or_else(|| {
                                LeibnizError::validation(
                                    "rpo simulation: safety event hit without \
                                     a refined event time",
                                )
                            })?;
                            let y_e = probe.event_state.ok_or_else(|| {
                                LeibnizError::validation(
                                    "rpo simulation: safety event hit without \
                                     a refined event state",
                                )
                            })?;
                            hit = Some((t_e, y_e));
                        }
                    }
                    if hit.is_none() {
                        // (2) No event hit: the M9-shaped streaming segment
                        // supplies the sub-grid rows, the boundary state for
                        // the bisection fallback, and (absent a fallback
                        // crossing) the finished tick.
                        let segment = propagate_segment(
                            &dynamics,
                            &seg_start_state,
                            &seg_t_eval,
                            integrator,
                            None,
                            &event_options,
                        )?;
                        if segment.times.len() != expected_rows
                            || segment.states_flat.len() != expected_rows * dim
                        {
                            return Err(LeibnizError::validation(format!(
                                "rpo simulation: truth segment for tick {k} \
                                 returned {} sample rows, expected \
                                 {expected_rows} (an event-free segment must \
                                 evaluate the full sub-sample grid)",
                                segment.times.len(),
                            )));
                        }
                        let fallback_crossed = if snapshot.is_empty() {
                            false
                        } else {
                            let g_end = margin_eval(t_seg_end, &segment.final_state)?;
                            g_start > 0.0 && g_end <= 0.0
                        };
                        if fallback_crossed {
                            // BISECTION FALLBACK (frozen): the min armed
                            // margin flipped from above 0 at the segment
                            // start to at or below 0 at the new boundary
                            // with no event hit; g(t) re-propagates from the
                            // segment-start state over [seg_start_t, t] and
                            // evaluates the min armed margin on the final
                            // state (xtol 1e-9 s, max_iter 80).
                            let g_end = margin_eval(t_seg_end, &segment.final_state)?;
                            let mut g = |t: f64| -> LeibnizResult<f64> {
                                let coast = propagate_segment(
                                    &dynamics,
                                    &seg_start_state,
                                    &[seg_start_t, t],
                                    integrator,
                                    None,
                                    &event_options,
                                )?;
                                margin_eval(t, &coast.final_state)
                            };
                            let t_e = bisect_margin_crossing(
                                &mut g,
                                seg_start_t,
                                t_seg_end,
                                g_start,
                                g_end,
                                SAFETY_EVENT_XTOL_S,
                                SAFETY_BISECTION_MAX_ITER,
                            )?;
                            let y_e = propagate_segment(
                                &dynamics,
                                &seg_start_state,
                                &[seg_start_t, t_e],
                                integrator,
                                None,
                                &event_options,
                            )?
                            .final_state;
                            hit = Some((t_e, y_e));
                        } else {
                            // No violation: finish the tick exactly as M9
                            // (pending truths from the rows after the first,
                            // renormalization — the frozen stitching rule).
                            pending_truths.clear();
                            for j in 1..segment.times.len() {
                                let row = &segment.states_flat[j * dim..(j + 1) * dim];
                                pending_truths.push(decode_truth(
                                    layout,
                                    row,
                                    segment.times[j],
                                    None,
                                )?);
                            }
                            state = segment.final_state;
                            renormalize_quat_block(&mut state, layout)?;
                            break;
                        }
                    }
                    let Some((t_e, y_e)) = hit else {
                        // Unreachable: every no-hit branch above either set
                        // `hit` or broke out of the loop.
                        return Err(LeibnizError::validation(
                            "rpo simulation: armed-segment loop lost its hit",
                        ));
                    };
                    // Identify the fired condition: argmin margin over the
                    // armed snapshot at (t_e, event_state).
                    let (target_r_e, target_v_e) = ephemeris.state_at(t_e)?;
                    let rel_e = RelativeState::compute_translational(
                        target_r_e,
                        target_v_e,
                        [y_e[0], y_e[1], y_e[2]],
                        [y_e[3], y_e[4], y_e[5]],
                    )?;
                    let (fired_index, fired_margin) = snapshot
                        .iter()
                        .map(|(index, prepared)| (*index, prepared.margin(&rel_e)))
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .ok_or_else(|| {
                            // Unreachable: a hit implies a nonempty snapshot.
                            LeibnizError::validation(
                                "rpo simulation: safety event hit with an \
                                 empty armed snapshot",
                            )
                        })?;
                    let monitor = monitor.as_mut().ok_or_else(|| {
                        // Unreachable: armed conditions imply a monitor.
                        LeibnizError::validation(
                            "rpo simulation: armed safety conditions without \
                             a monitor",
                        )
                    })?;
                    let condition_id = monitor.condition_id(fired_index);
                    let policy = monitor.policy(fired_index);
                    safety_events.push(SafetyEventRecord {
                        t_s: t_e,
                        condition_index: fired_index,
                        condition_id: condition_id.clone(),
                        margin: fired_margin,
                        policy,
                        kind: SafetyEventKind::ArmedEventHit,
                    });
                    match policy {
                        ViolationPolicy::Terminate => {
                            // Terminal rows at t_e through the existing
                            // terminal block.
                            state = y_e;
                            renormalize_quat_block(&mut state, layout)?;
                            early = Some((
                                t_e,
                                RpoRunOutcome::KozViolation {
                                    condition_id,
                                    t_violation_s: t_e,
                                },
                            ));
                            break 'ticks;
                        }
                        ViolationPolicy::Log => {
                            // Unreachable: is_armed() admits only
                            // Abort/Terminate conditions into the snapshot.
                            return Err(LeibnizError::validation(
                                "rpo simulation: a Log-policy safety \
                                 condition can never arm an in-segment event",
                            ));
                        }
                        ViolationPolicy::Abort => {
                            // Latch the condition, force the abort for tick
                            // k + 1, and COMPLETE the tick by re-propagating
                            // from (t_e, event_state) with the event rebuilt
                            // over the remaining armed snapshot (frozen
                            // stitching rule).
                            monitor.latch(fired_index);
                            if forced_abort.is_none() {
                                forced_abort = Some(condition_id);
                            }
                            if t_seg_end - t_e <= 1.0e-12 {
                                // Degenerate: the violation refined to the
                                // tick boundary itself; the tick is already
                                // complete at the event state.
                                pending_truths.clear();
                                pending_truths.push(decode_truth(layout, &y_e, t_seg_end, None)?);
                                state = y_e;
                                renormalize_quat_block(&mut state, layout)?;
                                break;
                            }
                            snapshot = monitor.armed_snapshot();
                            let mut remaining = Vec::with_capacity(t_eval.len());
                            remaining.push(t_e);
                            for &t in &t_eval[1..t_eval.len() - 1] {
                                if t > t_e + 1.0e-12 {
                                    remaining.push(t);
                                }
                            }
                            remaining.push(t_seg_end);
                            seg_start_t = t_e;
                            seg_start_state = y_e;
                            seg_t_eval = remaining;
                            g_start = if snapshot.is_empty() {
                                f64::INFINITY
                            } else {
                                let eval =
                                    build_safety_event_fn(snapshot.clone(), &ephemeris, layout);
                                eval(seg_start_t, &seg_start_state)?
                            };
                        }
                    }
                }
            }
        }

        // Terminal (loop exhausted, sequence complete, aborted, captured,
        // or safety-terminated — see the outcome-precedence module docs:
        // the Captured and KozViolation break paths set `early`): decode
        // the terminal truth from the current state (on early termination
        // that state IS the pre-burn boundary at t_k, or the refined event
        // state at t_e on the armed-event Terminate path), re-sample the
        // target, refresh the guidance-target slot, and record the terminal
        // rows (fresh terminal reference; command channels ZOH-held). The
        // terminal port / passive-margin / safety-margin channels are
        // computed exactly the way the loop computes them.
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
        // Terminal M10 channels, computed as in the loop: the TRUTH port
        // state (docking configured), the passive-abort screen on the NAV
        // estimate (screen configured), and the TRUTH per-condition safety
        // margins (conditions declared; pure evaluation — no monitor step,
        // no events, no latching at the terminal row).
        let terminal_port = match &capture {
            Some(context) => Some(PortRelativeState::compute(
                target_r,
                target_v,
                terminal_truth.position_i_km,
                terminal_truth.velocity_i_km_s,
                target_q,
                target_w,
                terminal_truth.q_bi,
                terminal_truth.omega_b_rad_s,
                &context.chaser_port,
                &context.target_port,
            )?),
            None => None,
        };
        let terminal_passive_margin = match (safety.passive_abort.as_ref(), monitor.as_ref()) {
            (Some(config), Some(monitor)) => {
                Some(passive_abort_min_margin(&cw, &rel_final, monitor, config)?)
            }
            _ => None,
        };
        let terminal_margins: Option<Vec<f64>> = if monitor.is_some() {
            let rel_truth = RelativeState::compute(
                target_r,
                target_v,
                terminal_truth.position_i_km,
                terminal_truth.velocity_i_km_s,
                target_q,
                target_w,
                terminal_truth.q_bi,
                terminal_truth.omega_b_rad_s,
            )?;
            Some(
                safety
                    .conditions
                    .iter()
                    .map(|condition| condition_margin(condition, &rel_truth))
                    .collect(),
            )
        } else {
            None
        };
        rpo_recorder.record(
            t_final_s,
            &rel_final,
            active_phase,
            target_r,
            target_v,
            terminal_truth.position_i_km,
            terminal_truth.velocity_i_km_s,
            RpoSampleExtras {
                port: terminal_port.as_ref(),
                passive_abort_margin: terminal_passive_margin,
                safety_margins: terminal_margins.as_deref(),
            },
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
            safety_events,
            // The capture summary is present whenever docking was
            // configured — captured or not (`captured` false with the last
            // violated criterion id on a no-capture run).
            capture: capture.map(|context| context.detector.summary()),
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
