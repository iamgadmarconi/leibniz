//! Closed-loop RPO component runtime (M9). A validated
//! [`RpoComponentRunRequest`] is a component-kernel request compiled into a
//! [`PreparedRpoComponentRun`], then the unified simulation engine advances one
//! chaser truth segment per control tick, sampling the target ephemeris,
//! running relative navigation, the phase sequencer, translational guidance,
//! burn executor, and chaser `FswPipeline`.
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
            PreparedSafetyCondition, SafetyConfig, SafetyMonitor, ViolationPolicy,
            condition_margin, passive_abort_min_margin,
        },
        sequencer::{ExitReason, PhaseTransitionRecord, RpoSequencer},
        target_ephemeris::{TargetAttitudeSource, TargetEphemeris, TrajectoryTargetEphemeris},
    },
    request::{RpoComponentRunRequest, RpoTargetAttitudeConfig},
    telemetry::{RpoComponentRunResponse, RpoRunOutcome, RpoSampleExtras, RpoTelemetryRecorder},
};
use crate::{
    adcs::{
        FswPipeline, GuidanceModeConfig, ModeManager, ModeTimeline, ModeTimelineEntry,
        RpoGuidanceTarget, SlewConfig, TargetPortGeometry,
        estimation::AttitudeTruth,
        simulation::{
            AocsTelemetryRecorder, HeldCommands, NavTelemetryRecorder, build_allocator_chain,
            build_fsw_pipeline, build_segment_t_eval, decode_truth, record_nav_tick,
            renormalize_quat_block, step_event_free_segment,
        },
    },
    dynamics::{
        attitude::{
            ActuatorCommands, composition::build_coupled_rigid_body, rigid_body::RigidBodyDynamics,
            state,
        },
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
        rigid_body_layout::RigidBodyLayout,
        state_layout::StateLayout,
        units::GravParam,
        validation::Validated,
    },
};

const RPO_AUTHORITATIVE_STATE_TIME_TOL_S: f64 = 1.0e-9;

/// Minimum commanded burn magnitude, km/s (matches the burn executor's
/// null-burn floor): `Impulse` and `VelocitySetpoint` corrections below
/// this are skipped instead of executed (the burn executor rejects null
/// burns; a numerically-zero command must coast, not error the run).
const MIN_COMMAND_DV_KM_S: f64 = 1e-15;

/// Prepared (compiled) closed-loop RPO component run. Internal representation
/// is owned by the RPO component kernel.
pub struct PreparedRpoComponentRun {
    /// Target ephemeris over the full run span.
    ephemeris: Box<dyn TargetEphemeris>,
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

/// Reusable runtime for one prepared RPO lane.
///
/// The service owns validation and preparation; this type owns the mutable
/// run-loop state so higher-level simulation schedulers can prepare RPO once
/// and execute it through the same response contract.
pub struct RpoLaneRuntime {
    ephemeris: Box<dyn TargetEphemeris>,
    dynamics: RigidBodyDynamics,
    pipeline: FswPipeline,
    layout: RigidBodyLayout,
    sequencer: RpoSequencer,
    executor: BurnExecutor,
    navigation: Box<dyn RelativeNavigation>,
    cw: CwModel,
    guidance: Box<dyn TranslationalGuidance>,
    slew: Option<SlewConfig>,
    dv_budget_km_s: Option<f64>,
    safety: SafetyConfig,
    monitor: Option<SafetyMonitor>,
    capture: Option<CaptureContext>,
    planner: Option<RcsFiniteBurnPlanner>,
    burn_model: RpoBurnModelConfig,
    state: Vec<f64>,
    state_time_s: f64,
    t_start: f64,
    dt: f64,
    tick_count: usize,
    interior_multiplicity: usize,
    integrator: IntegratorConfig,
    seed: u64,
    event_options: EventOptions,
    safety_event_options: EventOptions,
    recorder: AocsTelemetryRecorder,
    nav_recorder: NavTelemetryRecorder,
    rpo_recorder: RpoTelemetryRecorder,
    transitions: Vec<PhaseTransitionRecord>,
    safety_events: Vec<SafetyEventRecord>,
    pending_truths: Vec<AttitudeTruth>,
    active_phase: usize,
    active_phase_name: String,
    phase_entry_t_s: f64,
    early: Option<(f64, RpoRunOutcome)>,
    forced_abort: Option<String>,
    active_burn: Option<ActiveRcsBurn>,
    prev_passive_margin: Option<f64>,
    last_translational_command: Option<TranslationalCommand>,
    last_resolved_delta_v_inertial_km_s: Option<[f64; 3]>,
    last_actuator_commands: Option<ActuatorCommands>,
    next_tick_index: usize,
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

/// Crate-internal closed-loop RPO component compiler.
pub struct RpoComponentCompiler;

impl RpoComponentCompiler {
    /// Compile a validated request into a prepared RPO component run
    /// (target-first, frozen order: CW mean motion, target ephemeris,
    /// chaser truth, FSW pipeline, sequencer/executor/navigation, initial
    /// state).
    pub fn prepare(
        validated: Validated<RpoComponentRunRequest>,
    ) -> LeibnizResult<PreparedRpoComponentRun> {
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
        let ephemeris: Box<dyn TargetEphemeris> = Box::new(ephemeris);

        // (3) Chaser truth: the initial inertial state realizes the
        // requested LVLH offset (the exact inverse of the RelativeState
        // frame construction: rows of C_LI are R, S, W in inertial axes and
        // the LVLH frame rotates at omega_I = r x v / |r|^2, so
        // dr_I = C_LI^T dr_L and dv_I = C_LI^T dv_L + omega_I x dr_I), then
        // exactly the coupled arm of the ADCS component compiler.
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
        // the ADCS component compiler via the shared adcs helpers
        // (Finding 1) — the compile-checked estimator set, the suite-shaped
        // allocator chain, the momentum manager, the sensor suite, the
        // environment, and `FswPipeline::new` all live in
        // `build_fsw_pipeline`/`build_allocator_chain`; only the mode
        // manager differs (a single-entry phase manager here — the FIRST
        // phase's attitude mode anchored at t_start — swapped for a fresh
        // one on every phase transition by the run loop).
        let mode_manager = build_phase_mode_manager(
            request.t_start_s,
            &request.phases[0].attitude,
            request.chaser.slew.clone(),
        )?;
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
        let allocator = build_allocator_chain(
            actuators,
            layout,
            request.chaser.cmg_allocator.as_ref(),
            request.chaser.allocator,
            request
                .chaser
                .momentum_manager
                .as_ref()
                .and_then(|m| m.rcs.as_ref())
                .is_some(),
            request.chaser.rigid_body.mass_properties.com_offset_b_m(),
        )?;
        let pipeline = build_fsw_pipeline(
            &request.chaser.estimator,
            &request.chaser.sensors,
            &request.chaser.environment,
            &request.chaser.controller,
            request.chaser.momentum_manager.as_ref(),
            actuators,
            mode_manager,
            allocator,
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

        Ok(PreparedRpoComponentRun {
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
}

impl RpoLaneRuntime {
    /// Create a reusable RPO lane runtime from a prepared component run.
    pub fn new(prepared: PreparedRpoComponentRun) -> LeibnizResult<Self> {
        let PreparedRpoComponentRun {
            ephemeris,
            dynamics,
            mut pipeline,
            layout,
            sequencer,
            executor,
            navigation,
            cw,
            guidance,
            slew,
            dv_budget_km_s,
            safety,
            monitor,
            capture,
            planner,
            burn_model,
            state0,
            t_start_s,
            control_dt_s,
            tick_count,
            interior_multiplicity,
            integrator,
            seed,
        } = prepared;

        let interior_multiplicity = interior_multiplicity.max(1);
        let wheel_count = layout.wheel_count();
        let safety_condition_ids: Vec<String> = safety
            .conditions
            .iter()
            .enumerate()
            .map(|(index, condition)| condition.condition_id(index))
            .collect();
        pipeline.initialize(t_start_s)?;
        let pending_truths = vec![decode_truth(layout, &state0, t_start_s, None)?];
        let active_phase_name = sequencer.phases()[0].name.clone();

        Ok(Self {
            ephemeris,
            dynamics,
            pipeline,
            layout,
            sequencer,
            executor,
            navigation,
            cw,
            guidance,
            slew,
            dv_budget_km_s,
            safety,
            monitor,
            capture,
            planner,
            burn_model,
            state: state0,
            state_time_s: t_start_s,
            t_start: t_start_s,
            dt: control_dt_s,
            tick_count,
            interior_multiplicity,
            integrator,
            seed,
            event_options: EventOptions::default(),
            safety_event_options: EventOptions {
                direction: -1,
                terminal: true,
                xtol: SAFETY_EVENT_XTOL_S,
                gtol: SAFETY_EVENT_GTOL,
            },
            recorder: AocsTelemetryRecorder::new(wheel_count, tick_count + 1),
            nav_recorder: NavTelemetryRecorder::new(tick_count),
            rpo_recorder: RpoTelemetryRecorder::new(tick_count + 1, safety_condition_ids),
            transitions: Vec::new(),
            safety_events: Vec::new(),
            pending_truths,
            active_phase: 0,
            active_phase_name,
            phase_entry_t_s: t_start_s,
            early: None,
            forced_abort: None,
            active_burn: None,
            prev_passive_margin: None,
            last_translational_command: None,
            last_resolved_delta_v_inertial_km_s: None,
            last_actuator_commands: None,
            next_tick_index: 0,
        })
    }

    /// Replace the target ephemeris used by subsequent RPO tick/finalization
    /// queries.
    pub fn set_target_ephemeris(&mut self, ephemeris: Box<dyn TargetEphemeris>) {
        self.ephemeris = ephemeris;
    }

    /// Advance one control tick. Returns `false` when the runtime has no more
    /// ticks to execute because it exhausted the span or latched an early
    /// terminal outcome.
    pub fn advance_next_tick(&mut self) -> LeibnizResult<bool> {
        self.advance_next_tick_impl(None)
    }

    /// Advance one control tick using the authoritative object state published
    /// by the simulation kernel instead of propagating a private chaser truth
    /// segment.
    pub(crate) fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool> {
        self.advance_next_tick_impl(Some((state, time_s)))
    }

    fn advance_next_tick_impl(
        &mut self,
        authoritative_state: Option<(&[f64], f64)>,
    ) -> LeibnizResult<bool> {
        if self.early.is_some() || self.next_tick_index >= self.tick_count {
            return Ok(false);
        }

        // (a) Multiplicative tick time (determinism contract) and the
        // PRE-burn boundary truth.
        let k = self.next_tick_index;
        let t_k = self.t_start + k as f64 * self.dt;
        let use_authoritative_state = authoritative_state.is_some();
        let boundary = match authoritative_state {
            Some((state, time_s)) => {
                if (time_s - t_k).abs() > RPO_AUTHORITATIVE_STATE_TIME_TOL_S {
                    return Err(LeibnizError::runtime(format!(
                        "rpo runtime expected authoritative object state at tick {k} time {t_k} s, got {time_s} s",
                    )));
                }
                let boundary = decode_truth(self.layout, state, t_k, None)?;
                self.pending_truths.clear();
                self.pending_truths.push(boundary.clone());
                self.state.clear();
                self.state.extend_from_slice(state);
                self.state_time_s = t_k;
                boundary
            }
            None => self.pending_truths.last().cloned().ok_or_else(|| {
                LeibnizError::validation(
                    "rpo simulation: no pending truth sample at a control tick",
                )
            })?,
        };

        // (b) Target sample at t_k.
        let (target_r, target_v) = self.ephemeris.state_at(t_k)?;
        let target_q = self.ephemeris.attitude_at(t_k)?;
        let target_w = self.ephemeris.angular_rate_at(t_k)?;

        // (B2) TRUTH relative state — safety and capture consume TRUTH,
        // never the nav estimate (frozen; when nav is Truth this equals
        // the estimate). Computed only when a consumer exists so the
        // M9-default path stays byte-identical.
        let rel_truth = if self.monitor.is_some() || self.capture.is_some() {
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
        // mid-run port-geometry validation error (roll reference parallel
        // to the approach axis) IS a run error. A capture breaks BEFORE the
        // sequencer — capture beats a same-tick phase exit (frozen
        // precedence).
        let mut port_sample: Option<PortRelativeState> = None;
        if let Some(context) = self.capture.as_mut() {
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
                self.early = Some((t_k, RpoRunOutcome::Captured { t_capture_s: t_k }));
                return Ok(false);
            }
        }

        // (B4) Safety boundary step on the TRUTH relative state:
        // per-condition margins for the flat telemetry channel, crossing
        // events, Terminate/Abort dispatch.
        let mut tick_margins: Option<Vec<f64>> = None;
        if let Some(monitor) = self.monitor.as_mut() {
            let rel_truth = rel_truth.as_ref().ok_or_else(|| {
                LeibnizError::validation(
                    "rpo simulation: safety monitor exists without a truth relative state",
                )
            })?;
            let boundary_step = monitor.boundary_step(t_k, rel_truth);
            self.safety_events
                .extend(boundary_step.events.iter().cloned());
            if let Some(index) = boundary_step.terminate {
                let condition_id = monitor.condition_id(index);
                if !boundary_step
                    .events
                    .iter()
                    .any(|event| event.condition_index == index)
                {
                    self.safety_events.push(SafetyEventRecord {
                        t_s: t_k,
                        condition_index: index,
                        condition_id: condition_id.clone(),
                        margin: boundary_step.margins[index],
                        policy: monitor.policy(index),
                        kind: SafetyEventKind::BoundaryCrossing,
                    });
                }
                self.early = Some((
                    t_k,
                    RpoRunOutcome::KozViolation {
                        condition_id,
                        t_violation_s: t_k,
                    },
                ));
                return Ok(false);
            }
            if let Some(index) = boundary_step.abort
                && self.forced_abort.is_none()
            {
                self.forced_abort = Some(monitor.condition_id(index));
            }
            tick_margins = Some(boundary_step.margins);
        }

        // (c) PRE-burn relative navigation estimate (frozen).
        let rel = self
            .navigation
            .estimate(&boundary, target_r, target_v, target_q, target_w)?;

        // (C2) Passive-abort screen: minimum CW-coast keep-out margin of
        // the NAV ESTIMATE (the screen is FSW-side prediction — frozen),
        // recorded every tick; the trigger fires on the falling crossing
        // to at or below zero.
        let mut passive_margin_sample: Option<f64> = None;
        if let (Some(config), Some(monitor_ref)) =
            (self.safety.passive_abort.as_ref(), self.monitor.as_ref())
        {
            let margin = passive_abort_min_margin(&self.cw, &rel, monitor_ref, config)?;
            passive_margin_sample = Some(margin);
            let crossed = margin <= 0.0 && self.prev_passive_margin.is_none_or(|prev| prev > 0.0);
            self.prev_passive_margin = Some(margin);
            if crossed {
                self.safety_events.push(SafetyEventRecord {
                    t_s: t_k,
                    condition_index: self.safety.conditions.len(),
                    condition_id: "passive_abort".to_string(),
                    margin,
                    policy: config.policy,
                    kind: SafetyEventKind::PassiveAbortPredicted,
                });
                match config.policy {
                    ViolationPolicy::Log => {}
                    ViolationPolicy::Abort => {
                        if self.forced_abort.is_none() {
                            self.forced_abort = Some("passive_abort".to_string());
                        }
                    }
                    ViolationPolicy::Terminate => {
                        self.early = Some((
                            t_k,
                            RpoRunOutcome::KozViolation {
                                condition_id: "passive_abort".to_string(),
                                t_violation_s: t_k,
                            },
                        ));
                        return Ok(false);
                    }
                }
            }
        }

        // (d) Sequencer step (budget abort first, then exit rules, then
        // phase timeout — frozen inside RpoSequencer::step) — or the
        // forced safety-abort routing INSTEAD.
        let step = match self.forced_abort.take() {
            Some(condition_id) => self.sequencer.force_abort(t_k, condition_id)?,
            None => self
                .sequencer
                .step(t_k, &rel, self.executor.total_dv_km_s())?,
        };
        if let Some(record) = &step.transition {
            self.transitions.push(record.clone());
        }
        if step.complete {
            self.early = Some((t_k, RpoRunOutcome::SequenceComplete));
            return Ok(false);
        }
        if step.aborted {
            let reason = match &step.abort_trigger {
                Some(ExitReason::DvBudgetExceeded) => {
                    let total = self.executor.total_dv_km_s();
                    let budget = self.dv_budget_km_s.unwrap_or(f64::NAN);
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
                    "phase '{}' exceeded its max_duration_s \
                     without an exit rule firing",
                    self.active_phase_name
                ),
            };
            self.early = Some((t_k, RpoRunOutcome::Aborted { reason }));
            return Ok(false);
        }
        if step.phase_changed {
            self.active_burn = None;
            self.active_phase = step.phase_index;
            self.phase_entry_t_s = t_k;
            let phase = self.sequencer.phases()[self.active_phase].clone();
            self.active_phase_name = phase.name.clone();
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
            self.guidance = TranslationalGuidanceRegistry::build(
                &phase.translational,
                &self.cw,
                &activation,
                self.dt,
            )?;
            self.pipeline.replace_mode_manager(build_phase_mode_manager(
                t_k,
                &phase.attitude,
                self.slew.clone(),
            )?);
            self.pipeline.reset_controller();
        }

        // (e) Translational guidance command and burn execution.
        let command = self.guidance.command(&TranslationalGuidanceContext {
            t_s: t_k,
            phase_elapsed_s: t_k - self.phase_entry_t_s,
            control_dt_s: self.dt,
            relative: &rel,
        })?;
        let resolved_delta_v_inertial_km_s = execute_translational_command(
            command,
            !use_authoritative_state,
            &self.burn_model,
            self.planner.as_ref(),
            &mut self.executor,
            &mut self.active_burn,
            &mut self.state,
            &rel,
            &boundary,
            target_r,
            target_v,
            self.layout,
            t_k,
            self.dt,
            self.active_phase,
            &self.active_phase_name,
        )?;
        self.last_translational_command = Some(command);
        self.last_resolved_delta_v_inertial_km_s = resolved_delta_v_inertial_km_s;

        // (f) Guidance-target slot + one FSW tick on the PRE-burn pending
        // truths (the attitude FSW never sees the instantaneous delta-v).
        self.pipeline.set_guidance_target(Some(guidance_target(
            target_r,
            target_v,
            target_q,
            target_w,
            self.ephemeris.docking_port(),
        )));
        let mut tick_output = self.pipeline.tick(&self.pending_truths, self.dt)?;

        // (F2) Active finite burn throttles overwrite FSW RCS throttles.
        if let Some(burn) = self.active_burn.as_mut() {
            tick_output.allocation.commands.rcs_throttles = burn.throttles_for_next_tick();
            burn.advance();
        }
        if self.active_burn.as_ref().is_some_and(|burn| !burn.active()) {
            self.active_burn = None;
        }
        self.last_actuator_commands = Some(tick_output.allocation.commands.clone());

        // (g) Recorders: adcs row from the boundary truth, nav row plus
        // events, and the RPO row.
        self.recorder.record_tick(
            t_k,
            boundary.q_bi,
            boundary.omega_b_rad_s,
            &boundary.wheel_momenta_nms,
            &tick_output,
        )?;
        record_nav_tick(
            &mut self.nav_recorder,
            t_k,
            &tick_output,
            boundary.q_bi,
            &self.pipeline,
        )?;
        self.nav_recorder.record_events(
            std::mem::take(&mut tick_output.update_records),
            std::mem::take(&mut tick_output.dropouts),
        );
        self.rpo_recorder.record(
            t_k,
            &rel,
            self.active_phase,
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

        if use_authoritative_state {
            self.pending_truths.clear();
            self.pending_truths.push(boundary);
        } else {
            // (h) Held-command swap, truth segment from the POST-burn state on
            // the interior gyro sub-grid.
            self.dynamics
                .set_command_source(Some(Arc::new(HeldCommands(
                    tick_output.allocation.commands.clone(),
                ))))?;
            let t_eval = build_segment_t_eval(self.t_start, self.dt, k, self.interior_multiplicity);
            let armed = self
                .monitor
                .as_ref()
                .map(SafetyMonitor::armed_snapshot)
                .unwrap_or_default();
            if armed.is_empty() {
                let (next_truths, next_state) = step_event_free_segment(
                    &self.dynamics,
                    &self.state,
                    &t_eval,
                    self.integrator,
                    &self.event_options,
                    self.layout,
                    None,
                )?;
                self.pending_truths = next_truths;
                self.state = next_state;
                self.state_time_s = self.t_start + (k + 1) as f64 * self.dt;
            } else {
                let monitor_ref = self.monitor.as_mut().ok_or_else(|| {
                    LeibnizError::validation(
                        "rpo simulation: armed safety conditions without a monitor",
                    )
                })?;
                match step_truth_segment_armed(
                    armed,
                    &self.dynamics,
                    self.ephemeris.as_ref(),
                    monitor_ref,
                    &mut self.state,
                    &mut self.pending_truths,
                    &mut self.forced_abort,
                    &mut self.safety_events,
                    &t_eval,
                    t_k,
                    self.integrator,
                    &self.event_options,
                    &self.safety_event_options,
                    self.layout,
                )? {
                    ArmedSegmentOutcome::Continue => {
                        self.state_time_s = self.t_start + (k + 1) as f64 * self.dt;
                    }
                    ArmedSegmentOutcome::Terminate {
                        t_violation_s,
                        condition_id,
                    } => {
                        self.state_time_s = t_violation_s;
                        self.early = Some((
                            t_violation_s,
                            RpoRunOutcome::KozViolation {
                                condition_id,
                                t_violation_s,
                            },
                        ));
                        return Ok(false);
                    }
                }
            }
        }

        self.next_tick_index += 1;
        Ok(true)
    }

    /// Next tick index to be executed; after a successful advance this is the
    /// number of completed ticks.
    pub(crate) fn next_tick_index(&self) -> usize {
        self.next_tick_index
    }

    /// Whether this runtime still needs another scheduler tick.
    pub(crate) fn has_pending_tick(&self) -> bool {
        self.early.is_none() && self.next_tick_index < self.tick_count
    }

    /// Current boundary time represented by the runtime state.
    pub(crate) fn current_time_s(&self) -> f64 {
        match self.early {
            Some((t_s, _)) => t_s,
            None => self.state_time_s,
        }
    }

    /// Current component-native chaser truth state.
    pub(crate) fn current_state_flat(&self) -> &[f64] {
        &self.state
    }

    /// Last translational guidance command issued at the most recently completed tick.
    pub(crate) fn last_translational_command(&self) -> Option<TranslationalCommand> {
        self.last_translational_command
    }

    /// Resolved inertial impulse associated with the most recently completed
    /// translational guidance tick.
    pub(crate) fn last_resolved_delta_v_inertial_km_s(&self) -> Option<[f64; 3]> {
        self.last_resolved_delta_v_inertial_km_s
    }

    /// Last actuator command set issued at the most recently completed tick.
    pub(crate) fn last_actuator_commands(&self) -> Option<&ActuatorCommands> {
        self.last_actuator_commands.as_ref()
    }

    /// Interior sensor sub-grid multiplicity: the number of interior points the
    /// runtime samples/integrates per control tick (1 means no sub-grid).
    pub(crate) fn interior_multiplicity(&self) -> usize {
        self.interior_multiplicity
    }

    /// Finish using the terminal object state produced by another kernel
    /// component as the authoritative chaser truth state.
    pub(crate) fn finish_from_authoritative_state(
        mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<RpoComponentRunResponse> {
        if self.early.is_some() {
            return self.finish();
        }
        let t_final_s = self.t_start + self.tick_count as f64 * self.dt;
        if (time_s - t_final_s).abs() > RPO_AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "rpo runtime expected terminal authoritative object state at {t_final_s} s, got {time_s} s",
            )));
        }
        self.state.clear();
        self.state.extend_from_slice(state);
        self.state_time_s = t_final_s;
        self.finish()
    }

    /// Finish after all ticks or after an early terminal outcome and emit the
    /// frozen RPO response.
    pub fn finish(mut self) -> LeibnizResult<RpoComponentRunResponse> {
        if self.early.is_none() && self.next_tick_index != self.tick_count {
            return Err(LeibnizError::runtime(format!(
                "rpo runtime finish called after {} of {} ticks",
                self.next_tick_index, self.tick_count
            )));
        }

        // Terminal (loop exhausted, sequence complete, aborted, captured,
        // or safety-terminated): decode the terminal truth from the current
        // state, re-sample the target, refresh the guidance-target slot, and
        // record the terminal rows.
        let (t_final_s, outcome) = match self.early {
            Some((t_k, outcome)) => (t_k, outcome),
            None => (
                self.t_start + self.tick_count as f64 * self.dt,
                RpoRunOutcome::SpanComplete,
            ),
        };
        let terminal_truth = decode_truth(self.layout, &self.state, t_final_s, None)?;
        let (target_r, target_v) = self.ephemeris.state_at(t_final_s)?;
        let target_q = self.ephemeris.attitude_at(t_final_s)?;
        let target_w = self.ephemeris.angular_rate_at(t_final_s)?;
        let rel_final =
            self.navigation
                .estimate(&terminal_truth, target_r, target_v, target_q, target_w)?;
        self.pipeline.set_guidance_target(Some(guidance_target(
            target_r,
            target_v,
            target_q,
            target_w,
            self.ephemeris.docking_port(),
        )));
        let terminal_reference = self.pipeline.terminal_reference(&terminal_truth)?;
        self.recorder.record_terminal(
            t_final_s,
            terminal_truth.q_bi,
            terminal_truth.omega_b_rad_s,
            &terminal_truth.wheel_momenta_nms,
            &terminal_reference,
        )?;
        let terminal_port = match &self.capture {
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
        let terminal_passive_margin =
            match (self.safety.passive_abort.as_ref(), self.monitor.as_ref()) {
                (Some(config), Some(monitor)) => Some(passive_abort_min_margin(
                    &self.cw, &rel_final, monitor, config,
                )?),
                _ => None,
            };
        let terminal_margins: Option<Vec<f64>> = if self.monitor.is_some() {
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
                self.safety
                    .conditions
                    .iter()
                    .map(|condition| condition_margin(condition, &rel_truth))
                    .collect(),
            )
        } else {
            None
        };
        self.rpo_recorder.record(
            t_final_s,
            &rel_final,
            self.active_phase,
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

        let telemetry = self.rpo_recorder.finish()?;
        let adcs = self.recorder.finish()?;
        let nav = self.nav_recorder.finish()?;
        let total_dv_km_s = self.executor.total_dv_km_s();
        let burns = self.executor.into_records();

        Ok(RpoComponentRunResponse {
            telemetry,
            adcs,
            nav,
            burns,
            transitions: self.transitions,
            safety_events: self.safety_events,
            capture: self.capture.map(|context| context.detector.summary()),
            outcome,
            total_dv_km_s,
            final_chaser_state_flat: self.state,
            t_final_s,
            seed: self.seed,
        })
    }
}

/// Execute the per-tick translational guidance command under the active
/// burn model (Finding 2, lifted verbatim from the RPO run loop step (e) —
/// exact M9/M10 semantics; see the module header). `Impulsive` burns mutate
/// the chaser flat-state velocity in place BEFORE the truth segment
/// (tick-boundary, right-continuous); `RcsFinite` burns plan the SAME
/// commanded delta-v through the TRUE boundary attitude and the LIVE
/// boundary mass, ledger the commanded delta-v, and set the active burn.
/// A nonnull `Impulse` PREEMPTS an active burn; a `VelocitySetpoint`
/// correction DEFERS to one. Commands below `MIN_COMMAND_DV_KM_S` coast.
#[allow(clippy::too_many_arguments)]
fn execute_translational_command(
    command: TranslationalCommand,
    mutate_impulsive_state: bool,
    burn_model: &RpoBurnModelConfig,
    planner: Option<&RcsFiniteBurnPlanner>,
    executor: &mut BurnExecutor,
    active_burn: &mut Option<ActiveRcsBurn>,
    state: &mut [f64],
    rel: &RelativeState,
    boundary: &AttitudeTruth,
    target_r: [f64; 3],
    target_v: [f64; 3],
    layout: RigidBodyLayout,
    t_k: f64,
    dt: f64,
    active_phase: usize,
    active_phase_name: &str,
) -> LeibnizResult<Option<[f64; 3]>> {
    let mut resolved_delta_v_inertial_km_s = None;
    match burn_model {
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
                    let record = if mutate_impulsive_state {
                        executor.execute(
                            t_k,
                            active_phase,
                            active_phase_name,
                            BurnKind::Impulse,
                            dv_lvlh_km_s,
                            target_r,
                            target_v,
                            layout,
                            state,
                        )?
                    } else {
                        let mut scratch = state.to_vec();
                        executor.execute(
                            t_k,
                            active_phase,
                            active_phase_name,
                            BurnKind::Impulse,
                            dv_lvlh_km_s,
                            target_r,
                            target_v,
                            layout,
                            &mut scratch,
                        )?
                    };
                    resolved_delta_v_inertial_km_s = Some(record.dv_inertial_km_s);
                }
            }
            TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } => {
                let dv = sub3(v_lvlh_km_s, rel.velocity_lvlh_km_s);
                if norm3(dv) >= MIN_COMMAND_DV_KM_S {
                    let record = if mutate_impulsive_state {
                        executor.execute(
                            t_k,
                            active_phase,
                            active_phase_name,
                            BurnKind::VelocityMatch,
                            dv,
                            target_r,
                            target_v,
                            layout,
                            state,
                        )?
                    } else {
                        let mut scratch = state.to_vec();
                        executor.execute(
                            t_k,
                            active_phase,
                            active_phase_name,
                            BurnKind::VelocityMatch,
                            dv,
                            target_r,
                            target_v,
                            layout,
                            &mut scratch,
                        )?
                    };
                    resolved_delta_v_inertial_km_s = Some(record.dv_inertial_km_s);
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
                let planner = planner.ok_or_else(|| {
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
                let mass_kg = layout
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
                    active_phase_name,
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
                *active_burn = Some(ActiveRcsBurn::new(plan));
            }
        }
    }
    Ok(resolved_delta_v_inertial_km_s)
}

/// Outcome of one armed truth-segment step.
enum ArmedSegmentOutcome {
    /// The tick finished: the pending truths and handoff `state` were
    /// updated in place (and any Abort-policy latching / forced-abort
    /// routing applied to the monitor and `forced_abort`).
    Continue,
    /// A Terminate-policy safety condition fired at `t_violation_s`; the
    /// refined event state was left in `state` and the caller records the
    /// terminal rows and stops the run with a `KozViolation`.
    Terminate {
        t_violation_s: f64,
        condition_id: String,
    },
}

/// One truth-segment step under a NONEMPTY armed safety snapshot (Finding 2,
/// lifted verbatim from the RPO run loop step (h) armed branch — exact M10
/// semantics; see the module header). Runs the frozen in-segment
/// falling-margin event with the tick-boundary BISECTION FALLBACK (when no
/// event hit but the min armed margin flipped from above 0 at the segment
/// start — evaluated on the POST-burn state — to at or below 0 at the new
/// boundary), then dispatches the fired condition's policy: Terminate
/// returns [`ArmedSegmentOutcome::Terminate`] with the refined event state
/// left in `state`; Abort latches the condition, sets `forced_abort` for
/// tick k+1, and COMPLETES the tick by re-propagating from `(t_e, y_e)` with
/// the event rebuilt over the remaining armed snapshot (frozen stitching
/// rule). On completion the pending truths and handoff `state` are updated
/// in place. The segment-start margin uses the SAME evaluator the event
/// probe and the fallback use, so the fallback bracket is consistent with
/// the state the segment integrates.
#[allow(clippy::too_many_arguments)]
fn step_truth_segment_armed(
    armed: Vec<(usize, PreparedSafetyCondition)>,
    dynamics: &RigidBodyDynamics,
    ephemeris: &dyn TargetEphemeris,
    monitor: &mut SafetyMonitor,
    state: &mut Vec<f64>,
    pending_truths: &mut Vec<AttitudeTruth>,
    forced_abort: &mut Option<String>,
    safety_events: &mut Vec<SafetyEventRecord>,
    t_eval: &[f64],
    t_k: f64,
    integrator: IntegratorConfig,
    event_options: &EventOptions,
    safety_event_options: &EventOptions,
    layout: RigidBodyLayout,
) -> LeibnizResult<ArmedSegmentOutcome> {
    let t_seg_end = *t_eval
        .last()
        .expect("build_segment_t_eval returns at least two rows");
    let mut snapshot = armed;
    let mut seg_start_t = t_k;
    let mut seg_start_state = state.clone();
    let mut seg_t_eval = t_eval.to_vec();
    let mut g_start = {
        let eval = build_safety_event_fn(snapshot.clone(), ephemeris, layout);
        eval(seg_start_t, &seg_start_state)?
    };
    loop {
        let margin_eval = build_safety_event_fn(snapshot.clone(), ephemeris, layout);
        // (1) Event-armed probe: the terminal falling-margin event refines
        // the first in-segment violation. With an event armed the integrator
        // returns per-step history (not the t_eval grid), so on a no-hit
        // outcome the rows come from the shared event-free pass below.
        let mut hit: Option<(f64, Vec<f64>)> = None;
        if !snapshot.is_empty() {
            let mut event_closure = build_safety_event_fn(snapshot.clone(), ephemeris, layout);
            let mut event = EventFn::Custom(&mut event_closure);
            let probe = propagate_segment(
                dynamics,
                &seg_start_state,
                &seg_t_eval,
                integrator,
                Some(&mut event),
                safety_event_options,
            )?;
            if probe.event_hit {
                let t_e = probe.event_time.ok_or_else(|| {
                    LeibnizError::validation(
                        "rpo simulation: safety event hit without a refined event time",
                    )
                })?;
                let y_e = probe.event_state.ok_or_else(|| {
                    LeibnizError::validation(
                        "rpo simulation: safety event hit without a refined event state",
                    )
                })?;
                hit = Some((t_e, y_e));
            }
        }
        if hit.is_none() {
            // (2) No event hit: the shared event-free step (Finding 3)
            // supplies the sub-grid rows AND the renormalized boundary state.
            // That boundary state feeds the bisection-fallback margin check
            // (the renormalization touches only the quaternion block, so the
            // translational-margin evaluator reads the same value) and,
            // absent a fallback crossing, the finished tick.
            let (next_truths, next_state) = step_event_free_segment(
                dynamics,
                &seg_start_state,
                &seg_t_eval,
                integrator,
                event_options,
                layout,
                None,
            )?;
            let g_end = if snapshot.is_empty() {
                None
            } else {
                Some(margin_eval(t_seg_end, &next_state)?)
            };
            // BISECTION FALLBACK trigger (frozen): the min armed margin
            // flipped from above 0 at the segment start to at or below 0 at
            // the new boundary with no event hit.
            if let Some(g_end) = g_end.filter(|g_end| g_start > 0.0 && *g_end <= 0.0) {
                // g(t) re-propagates from the segment-start state over
                // [seg_start_t, t] and evaluates the min armed margin on the
                // final state (xtol 1e-9 s, max_iter 80).
                let mut g = |t: f64| -> LeibnizResult<f64> {
                    let coast = propagate_segment(
                        dynamics,
                        &seg_start_state,
                        &[seg_start_t, t],
                        integrator,
                        None,
                        event_options,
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
                    dynamics,
                    &seg_start_state,
                    &[seg_start_t, t_e],
                    integrator,
                    None,
                    event_options,
                )?
                .final_state;
                hit = Some((t_e, y_e));
            } else {
                // No violation: finish the tick with the shared step's
                // results (the frozen stitching rule — pending truths from
                // the rows after the first, renormalized handoff state).
                *pending_truths = next_truths;
                *state = next_state;
                return Ok(ArmedSegmentOutcome::Continue);
            }
        }
        let Some((t_e, y_e)) = hit else {
            // Unreachable: every no-hit branch above either set `hit` or
            // returned.
            return Err(LeibnizError::validation(
                "rpo simulation: armed-segment loop lost its hit",
            ));
        };
        // Identify the fired condition: argmin margin over the armed
        // snapshot at (t_e, event_state).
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
                    "rpo simulation: safety event hit with an empty armed snapshot",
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
                // Terminal rows at t_e through the caller's terminal block.
                *state = y_e;
                renormalize_quat_block(state, layout)?;
                return Ok(ArmedSegmentOutcome::Terminate {
                    t_violation_s: t_e,
                    condition_id,
                });
            }
            ViolationPolicy::Log => {
                // Unreachable: is_armed() admits only Abort/Terminate
                // conditions into the snapshot.
                return Err(LeibnizError::validation(
                    "rpo simulation: a Log-policy safety condition can never \
                     arm an in-segment event",
                ));
            }
            ViolationPolicy::Abort => {
                // Latch the condition, force the abort for tick k + 1, and
                // COMPLETE the tick by re-propagating from (t_e, event_state)
                // with the event rebuilt over the remaining armed snapshot
                // (frozen stitching rule).
                monitor.latch(fired_index);
                if forced_abort.is_none() {
                    *forced_abort = Some(condition_id);
                }
                if t_seg_end - t_e <= 1.0e-12 {
                    // Degenerate: the violation refined to the tick boundary
                    // itself; the tick is already complete at the event
                    // state.
                    pending_truths.clear();
                    pending_truths.push(decode_truth(layout, &y_e, t_seg_end, None)?);
                    *state = y_e;
                    renormalize_quat_block(state, layout)?;
                    return Ok(ArmedSegmentOutcome::Continue);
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
                    let eval = build_safety_event_fn(snapshot.clone(), ephemeris, layout);
                    eval(seg_start_t, &seg_start_state)?
                };
            }
        }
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
