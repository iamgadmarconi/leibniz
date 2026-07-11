//! Closed-loop RPO flight-software runtime (K4 pure-FSW strategy).
//!
//! K4 cutover: the RPO component no longer owns any truth. [`RpoFswRuntime`]
//! is a pure flight-software strategy — it holds the assembled chaser
//! [`FswPipeline`] plus the RPO guidance stack (phase sequencer,
//! translational guidance, burn executor, relative navigation, safety
//! monitor, capture detector), reads kernel truth (the authoritative chaser
//! `ObjectState` at the tick boundary and the latest dense
//! `TrajectoryInterval`), runs one pipeline tick, and stages actuator +
//! translational commands and telemetry. There is NO owned chaser dynamics,
//! integrator, or truth-state vector here; the single writer of truth is the
//! lane's dynamics component. The target ephemeris is ONLY the per-tick
//! cross-object trajectory-interval read
//! (`RpoComponent::target_ephemeris_from_context` →
//! [`RpoFswRuntime::set_target_ephemeris`]); a tick or finish without one is
//! a hard runtime error — there is no prepare-time whole-span target
//! propagation anymore.
//!
//! K5: FSW requests carry no truth seeds and no truth-segment integration
//! configuration; the lane dynamics component is the single writer of truth
//! and performs all truth integration.
//!
//! K6 (frozen convention 7): the component response
//! ([`RpoComponentRunResponse`]) carries FSW-derived telemetry, the burn
//! ledger, and the run outcome — never authoritative absolute state. The
//! terminal authoritative chaser state handed to [`RpoFswRuntime::finish`]
//! feeds only the derived terminal telemetry rows; it is not echoed back in
//! the response (the deleted `final_chaser_state_flat` field is a
//! compile-time guarantee), and the kernel `ObjectState`/`Trajectory` trace
//! is the only authoritative consumer surface. The
//! [`super::telemetry::RpoTelemetry`]
//! LVLH/inertial series are kept as derived relative-navigation telemetry,
//! reconstructed from truth for analysis — not an authoritative state
//! channel (DECIDED, frozen).
//!
//! # FROZEN per-tick order (violations are defects)
//!
//! For tick `k` at `t_k = t_start + k as f64 * dt` (multiplicative, never
//! accumulated — the same frozen formula as `build_segment_t_eval`):
//!
//! (a) Boundary truth decoded from the authoritative chaser `ObjectState` at
//!     `t_k` (PRE-burn, committed by the previous tick's Integrate phase or
//!     the kernel seed at tick 0). The FSW pending truths for the pipeline
//!     tick come from the latest committed `[t_{k-1}, t_k]` dense interval
//!     resampled on the frozen interior gyro sub-grid EXACTLY like
//!     `AocsFswRuntime` (staleness pin `interval.end_time_s == t_k`); tick 0
//!     senses the boundary truth only, and interior multiplicity 1 needs no
//!     interval (the boundary row IS the full sub-grid).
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
//! (e) Translational guidance command, then burn realization. The commanded
//!     delta-v computation is byte-identical to M9/M10: an `Impulse`
//!     resolves directly; a `VelocitySetpoint` resolves the corrective
//!     delta-v `v_setpoint - v_rel` as a `VelocityMatch` burn; `Coast` does
//!     nothing; either burn kind is SKIPPED (coasts) below `1e-15` km/s.
//!     K4: the resolved-delta-v path is the ONLY realization channel — the
//!     impulse executes against a SCRATCH copy of the boundary state (the
//!     chaser flat state is never mutated) and the kernel realizes the burn
//!     from the staged resolved inertial delta-v
//!     (`TranslationalCommandSample` → `apply_inertial_delta_v` in the lane
//!     dynamics component). `RcsFinite` keeps the SAME commanded delta-v
//!     (same 1e-15 coast floor), the frozen LVLH-to-inertial transpose
//!     conversion, the plan through the TRUE boundary attitude and the LIVE
//!     boundary mass, its own COMMANDED-delta-v ledger entry, and the
//!     frozen PREEMPTION rules: a new nonnull `Impulse` REPLACES an active
//!     burn; a `VelocitySetpoint` correction DEFERS to one.
//! (f) The per-tick RPO guidance-target slot is set from the target sample
//!     and the pipeline ticks on the PRE-burn pending truths (the attitude
//!     FSW never sees the instantaneous delta-v; it re-synchronizes from
//!     the next tick's kernel truth).
//! (F2) Active finite burn: its per-tick throttles OVERWRITE the FSW RCS
//!     throttles (REPLACE, frozen — a translational burn suppresses FSW
//!     RCS desaturation for its ticks), the burn advances one tick, and a
//!     finished burn is dropped.
//! (g) Recorders: the adcs telemetry row (boundary truth + tick output),
//!     the navigation row + events, and the RPO row (PRE-burn relative
//!     estimate, active phase, target/chaser inertial truth, plus the M10
//!     port / passive-margin / safety-margin channels).
//!
//! # Located safety events (K4, frozen convention 6)
//!
//! In-segment armed-safety refinement moved into the lane dynamics
//! component's event dispatcher. The RPO component publishes the per-tick
//! armed condition indices
//! ([`RpoFswRuntime::armed_safety_condition_indices`] →
//! `EventArmingSample`, published only on advanced ticks so an early
//! outcome naturally disarms) and observes dynamics-located events at the
//! NEXT tick boundary ([`RpoFswRuntime::observe_located_safety_events`]),
//! in order: each sample appends an `ArmedEventHit` safety record; a
//! Terminate-policy hit latches the early
//! `KozViolation { condition_id, t_violation_s: t_e }` outcome and stores
//! the quaternion-block-renormalized refined event state as the terminal
//! truth override, so `finish` records the terminal rows AT `t_e` on the
//! refined event state (preserving the M10 pin that the terminal truth
//! range sits on the KOZ sphere); an Abort-policy hit latches the condition
//! in the monitor and sets the forced abort consumed by the next tick's
//! step (d) (first-wins routing, frozen). Events located during the FINAL
//! tick's segment are consumed by the component's finalize path before
//! `finish`, preserving outcome parity for a final-segment hit.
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
//! (`target.mu_km3_s2`) drives the CW guidance model's mean motion and the
//! passive safety screening only (the frozen single-mu decision); post-K4
//! target and chaser truth propagation are lane dynamics properties, not
//! request knowledge.

use super::{
    super::{
        burns::{BurnExecutor, BurnKind, lvlh_to_inertial_dv},
        cw::CwModel,
        docking::CaptureDetector,
        events::{LocatedSafetyEvent, SafetyEventKind, SafetyEventRecord},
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
        target_ephemeris::TargetEphemeris,
    },
    request::{RpoComponentRunRequest, RpoTargetAttitudeProvenance},
    telemetry::{
        PassiveAbortMarginSample, RpoComponentRunResponse, RpoRunOutcome, RpoSampleExtras,
        RpoTelemetryRecorder,
    },
};
use crate::{
    adcs::{
        FswPipeline, GuidanceModeConfig, ModeManager, ModeTimeline, ModeTimelineEntry,
        RpoGuidanceTarget, SlewConfig, TargetPortGeometry,
        estimation::AttitudeTruth,
        simulation::{
            AocsTelemetryRecorder, FswTrajectoryInterval, NavTelemetryRecorder,
            SensorTelemetryRecorder, build_allocator_chain, build_fsw_pipeline,
            build_segment_t_eval, decode_truth, record_nav_tick, renormalize_quat_block,
        },
    },
    dynamics::attitude::ActuatorCommands,
    math::numerics::math::{dot3, norm3, sub3},
    mission::spacecraft::DockingPort,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
};

/// Absolute tolerance for matching a kernel-supplied truth sample to the
/// runtime's expected tick time (frozen `ClockPlan::ENDPOINT_TOL_S`).
const RPO_AUTHORITATIVE_STATE_TIME_TOL_S: f64 = 1.0e-9;

/// Minimum commanded burn magnitude, km/s (matches the burn executor's
/// null-burn floor): `Impulse` and `VelocitySetpoint` corrections below
/// this are skipped instead of executed (the burn executor rejects null
/// burns; a numerically-zero command must coast, not error the run).
const MIN_COMMAND_DV_KM_S: f64 = 1e-15;

/// Prepared (compiled) closed-loop RPO component run. Internal representation
/// is owned by the RPO component kernel.
///
/// K4: pure FSW — the chaser FSW pipeline plus the RPO guidance stack. No
/// chaser truth dynamics, no initial truth state, and no target ephemeris
/// (the target is a per-tick cross-object read set on the runtime).
pub struct PreparedRpoComponentRun {
    /// Provenance of the target attitude/rate policy selected by the request.
    target_attitude_provenance: RpoTargetAttitudeProvenance,
    /// Assembled chaser FSW pipeline.
    pipeline: FswPipeline,
    /// Chaser rigid-body layout (always coupled).
    layout: RigidBodyLayout,
    /// Tick-driven RPO phase sequencer.
    sequencer: RpoSequencer,
    /// Burn executor plus commanded-delta-v ledger.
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
    /// Simulation start time, seconds.
    t_start_s: f64,
    /// Control tick length, seconds.
    control_dt_s: f64,
    /// Number of control ticks.
    tick_count: usize,
    /// Interior gyro multiplicity `m` (truth sub-samples per control tick;
    /// 1 when no gyros).
    interior_multiplicity: usize,
    /// Whether the chaser actuator suite declares magnetorquers (fixes the
    /// commanded-dipole telemetry channel's presence mode — construction
    /// truth, never inferred from tick evidence; a zero-tick terminal row
    /// still records the channel when true).
    has_mtq: bool,
    /// Master determinism seed.
    seed: u64,
}

impl PreparedRpoComponentRun {
    /// Interior gyro cadence compiled into this immutable execution plan.
    pub(crate) const fn interior_multiplicity(&self) -> usize {
        self.interior_multiplicity
    }
}

/// Pure-FSW runtime for one prepared RPO lane (K4).
///
/// The service owns validation and preparation; this type owns the mutable
/// run-loop state so the simulation kernel can prepare RPO once and execute
/// it through the same response contract. The runtime never integrates or
/// mutates chaser truth — it decodes the kernel-published boundary state,
/// runs the FSW stack, and remembers the commands/telemetry to stage.
pub struct RpoFswRuntime {
    /// Per-tick target ephemeris (set from the cross-object trajectory
    /// interval read before each advance; `None` until the first tick).
    ephemeris: Option<Box<dyn TargetEphemeris>>,
    target_attitude_provenance: RpoTargetAttitudeProvenance,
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
    t_start: f64,
    dt: f64,
    interior_multiplicity: usize,
    seed: u64,
    recorder: AocsTelemetryRecorder,
    nav_recorder: NavTelemetryRecorder,
    sensor_recorder: SensorTelemetryRecorder,
    rpo_recorder: RpoTelemetryRecorder,
    transitions: Vec<PhaseTransitionRecord>,
    safety_events: Vec<SafetyEventRecord>,
    active_phase: usize,
    active_phase_name: String,
    phase_entry_t_s: f64,
    /// Latched early terminal outcome `(t, outcome)`.
    early: Option<(f64, RpoRunOutcome)>,
    /// Terminal truth override for a Terminate-policy located event: the
    /// quaternion-block-renormalized refined event state at `t_e`, so the
    /// terminal rows are recorded ON the refined event state.
    terminal_override_state: Option<Vec<f64>>,
    /// Copy of the most recent boundary authoritative state (the terminal
    /// truth for a tick-boundary early outcome at `t_k`).
    boundary_state_flat: Vec<f64>,
    forced_abort: Option<String>,
    active_burn: Option<ActiveRcsBurn>,
    prev_passive_margin: Option<f64>,
    last_translational_command: Option<TranslationalCommand>,
    last_resolved_delta_v_inertial_km_s: Option<[f64; 3]>,
    last_actuator_commands: Option<ActuatorCommands>,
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
    /// (frozen order: CW mean motion, FSW pipeline, sequencer / executor /
    /// navigation / initial-phase guidance, M10 seams).
    ///
    /// K4: no truth is built here. The target ephemeris is a per-tick
    /// cross-object read; the chaser initial state is the kernel-seeded
    /// lane `ObjectState`. K5: the request carries no truth-segment
    /// integration configuration at all — truth integration is a lane
    /// dynamics property.
    pub fn prepare(
        validated: Validated<RpoComponentRunRequest>,
    ) -> LeibnizResult<PreparedRpoComponentRun> {
        let request = validated.into_inner();
        let fsw = request.fsw_control_spec()?;
        let target_attitude_provenance = request.target.attitude_provenance();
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

        // (2) FSW pipeline: identical assembly to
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
            fsw.slew.clone(),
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
            fsw.cmg_allocator.as_ref(),
            fsw.allocator.clone(),
            fsw.momentum_manager
                .as_ref()
                .and_then(|m| m.rcs.as_ref())
                .is_some(),
            request.chaser.rigid_body.mass_properties.com_offset_b_m(),
        )?;
        let has_mtq = !actuators.magnetorquers.is_empty();
        let pipeline = build_fsw_pipeline(&fsw, actuators, mode_manager, allocator)?;

        // (3) Sequencer, burn executor, relative navigation, and the initial
        // phase's translational guidance (activation anchored at t_start
        // with the request's LVLH relative state — the anchor comes straight
        // from the request; no inertial chaser realization is needed).
        let sequencer = RpoSequencer::new(request.phases.clone(), request.abort.clone())?;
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

        // (4) M10 seams: the safety monitor (skipped for the empty default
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

        let interior_multiplicity = fsw.cadence().interior_multiplicity();

        Ok(PreparedRpoComponentRun {
            target_attitude_provenance,
            pipeline,
            layout,
            sequencer,
            executor,
            navigation,
            cw,
            guidance,
            slew: fsw.slew,
            dv_budget_km_s: request.abort.dv_budget_km_s,
            safety: request.safety,
            monitor,
            capture,
            planner,
            burn_model: request.burn_model,
            t_start_s: request.t_start_s,
            control_dt_s: request.control_dt_s,
            tick_count: request.tick_count,
            interior_multiplicity,
            has_mtq,
            seed: request.seed,
        })
    }
}

impl RpoFswRuntime {
    /// Create a pure-FSW RPO runtime from a prepared component run.
    pub fn new(prepared: PreparedRpoComponentRun) -> LeibnizResult<Self> {
        let PreparedRpoComponentRun {
            target_attitude_provenance,
            mut pipeline,
            layout,
            mut sequencer,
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
            t_start_s,
            control_dt_s,
            tick_count,
            interior_multiplicity,
            has_mtq,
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
        sequencer.initialize(t_start_s)?;
        // Raw-sensor recorder over the assembled pipeline's channels — the
        // SAME seam as the ADCS component runtime (`AocsFswRuntime::new`),
        // so due-tick grids, `valid`, and hold semantics are identical.
        let sensor_recorder =
            SensorTelemetryRecorder::new(pipeline.sensor_channel_summaries(), tick_count);
        let active_phase_name = sequencer.phases()[0].name.clone();

        Ok(Self {
            ephemeris: None,
            target_attitude_provenance,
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
            t_start: t_start_s,
            dt: control_dt_s,
            interior_multiplicity,
            seed,
            recorder: AocsTelemetryRecorder::new(wheel_count, has_mtq, tick_count + 1),
            nav_recorder: NavTelemetryRecorder::new(tick_count),
            sensor_recorder,
            rpo_recorder: RpoTelemetryRecorder::new(tick_count + 1, safety_condition_ids),
            transitions: Vec::new(),
            safety_events: Vec::new(),
            active_phase: 0,
            active_phase_name,
            phase_entry_t_s: t_start_s,
            early: None,
            terminal_override_state: None,
            boundary_state_flat: Vec::new(),
            forced_abort: None,
            active_burn: None,
            prev_passive_margin: None,
            last_translational_command: None,
            last_resolved_delta_v_inertial_km_s: None,
            last_actuator_commands: None,
        })
    }

    /// Replace the target ephemeris used by subsequent RPO tick/finalization
    /// queries (the per-tick cross-object trajectory-interval read).
    pub fn set_target_ephemeris(&mut self, ephemeris: Box<dyn TargetEphemeris>) {
        self.ephemeris = Some(ephemeris);
    }

    /// Observe dynamics-located armed-safety events, in append order (the
    /// component keeps the consumed-count cursor).
    ///
    /// Each sample appends an `ArmedEventHit` record. A Terminate-policy hit
    /// latches the early `KozViolation` outcome at the refined event time and
    /// stores the quaternion-block-renormalized event state as the terminal
    /// truth override (remaining samples are ignored — the run is over). An
    /// Abort-policy hit latches the condition in the monitor and sets the
    /// forced abort consumed by the next tick's step (d) (first-wins routing,
    /// frozen).
    pub fn observe_located_safety_events<'a>(
        &mut self,
        events: impl IntoIterator<Item = LocatedSafetyEvent<'a>>,
    ) -> LeibnizResult<()> {
        for event in events {
            if self.early.is_some() {
                break;
            }
            let time_s = event.time_s();
            let event_index = event.event_index();
            let event_id = event.event_id();
            let value = event.value();
            let state_flat = event.state_flat();
            if !time_s.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "rpo runtime observed a located safety event with non-finite time {}",
                    time_s,
                )));
            }
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "rpo runtime observed located safety event '{}' with non-finite margin {}",
                    event_id, value,
                )));
            }
            if state_flat.len() != self.layout.dim() {
                return Err(LeibnizError::validation(format!(
                    "rpo runtime observed located safety event '{}' with state length {}, expected {}",
                    event_id,
                    state_flat.len(),
                    self.layout.dim(),
                )));
            }
            if state_flat.iter().any(|value| !value.is_finite()) {
                return Err(LeibnizError::validation(format!(
                    "rpo runtime observed located safety event '{}' with a non-finite state",
                    event_id,
                )));
            }
            if event_index >= self.safety.conditions.len() {
                return Err(LeibnizError::runtime(format!(
                    "rpo runtime observed located safety event '{}' with condition \
                     index {} outside the {} declared safety conditions",
                    event_id,
                    event_index,
                    self.safety.conditions.len(),
                )));
            }
            let (condition_id, policy) = {
                let monitor = self.monitor.as_ref().ok_or_else(|| {
                    LeibnizError::runtime(
                        "rpo runtime observed a located safety event without a \
                         safety monitor",
                    )
                })?;
                (
                    monitor.condition_id(event_index),
                    monitor.policy(event_index),
                )
            };
            if event_id != condition_id {
                return Err(LeibnizError::validation(format!(
                    "rpo runtime observed located safety event id '{}' for condition index {}, expected '{}'",
                    event_id, event_index, condition_id,
                )));
            }
            if policy == ViolationPolicy::Log {
                return Err(LeibnizError::validation(
                    "rpo simulation: a Log-policy safety condition can never arm an in-segment event",
                ));
            }

            // Prepare every fallible routing artifact before mutating event
            // telemetry, monitor latches, or terminal/abort state.
            let terminal_override = if policy == ViolationPolicy::Terminate {
                let mut terminal = state_flat.to_vec();
                renormalize_quat_block(&mut terminal, self.layout)?;
                Some(terminal)
            } else {
                None
            };
            self.safety_events.push(SafetyEventRecord {
                t_s: time_s,
                condition_index: event_index,
                condition_id: condition_id.clone(),
                margin: value,
                policy,
                kind: SafetyEventKind::ArmedEventHit,
            });
            match policy {
                ViolationPolicy::Terminate => {
                    // Terminal rows at t_e on the refined event state (the
                    // renormalization touches only the quaternion block, so
                    // the translational terminal range is the refined value).
                    self.terminal_override_state = terminal_override;
                    self.early = Some((
                        time_s,
                        RpoRunOutcome::KozViolation {
                            condition_id,
                            t_violation_s: time_s,
                        },
                    ));
                }
                ViolationPolicy::Abort => {
                    if let Some(monitor) = self.monitor.as_mut() {
                        monitor.latch(event_index);
                    }
                    if self.forced_abort.is_none() {
                        self.forced_abort = Some(condition_id);
                    }
                }
                ViolationPolicy::Log => unreachable!("Log policy rejected before commit"),
            }
        }
        Ok(())
    }

    /// Indices of the safety conditions armed AFTER the just-completed tick
    /// (empty when no monitor is configured). Published as the per-tick
    /// `EventArmingSample` the lane dynamics component arms its in-segment
    /// events from.
    pub fn armed_safety_condition_indices(&self) -> Vec<usize> {
        self.monitor
            .as_ref()
            .map(SafetyMonitor::armed_indices)
            .unwrap_or_default()
    }

    /// Advance one control tick against kernel-published truth.
    ///
    /// `object_state_flat` / `time_s` are the authoritative chaser
    /// `ObjectState` at the tick boundary `t_k` (committed by the previous
    /// tick's Integrate phase, or the kernel seed at tick 0).
    /// `latest_interval` is the latest committed dense trajectory interval,
    /// required for tick `k > 0` with an interior sub-grid (it is the
    /// `[t_{k-1}, t_k]` interval the previous tick integrated). Returns
    /// `false` when a terminal outcome is already latched or latches during
    /// this tick. Tick identity comes from the kernel scheduler; this runtime
    /// owns no shadow tick index.
    pub fn advance_tick(
        &mut self,
        tick_index: usize,
        tick_time_s: f64,
        object_state_flat: &[f64],
        time_s: f64,
        latest_interval: Option<&FswTrajectoryInterval<'_>>,
    ) -> LeibnizResult<bool> {
        if self.early.is_some() {
            return Ok(false);
        }

        // (a) Multiplicative tick time (determinism contract), the boundary
        // authoritative state, and the PRE-burn pending truths for the FSW
        // pipeline tick.
        let k = tick_index;
        let t_k = tick_time_s;
        let anchored_time_s = self.t_start + k as f64 * self.dt;
        if (t_k - anchored_time_s).abs() > RPO_AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "rpo runtime received scheduler tick {k} at {t_k} s, expected anchored time {anchored_time_s} s",
            )));
        }
        if (time_s - t_k).abs() > RPO_AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "rpo runtime expected authoritative object state at tick {k} time {t_k} s, got {time_s} s",
            )));
        }
        self.boundary_state_flat.clear();
        self.boundary_state_flat
            .extend_from_slice(object_state_flat);

        // Boundary truth ALWAYS decodes from the authoritative object state
        // at t_k (the state the kernel realizes burns against); the interval
        // rows below feed only the FSW pipeline's sub-tick sensing.
        let boundary = decode_truth(self.layout, object_state_flat, t_k, None)?;
        let pending_truths = if k == 0 || self.interior_multiplicity == 1 {
            // Tick 0 senses exactly the seeded object state at t_start;
            // interior multiplicity 1 senses exactly the boundary truth (the
            // two-point grid's only row past the previous boundary).
            vec![boundary.clone()]
        } else {
            // Tick k > 0 senses the interior gyro sub-grid of segment k - 1
            // plus the boundary truth at t_k, sampled from the latest
            // [t_{k-1}, t_k] dense interval — M5 sub-tick sensing under
            // kernel truth, exactly like AocsFswRuntime.
            let interval = latest_interval.ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "rpo runtime requires the latest trajectory interval at tick {k} (t={t_k} s) but none was published",
                ))
            })?;
            if !interval.end_time_s().is_finite()
                || (interval.end_time_s() - t_k).abs() > RPO_AUTHORITATIVE_STATE_TIME_TOL_S
            {
                return Err(LeibnizError::runtime(format!(
                    "rpo runtime trajectory interval is stale at tick {k}: interval end time {} s, tick time {t_k} s",
                    interval.end_time_s(),
                )));
            }
            let t_eval =
                build_segment_t_eval(self.t_start, self.dt, k - 1, self.interior_multiplicity);
            let sampled = interval.trajectory().sample_at(&t_eval)?;
            let dim = self.layout.dim();
            let states_flat = sampled.states_flat();
            let times = sampled.times();
            if times.len() != t_eval.len() || states_flat.len() != t_eval.len() * dim {
                return Err(LeibnizError::runtime(format!(
                    "rpo runtime interval resample at tick {k} returned {} rows, expected {} (the full interior sub-sample grid must be evaluated)",
                    times.len(),
                    t_eval.len(),
                )));
            }
            let mut pending = Vec::with_capacity(t_eval.len().saturating_sub(1));
            for j in 1..t_eval.len() {
                let row = &states_flat[j * dim..(j + 1) * dim];
                pending.push(decode_truth(self.layout, row, times[j], None)?);
            }
            pending
        };

        // (b) Target sample at t_k from the per-tick cross-object ephemeris.
        let ephemeris = self.ephemeris.as_deref().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "rpo runtime has no target ephemeris at tick {k} (t={t_k} s); the \
                 target trajectory-interval read must set one before each tick",
            ))
        })?;
        let (target_r, target_v) = ephemeris.state_at(t_k)?;
        let target_q = ephemeris.attitude_at(t_k)?;
        let target_w = ephemeris.angular_rate_at(t_k)?;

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
            let boundary_step = monitor.boundary_step(t_k, rel_truth)?;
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
        let mut passive_margin_sample: Option<PassiveAbortMarginSample> = None;
        if let (Some(config), Some(monitor_ref)) =
            (self.safety.passive_abort.as_ref(), self.monitor.as_ref())
        {
            let margin = passive_abort_min_margin(&self.cw, &rel, monitor_ref, config)?;
            passive_margin_sample = Some(match margin {
                Some(value) => PassiveAbortMarginSample::Evaluated(value),
                None => PassiveAbortMarginSample::NoActiveKeepOutZone,
            });
            let crossed = margin.is_some_and(|value| {
                value <= 0.0 && self.prev_passive_margin.is_none_or(|prev| prev > 0.0)
            });
            self.prev_passive_margin = margin;
            if let Some(margin) = margin.filter(|_| crossed) {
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

        // (e) Translational guidance command and burn realization (the
        // resolved delta-v is the ONLY realization channel — the chaser
        // flat state is never mutated here).
        let command = self.guidance.command(&TranslationalGuidanceContext {
            t_s: t_k,
            phase_elapsed_s: t_k - self.phase_entry_t_s,
            control_dt_s: self.dt,
            relative: &rel,
        })?;
        let resolved_delta_v_inertial_km_s = execute_translational_command(
            command,
            &self.burn_model,
            self.planner.as_ref(),
            &mut self.executor,
            &mut self.active_burn,
            &self.boundary_state_flat,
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
        let docking_port = self
            .ephemeris
            .as_deref()
            .and_then(|ephemeris| ephemeris.docking_port());
        self.pipeline.set_guidance_target(Some(guidance_target(
            target_r,
            target_v,
            target_q,
            target_w,
            docking_port,
        )));
        let mut tick_output = self.pipeline.tick(&pending_truths, self.dt)?;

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
        // events, raw sensor rows (the same seam as the ADCS component
        // runtime), and the RPO row.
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
        self.sensor_recorder
            .record_tick(t_k, &tick_output.sensor_samples)?;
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

        Ok(true)
    }

    /// Whether a terminal domain outcome has latched.
    pub(crate) fn terminal_outcome_latched(&self) -> bool {
        self.early.is_some()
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
    /// runtime samples per control tick (1 means no sub-grid).
    /// Finish after all ticks or after an early terminal outcome and emit the
    /// frozen RPO response.
    ///
    /// `terminal_state_flat` / `time_s` are the terminal authoritative chaser
    /// `ObjectState` from the kernel store (at `t_final`); on an early outcome
    /// they are ignored in favor of the stored `(t_e, refined event state)` /
    /// `(t_k, last boundary state)` terminal truth. Any final-segment located
    /// events must be observed (`observe_located_safety_events`) BEFORE
    /// calling finish so a final-tick armed hit keeps outcome parity.
    ///
    /// K6 (frozen convention 7): the terminal truth is consumed here only to
    /// derive the terminal telemetry rows (RPO/ADCS/nav recorders); the
    /// response never carries the authoritative absolute state itself.
    pub fn finish(
        mut self,
        terminal_state_flat: &[f64],
        time_s: f64,
    ) -> LeibnizResult<RpoComponentRunResponse> {
        let (t_final_s, outcome, terminal_state) = match self.early.take() {
            Some((t_early_s, outcome)) => {
                let state = match self.terminal_override_state.take() {
                    Some(override_state) => override_state,
                    None => std::mem::take(&mut self.boundary_state_flat),
                };
                (t_early_s, outcome, state)
            }
            None => (
                time_s,
                RpoRunOutcome::SpanComplete,
                terminal_state_flat.to_vec(),
            ),
        };

        // Terminal (span exhausted, sequence complete, aborted, captured,
        // or safety-terminated): decode the terminal truth, re-sample the
        // target, refresh the guidance-target slot, and record the terminal
        // rows.
        let ephemeris = self.ephemeris.as_deref().ok_or_else(|| {
            LeibnizError::runtime(
                "rpo runtime finish requires a target ephemeris; the target \
                 trajectory-interval read never set one",
            )
        })?;
        let terminal_truth = decode_truth(self.layout, &terminal_state, t_final_s, None)?;
        let (target_r, target_v) = ephemeris.state_at(t_final_s)?;
        let target_q = ephemeris.attitude_at(t_final_s)?;
        let target_w = ephemeris.angular_rate_at(t_final_s)?;
        let rel_final =
            self.navigation
                .estimate(&terminal_truth, target_r, target_v, target_q, target_w)?;
        self.pipeline.set_guidance_target(Some(guidance_target(
            target_r,
            target_v,
            target_q,
            target_w,
            ephemeris.docking_port(),
        )));
        if self.last_actuator_commands.is_none() {
            // The terminal outcome latched AT tick 0 (a Terminate-policy
            // safety condition, capture criterion, or sequencer exit already
            // satisfied at the start epoch): the FSW pipeline never ticked,
            // so there is no active guidance mode to evaluate and no held
            // command to repeat. Resolve the timeline at t_final (a first
            // activation) and record a zero-command terminal row.
            let terminal_reference = self.pipeline.initial_terminal_reference(&terminal_truth)?;
            self.recorder.record_terminal_without_ticks(
                t_final_s,
                terminal_truth.q_bi,
                terminal_truth.omega_b_rad_s,
                &terminal_truth.wheel_momenta_nms,
                &terminal_reference,
            )?;
        } else {
            let terminal_reference = self.pipeline.terminal_reference(&terminal_truth)?;
            self.recorder.record_terminal(
                t_final_s,
                terminal_truth.q_bi,
                terminal_truth.omega_b_rad_s,
                &terminal_truth.wheel_momenta_nms,
                &terminal_reference,
            )?;
        }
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
                (Some(config), Some(monitor)) => {
                    let margin = passive_abort_min_margin(&self.cw, &rel_final, monitor, config)?;
                    Some(match margin {
                        Some(value) => PassiveAbortMarginSample::Evaluated(value),
                        None => PassiveAbortMarginSample::NoActiveKeepOutZone,
                    })
                }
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
                    .collect::<LeibnizResult<Vec<_>>>()?,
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
        let sensors = self.sensor_recorder.finish()?;
        let total_dv_km_s = self.executor.total_dv_km_s();
        let burns = self.executor.into_records();

        Ok(RpoComponentRunResponse {
            target_attitude_provenance: self.target_attitude_provenance,
            telemetry,
            adcs,
            nav,
            sensors,
            burns,
            transitions: self.transitions,
            safety_events: self.safety_events,
            capture: self.capture.map(|context| context.detector.summary()),
            outcome,
            total_dv_km_s,
            t_final_s,
            seed: self.seed,
        })
    }
}

/// Execute the per-tick translational guidance command under the active
/// burn model (Finding 2 — exact M9/M10 commanded-delta-v semantics; see
/// the module header). K4: the chaser flat state is NEVER mutated —
/// `Impulsive` burns execute against a SCRATCH copy of the boundary state
/// purely to resolve the inertial delta-v and feed the commanded-delta-v
/// ledger; the kernel realizes the burn from the staged resolved delta-v
/// (`apply_inertial_delta_v` in the lane dynamics component). `RcsFinite`
/// burns plan the SAME commanded delta-v through the TRUE boundary attitude
/// and the LIVE boundary mass, ledger the commanded delta-v, and set the
/// active burn. A nonnull `Impulse` PREEMPTS an active burn; a
/// `VelocitySetpoint` correction DEFERS to one. Commands below
/// `MIN_COMMAND_DV_KM_S` coast.
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
fn execute_translational_command(
    command: TranslationalCommand,
    burn_model: &RpoBurnModelConfig,
    planner: Option<&RcsFiniteBurnPlanner>,
    executor: &mut BurnExecutor,
    active_burn: &mut Option<ActiveRcsBurn>,
    state: &[f64],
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
                    let mut scratch = state.to_vec();
                    let record = executor.execute(
                        t_k,
                        active_phase,
                        active_phase_name,
                        BurnKind::Impulse,
                        dv_lvlh_km_s,
                        target_r,
                        target_v,
                        layout,
                        &mut scratch,
                    )?;
                    resolved_delta_v_inertial_km_s = Some(record.dv_inertial_km_s);
                }
            }
            TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } => {
                let dv = sub3(v_lvlh_km_s, rel.velocity_lvlh_km_s);
                if norm3(dv) >= MIN_COMMAND_DV_KM_S {
                    let mut scratch = state.to_vec();
                    let record = executor.execute(
                        t_k,
                        active_phase,
                        active_phase_name,
                        BurnKind::VelocityMatch,
                        dv,
                        target_r,
                        target_v,
                        layout,
                        &mut scratch,
                    )?;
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
                let dv_inertial = lvlh_to_inertial_dv(target_r, target_v, dv_lvlh)?;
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
