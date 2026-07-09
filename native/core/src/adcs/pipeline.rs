//! FSW pipeline (M4/M5/M6): one control tick in the FROZEN order sense ->
//! estimate -> guide -> control -> momentum -> allocate (the momentum
//! stage is skipped — bit-identically — when no momentum manager is
//! configured).
//!
//! FROZEN cadence model (M5): every gyro shares one rate `m x` the control
//! rate (integer interior multiplicity `m` in `1..=100`); every non-gyro
//! sensor rate divides the control rate (integer divisor `d` in
//! `1..=1_000_000`). The truth samples handed to [`FswPipeline::tick`] are
//! the interior gyro sub-samples of one control tick plus the tick-boundary
//! sample; the service builds them on the exact grid
//! `t_kj = t_k + j as f64 * sub_dt` for `j = 1..m-1` with
//! `sub_dt = control_dt_s / m as f64`, and the boundary EXACTLY
//! `t_(k+1) = t_start + (k + 1) as f64 * dt` (never accumulated — the
//! formula is shared with `build_segment_t_eval` in
//! `simulation/service.rs`). Gyro-cadenced channels are due at EVERY truth
//! sub-sample; a divisor-`d` channel is due only at the tick-boundary
//! sample of ticks whose index is a multiple of `d` (tick 0 is due for
//! every `d`, so TRIAD can initialize at `t_start`). Due-ness is pure
//! INDEX arithmetic — no floating time comparisons.
//!
//! Determinism: all sensor noise comes from `SeededRng` substreams
//! (`math/rng.rs`); bit-identical replay is a test invariant. Each sensor
//! draws ONLY from its own named substream (see [`FswPipeline::new`]), so
//! adding, removing, or reordering one sensor — or a dropout that skips
//! draws — never perturbs any other sensor's noise sequence.

use std::sync::Arc;

use super::{
    allocation::{AllocationFeedback, AllocationResult, TorqueAllocator},
    control::{AttitudeController, ControlInputs, ControllerOutput, MomentumManager},
    estimation::{AttitudeEstimator, AttitudeTruth, EstimatorUpdateRecord, NavigationState},
    guidance::{AttitudeReference, GuidanceContext, ModeManager, RpoGuidanceTarget},
    sensors::{
        AocsEnvironment, AttitudeSensor, Measurement, MeasurementKind, SensorDropoutRecord,
        SensorKind, SensorTickSample,
    },
};
use crate::{
    analysis::adcs::{DesatEventRecord, ModeTransitionRecord},
    math::{numerics::quaternion::quat_rotate_inv, rng::SeededRng},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_positive_finite,
    },
};

/// Everything one FSW tick produced (recorded into telemetry).
#[derive(Debug, Clone)]
pub struct FswTickOutput {
    /// Navigation state estimate used this tick.
    pub nav: NavigationState,
    /// Attitude reference commanded this tick.
    pub reference: AttitudeReference,
    /// Identifier of the active guidance mode.
    pub active_mode: &'static str,
    /// Commanded body torque, N*m.
    pub torque_cmd_b_nm: [f64; 3],
    /// Commanded TOTAL body-frame magnetorquer dipole, A*m^2: the dipole
    /// component of the POST-momentum controller output (the exact request
    /// the MTQ allocator distributes). Zeros when the output carries no
    /// dipole this tick — mirroring `torque_cmd_b_nm`, which records zeros
    /// for a pure Dipole command.
    pub mtq_dipole_cmd_b_a_m2: [f64; 3],
    /// Allocation result (commands, achieved torque, saturation).
    pub allocation: AllocationResult,
    /// Mode transition that occurred this tick, if any.
    pub mode_transition: Option<ModeTransitionRecord>,
    /// Sensor dropouts this tick (scheduled samples the sensors did not
    /// produce), logged for navigation telemetry.
    pub dropouts: Vec<SensorDropoutRecord>,
    /// Raw per-sensor measurement outcomes this tick, in sensor declaration
    /// order: one entry per sensor DUE this tick, carrying the measurement
    /// of its LAST due truth sample (or `None` when that sample dropped
    /// out). Recorded at the point the FSW consumed the samples — the
    /// exported sensor telemetry mirrors what the estimator experienced.
    pub sensor_samples: Vec<SensorTickSample>,
    /// Estimator per-update diagnostics drained this tick.
    pub update_records: Vec<EstimatorUpdateRecord>,
    /// Momentum-manager desaturation events completed this tick (REUSED
    /// `crate::analysis::adcs` record type — single home). Empty when no
    /// momentum manager is configured or no window closed this tick.
    pub desat_events: Vec<DesatEventRecord>,
    /// True while a momentum-manager desaturation window is open this
    /// tick. Always false when no momentum manager is configured.
    pub desat_active: bool,
}

/// Absolute tolerance for the integer cadence checks: the rate ratio
/// `sample_rate_hz * control_dt_s` must sit within this tolerance of its
/// rounded interior multiplicity (gyro-style), or its reciprocal within
/// this tolerance of the rounded divisor (divisor-style).
const CADENCE_INTEGRALITY_TOL: f64 = 1.0e-6;

/// Maximum interior gyro multiplicity `m` (FROZEN cadence model: every
/// gyro shares one rate `m x` the control rate, integer `m` in `1..=100`).
const MAX_INTERIOR_MULTIPLICITY: f64 = 100.0;

/// Maximum cadence divisor `d` for slower-than-control sensors (FROZEN
/// cadence model: integer `d` in `1..=1_000_000`).
const MAX_CADENCE_DIVISOR: f64 = 1_000_000.0;

/// Per-channel sample cadence, derived once at pipeline assembly from
/// `sample_rate_hz()` (FROZEN cadence model; due-ness at tick time is pure
/// INDEX arithmetic — no floating time comparisons).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SensorCadence {
    /// Gyro-style: due at EVERY truth sub-sample handed to `tick` (rate is
    /// `m x` the control rate with interior multiplicity `m >= 2`).
    EverySubSample,
    /// Divisor-style: due ONLY at the tick-boundary (last) truth sample of
    /// ticks whose index is a multiple of `d`. Tick 0 is due for every
    /// `d`, so TRIAD can initialize at `t_start`.
    EveryDTicks(u64),
}

/// Classify one channel's cadence from its declared sample rate.
///
/// `r = sample_rate_hz * control_dt_s`. `r` within `1e-6` of an integer
/// `m >= 2` (at most 100) is gyro-style: due at every truth sub-sample,
/// and `m` is returned so the caller can enforce ONE interior sub-grid.
/// `r` within the same tolerance of exactly 1 is stored as divisor 1:
/// multiplicity 1 and divisor 1 describe the same schedule (due once per
/// tick), and the divisor form keeps a control-rate sensor (e.g. a 10 Hz
/// star tracker under 10 Hz ticks) due only at the tick boundary even when
/// a faster gyro adds interior sub-samples. Otherwise `1/r` must sit
/// within `1e-6` of an integer divisor `d` (at most 1_000_000).
fn classify_cadence(
    name: &str,
    sample_rate_hz: f64,
    control_dt_s: f64,
) -> LeibnizResult<(SensorCadence, Option<u32>)> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "fsw pipeline: sensor {name:?} sample_rate_hz must be a finite \
             positive number, got {sample_rate_hz}",
        )));
    }
    let ratio = sample_rate_hz * control_dt_s;
    if ratio >= 1.0 - CADENCE_INTEGRALITY_TOL {
        let multiplicity = ratio.round();
        if (ratio - multiplicity).abs() > CADENCE_INTEGRALITY_TOL {
            return Err(LeibnizError::validation(format!(
                "fsw pipeline: sensor {name:?} sample_rate_hz \
                 {sample_rate_hz} Hz is not an integer multiple of the \
                 control rate (rate * control_dt_s = {ratio} must be an \
                 integer within {CADENCE_INTEGRALITY_TOL:e})",
            )));
        }
        if multiplicity > MAX_INTERIOR_MULTIPLICITY {
            return Err(LeibnizError::validation(format!(
                "fsw pipeline: sensor {name:?} interior multiplicity \
                 {multiplicity} exceeds the supported maximum \
                 {MAX_INTERIOR_MULTIPLICITY}",
            )));
        }
        if multiplicity <= 1.0 {
            // Multiplicity 1 == divisor 1: due once per tick, at the
            // boundary sample only.
            Ok((SensorCadence::EveryDTicks(1), None))
        } else {
            Ok((SensorCadence::EverySubSample, Some(multiplicity as u32)))
        }
    } else {
        let inverse = 1.0 / ratio;
        let divisor = inverse.round();
        if (inverse - divisor).abs() > CADENCE_INTEGRALITY_TOL {
            return Err(LeibnizError::validation(format!(
                "fsw pipeline: sensor {name:?} sample_rate_hz \
                 {sample_rate_hz} Hz does not divide the control rate \
                 (1 / (rate * control_dt_s) = {inverse} must be an integer \
                 within {CADENCE_INTEGRALITY_TOL:e})",
            )));
        }
        if divisor > MAX_CADENCE_DIVISOR {
            return Err(LeibnizError::validation(format!(
                "fsw pipeline: sensor {name:?} cadence divisor {divisor} \
                 exceeds the supported maximum {MAX_CADENCE_DIVISOR}",
            )));
        }
        Ok((SensorCadence::EveryDTicks(divisor as u64), None))
    }
}

/// One attitude sensor paired with its private noise substream and its
/// derived cadence.
///
/// FROZEN determinism convention (per-sensor stream isolation, matching the
/// plan and `math/rng.rs`): the stream is
/// `SeededRng::substream(master_seed, "adcs.sensors.<name>")`, derived at
/// pipeline assembly. Sensors draw noise ONLY from this supplied stream.
struct SensorChannel {
    sensor: Box<dyn AttitudeSensor>,
    rng: SeededRng,
    cadence: SensorCadence,
}

/// Tick-driven FSW pipeline (Template Method: one pipeline; the M4 truth
/// loop and the future M6 coupled-truth loop are its two drivers). Internal
/// representation is owned by the adcs-simulation package.
pub struct FswPipeline {
    /// Attitude sensors sampled on their derived cadence, in declaration
    /// order, each with its own named noise substream.
    sensors: Vec<SensorChannel>,
    /// Attitude estimator (`PerfectNav` debug estimator or the M5 MEKF).
    estimator: Box<dyn AttitudeEstimator>,
    /// Guidance mode manager resolving the reference per tick.
    mode_manager: ModeManager,
    /// Attitude controller (reset on every mode transition).
    controller: Box<dyn AttitudeController>,
    /// Torque allocator mapping controller outputs onto actuator commands.
    allocator: Box<dyn TorqueAllocator>,
    /// Wheel momentum manager staging MTQ/RCS desaturation between the
    /// CONTROL and ALLOCATE stages; `None` runs the M5 pipeline
    /// bit-identically (no momentum stage).
    momentum: Option<MomentumManager>,
    /// Environmental references handed into every sensor sample.
    environment: Arc<dyn AocsEnvironment>,
    /// Index of the NEXT control tick (cadence state: divisor-`d` channels
    /// are due on ticks whose index is a multiple of `d`). Incremented per
    /// `tick`, reset to 0 by `initialize`.
    tick_index: u64,
    /// Per-tick RPO target slot (M9): threaded into the guidance context
    /// as `target: self.guidance_target.as_ref()`. Set ONLY by the RPO
    /// component lane via [`FswPipeline::set_guidance_target`]; always
    /// `None` in ADCS-only component runs (behavior with the slot unused is
    /// bit-identical — pure field threading).
    guidance_target: Option<RpoGuidanceTarget>,
}

impl FswPipeline {
    /// Assemble a pipeline from its five stages plus the master determinism
    /// seed.
    ///
    /// FROZEN determinism convention (the plan's per-sensor substream rule):
    /// each sensor gets its OWN noise stream, derived here as
    /// `SeededRng::substream(master_seed, "adcs.sensors.<name>")`, and draws
    /// noise ONLY from that stream (passed by reference into
    /// [`AttitudeSensor::sample`]). Per-sensor isolation keeps replays
    /// bit-identical across configurations: adding, removing, or reordering
    /// one sensor, or a dropout that skips draws, never perturbs any other
    /// sensor's noise sequence. Sensor names must therefore be unique;
    /// duplicates are rejected with a validation error.
    ///
    /// Cadence derivation (FROZEN, see [`classify_cadence`]): each
    /// channel's cadence comes from `sample_rate_hz() * control_dt_s` —
    /// gyro-style multiplicity `m` (due at every truth sub-sample) or
    /// divisor `d` (due at the boundary sample of every `d`-th tick).
    /// Non-integer ratios are rejected, and at most ONE distinct interior
    /// multiplicity may appear across gyro-cadenced channels (the service
    /// derives ONE interior sub-grid from the gyro rate).
    #[allow(clippy::too_many_arguments)] // House precedent: StarTrackerSpec::new.
    pub fn new(
        sensors: Vec<Box<dyn AttitudeSensor>>,
        estimator: Box<dyn AttitudeEstimator>,
        mode_manager: ModeManager,
        controller: Box<dyn AttitudeController>,
        allocator: Box<dyn TorqueAllocator>,
        momentum: Option<MomentumManager>,
        environment: Arc<dyn AocsEnvironment>,
        control_dt_s: f64,
        master_seed: u64,
    ) -> LeibnizResult<Self> {
        require_positive_finite(control_dt_s, "fsw pipeline control_dt_s")?;
        for (index, sensor) in sensors.iter().enumerate() {
            if sensors[..index]
                .iter()
                .any(|prior| prior.name() == sensor.name())
            {
                return Err(LeibnizError::validation(format!(
                    "fsw pipeline: duplicate sensor name {:?} — per-sensor \
                     noise substreams derive from the master seed by name, \
                     so sensor names must be unique",
                    sensor.name(),
                )));
            }
        }
        let mut interior_multiplicity: Option<(String, u32)> = None;
        let mut channels = Vec::with_capacity(sensors.len());
        for sensor in sensors {
            let (cadence, multiplicity) =
                classify_cadence(sensor.name(), sensor.sample_rate_hz(), control_dt_s)?;
            if let Some(m) = multiplicity {
                match &interior_multiplicity {
                    Some((first_name, first_m)) if *first_m != m => {
                        return Err(LeibnizError::validation(format!(
                            "fsw pipeline: sensor {:?} declares interior \
                             multiplicity {m} but sensor {first_name:?} \
                             already fixed it at {first_m}; every \
                             gyro-cadenced sensor must share one \
                             multiplicity (the pipeline is fed ONE interior \
                             sub-grid derived from the gyro rate)",
                            sensor.name(),
                        )));
                    }
                    None => {
                        interior_multiplicity = Some((sensor.name().to_string(), m));
                    }
                    Some(_) => {}
                }
            }
            let rng = SeededRng::substream(master_seed, &format!("adcs.sensors.{}", sensor.name()));
            channels.push(SensorChannel {
                sensor,
                rng,
                cadence,
            });
        }
        Ok(Self {
            sensors: channels,
            estimator,
            mode_manager,
            controller,
            allocator,
            momentum,
            environment,
            tick_index: 0,
            guidance_target: None,
        })
    }

    /// Initialize ALL stateful stages at the simulation start time: the mode
    /// manager forgets its active mode (so the next resolve is a first
    /// activation, never a spurious transition), the controller clears any
    /// internal state (integrators, filters), the estimator resets to
    /// `t_start_s`, the momentum manager (when configured) clears any open
    /// desaturation window WITHOUT emitting an event record, and the
    /// sensor cadence state (the tick index) rewinds to tick 0. A reused
    /// pipeline therefore carries no FSW state across a restart.
    ///
    /// NOTE: per-sensor INTERNAL state (e.g. the gyro's walked true bias)
    /// does NOT reset here — sensors expose no reset seam by design. A
    /// fresh run builds a fresh pipeline (the service does exactly that).
    pub fn initialize(&mut self, t_start_s: f64) -> LeibnizResult<()> {
        self.mode_manager.reset();
        self.controller.reset();
        if let Some(momentum) = &mut self.momentum {
            momentum.reset();
        }
        self.tick_index = 0;
        self.estimator.initialize(t_start_s)
    }

    /// Set (or clear) the per-tick RPO target slot threaded into the
    /// guidance context (M9). Called ONLY by the RPO component lane before
    /// each tick; ADCS-only component runs never call it, so the slot stays
    /// `None` there.
    pub(crate) fn set_guidance_target(&mut self, target: Option<RpoGuidanceTarget>) {
        self.guidance_target = target;
    }

    /// Replace the assembled guidance mode manager — the RPO phase-switch
    /// seam (M9): the RPO sequencer swaps the attitude mode manager on
    /// phase transitions. `adcs` never calls it.
    pub(crate) fn replace_mode_manager(&mut self, mode_manager: ModeManager) {
        self.mode_manager = mode_manager;
    }

    /// Reset the attitude controller's internal state (RPO phase-switch
    /// seam, M9: controller state never leaks across phase boundaries,
    /// mirroring the guidance-mode-transition reset).
    pub(crate) fn reset_controller(&mut self) {
        self.controller.reset();
    }

    /// Run one tick in the frozen order — the plan's
    /// sense-estimate-guide-control-allocate skeleton:
    ///
    /// 1.-2. SENSE and ESTIMATE, interleaved over the truth sub-samples
    ///    (FROZEN order). `truths` carries the truth samples of one control
    ///    tick — the interior gyro sub-samples plus the tick-boundary
    ///    sample, strictly increasing in time (see the module docs for the
    ///    exact grid formula). First `ingest_truth(last truth)` feeds the
    ///    explicit perfect-navigation debug channel (MEKF no-op). Then for
    ///    each truth sample in order: every DUE channel is sampled in
    ///    declaration order (each drawing from its own substream); a due
    ///    sample returning `None` is logged as a dropout; the FIRST
    ///    gyro-rate measurement at the sample drives
    ///    `propagate_to(t, Some(gyro))`; a sample without a gyro calls
    ///    `propagate_to(t, None)` ONLY at the last truth (sub-sample epochs
    ///    advance solely on gyro cadence); every other measurement is
    ///    queued. After the last truth the queued measurements are fused
    ///    via `update` in sensed order and the navigation state is read.
    /// 3. GUIDE: resolve the active mode's attitude reference at the LAST
    ///    truth; on a mode transition reset the controller (FROZEN:
    ///    controller state never leaks across mode boundaries).
    /// 4. CONTROL: compute the control command from the estimate and the
    ///    reference.
    /// 5. MOMENTUM: the momentum manager (when configured) stages MTQ/RCS
    ///    desaturation from the truth wheel momenta and the same body-frame
    ///    field handed to CONTROL, merging any desat dipole into the
    ///    controller output; skipped entirely when no manager is
    ///    configured (bit-identical M5 behavior).
    /// 6. ALLOCATE: map the (post-momentum) command onto actuator
    ///    commands, forwarding any RCS desaturation torque request through
    ///    the allocation feedback.
    pub fn tick(&mut self, truths: &[AttitudeTruth], dt_s: f64) -> LeibnizResult<FswTickOutput> {
        let truth = truths.last().ok_or_else(|| {
            LeibnizError::validation("fsw pipeline: tick requires at least one truth sample")
        })?;
        for pair in truths.windows(2) {
            if pair[1].t_s <= pair[0].t_s {
                return Err(LeibnizError::validation(format!(
                    "fsw pipeline: truth sample times must be strictly \
                     increasing, got {} s after {} s",
                    pair[1].t_s, pair[0].t_s,
                )));
            }
        }
        let tick_index = self.tick_index;
        self.tick_index += 1;

        // (1)+(2) SENSE + ESTIMATE interleaved. `ingest_truth` is the
        // explicit perfect-navigation debug channel; honest estimators
        // keep it a no-op. Each sensor draws from ITS OWN substream; the
        // first gyro-rate measurement per truth sample drives estimator
        // propagation, everything else is queued for the update pass.
        self.estimator.ingest_truth(truth);
        let last_sample_index = truths.len() - 1;
        let mut queued: Vec<Measurement> = Vec::with_capacity(self.sensors.len());
        let mut dropouts: Vec<SensorDropoutRecord> = Vec::new();
        // Per-channel raw-measurement outcome at the channel's LAST due
        // truth sample this tick: outer `None` = never due, `Some(None)` =
        // due but dropped out, `Some(Some(kind))` = measurement produced.
        // Later due samples overwrite earlier ones, so the recorded outcome
        // is the tick-boundary sample for every due channel.
        let mut tick_outcomes: Vec<Option<Option<MeasurementKind>>> =
            vec![None; self.sensors.len()];
        for (sample_index, sample_truth) in truths.iter().enumerate() {
            let is_boundary = sample_index == last_sample_index;
            let mut gyro: Option<Measurement> = None;
            for (channel_index, channel) in self.sensors.iter_mut().enumerate() {
                let due = match channel.cadence {
                    SensorCadence::EverySubSample => true,
                    // Due-ness is pure INDEX arithmetic (frozen): a
                    // divisor-d channel is due only at the tick-boundary
                    // sample of every d-th tick (tick 0 due for every d).
                    SensorCadence::EveryDTicks(d) => is_boundary && tick_index.is_multiple_of(d),
                };
                if !due {
                    continue;
                }
                match channel.sensor.sample(
                    sample_truth,
                    self.environment.as_ref(),
                    &mut channel.rng,
                ) {
                    Some(measurement) => {
                        tick_outcomes[channel_index] = Some(Some(measurement.kind.clone()));
                        if gyro.is_none() && measurement.kind.drives_propagation() {
                            gyro = Some(measurement);
                        } else {
                            queued.push(measurement);
                        }
                    }
                    None => {
                        tick_outcomes[channel_index] = Some(None);
                        dropouts.push(SensorDropoutRecord {
                            t_s: sample_truth.t_s,
                            sensor: channel.sensor.name().to_string(),
                        });
                    }
                }
            }
            if let Some(gyro) = &gyro {
                self.estimator.propagate_to(sample_truth.t_s, Some(gyro))?;
            } else if is_boundary {
                // No gyro at this sample: only the tick-boundary epoch
                // advances without one (sub-sample epochs advance solely
                // on gyro cadence).
                self.estimator.propagate_to(sample_truth.t_s, None)?;
            }
        }
        for measurement in &queued {
            self.estimator.update(measurement)?;
        }
        let update_records = self.estimator.drain_update_records();
        let nav = self.estimator.navigation_state()?;

        // Raw per-sensor telemetry: one record per DUE channel, declaration
        // order, carrying the boundary-sample outcome collected above.
        let sensor_samples: Vec<SensorTickSample> = self
            .sensors
            .iter()
            .zip(tick_outcomes)
            .filter_map(|(channel, outcome)| {
                outcome.map(|measurement| SensorTickSample {
                    sensor: channel.sensor.name().to_string(),
                    kind: channel.sensor.kind(),
                    measurement,
                })
            })
            .collect();

        // FSW-side environment channels (both computed from the ESTIMATED
        // attitude / the AOCS environment, never from raw truth attitude):
        // the sun direction for guidance and the body-frame magnetic field
        // for control and allocation.
        let sun_direction_i = self.environment.sun_direction_i(truth.t_s);
        let b_field_b_t = self
            .environment
            .b_field_i_t(truth.t_s, truth.position_i_km)
            .map(|b_i_t| quat_rotate_inv(nav.q_bi, b_i_t));

        // (3) GUIDE.
        let ctx = GuidanceContext {
            t_s: truth.t_s,
            nav: &nav,
            orbit_r_i_km: truth.position_i_km,
            orbit_v_i_km_s: truth.velocity_i_km_s,
            sun_direction_i,
            target: self.guidance_target.as_ref(),
        };
        let (reference, mode_transition) = self.mode_manager.resolve(&ctx)?;
        if mode_transition.is_some() {
            // FROZEN: controller state never leaks across mode boundaries.
            self.controller.reset();
        }
        let active_mode = self.mode_manager.active_mode_id().ok_or_else(|| {
            // Unreachable: resolve() just succeeded, so a mode is active.
            LeibnizError::validation(
                "fsw pipeline: no active guidance mode after a successful resolve",
            )
        })?;

        // (4) CONTROL.
        let output = self.controller.control(&ControlInputs {
            t_s: truth.t_s,
            dt_s,
            nav: &nav,
            reference: &reference,
            wheel_momenta_nms: &truth.wheel_momenta_nms,
            b_field_b_t,
        })?;
        // (5) MOMENTUM: stage MTQ/RCS desaturation between CONTROL and
        // ALLOCATE. Skipped — bit-identically — when no manager is
        // configured. The stage sees the TRUTH wheel momenta and the same
        // body-frame field handed to ControlInputs.
        let (output, rcs_torque_request_b_nm, desat_events, desat_active) = match &mut self.momentum
        {
            Some(momentum) => {
                let staged = momentum.stage(
                    truth.t_s,
                    dt_s,
                    &output,
                    &truth.wheel_momenta_nms,
                    b_field_b_t,
                )?;
                (
                    staged.output,
                    staged.rcs_torque_b_nm,
                    staged.desat_events,
                    staged.desat_active,
                )
            }
            None => (output, None, Vec::new(), false),
        };

        // Commanded-torque telemetry is the body-torque component of the
        // POST-momentum output. Deliberately no wildcard arm: a new
        // ControllerOutput variant must decide its telemetry story at
        // compile time. A pure Dipole command carries no body torque and
        // records zeros.
        let torque_cmd_b_nm = match &output {
            ControllerOutput::BodyTorque { torque_b_nm }
            | ControllerOutput::Both { torque_b_nm, .. } => *torque_b_nm,
            ControllerOutput::Dipole { .. } => [0.0; 3],
        };
        // Commanded-dipole telemetry is the dipole component of the SAME
        // post-momentum output (the desat dipole merged by the momentum
        // stage is included). A pure BodyTorque command carries no dipole
        // and records zeros — the mirror of torque_cmd_b_nm above.
        let mtq_dipole_cmd_b_a_m2 = match &output {
            ControllerOutput::Dipole { dipole_a_m2 }
            | ControllerOutput::Both { dipole_a_m2, .. } => *dipole_a_m2,
            ControllerOutput::BodyTorque { .. } => [0.0; 3],
        };

        // (6) ALLOCATE.
        let allocation = self.allocator.allocate(
            &output,
            &AllocationFeedback {
                wheel_momenta_nms: &truth.wheel_momenta_nms,
                gimbal_angles_rad: &truth.gimbal_angles_rad,
                b_field_b_t,
                rcs_torque_request_b_nm,
                dt_s,
            },
        )?;

        Ok(FswTickOutput {
            nav,
            reference,
            active_mode,
            torque_cmd_b_nm,
            mtq_dipole_cmd_b_a_m2,
            allocation,
            mode_transition,
            dropouts,
            sensor_samples,
            update_records,
            desat_events,
            desat_active,
        })
    }

    /// Name and kind of every assembled sensor channel, in declaration
    /// order — the seam the sensor-telemetry recorder is initialized from
    /// (`adcs/simulation/sensor_telemetry.rs`).
    pub(crate) fn sensor_channel_summaries(&self) -> Vec<(String, SensorKind)> {
        self.sensors
            .iter()
            .map(|channel| (channel.sensor.name().to_string(), channel.sensor.kind()))
            .collect()
    }

    /// Diagnostic TRUTH channel for 6-dof NEES telemetry: the true
    /// (simulated) gyro bias of the FIRST channel whose sensor reports
    /// one ([`AttitudeSensor::true_gyro_bias_rad_s`]), or `None` when no
    /// sensor does. Never consumed by FSW logic — telemetry only.
    pub fn first_gyro_true_bias_rad_s(&self) -> Option<[f64; 3]> {
        self.sensors
            .iter()
            .find_map(|channel| channel.sensor.true_gyro_bias_rad_s())
    }

    /// Attitude reference of the ACTIVE guidance mode evaluated at the
    /// terminal truth sample time.
    ///
    /// Used for the telemetry sample after the final segment: the terminal
    /// reference channel must be time-consistent with the terminal truth —
    /// repeating the previous tick's reference would pair fresh truth with
    /// a one-tick-stale reference and manufacture a spurious `n*dt`
    /// pointing-error sample for rotating-reference modes (e.g. LVLH).
    ///
    /// This is NOT a control tick: no sensors are sampled (zero RNG draws),
    /// the mode timeline is not resolved (no transition can be recorded),
    /// and no command is produced. Only the estimate channel advances so
    /// the guidance context is coherent at `truth.t_s`.
    pub fn terminal_reference(
        &mut self,
        truth: &AttitudeTruth,
    ) -> LeibnizResult<AttitudeReference> {
        self.estimator.ingest_truth(truth);
        self.estimator.propagate_to(truth.t_s, None)?;
        let nav = self.estimator.navigation_state()?;
        let ctx = GuidanceContext {
            t_s: truth.t_s,
            nav: &nav,
            orbit_r_i_km: truth.position_i_km,
            orbit_v_i_km_s: truth.velocity_i_km_s,
            sun_direction_i: self.environment.sun_direction_i(truth.t_s),
            target: self.guidance_target.as_ref(),
        };
        self.mode_manager.active_reference(&ctx)
    }

    /// Attitude reference for the terminal truth sample when NO control tick
    /// ever ran (a terminal outcome latched at the start epoch — e.g. an RPO
    /// Terminate-policy safety condition or capture criterion already
    /// satisfied at `t_0` — so the pipeline never ticked).
    ///
    /// There is no active mode to evaluate ([`ModeManager::active_reference`]
    /// deliberately rejects an unresolved manager), so this resolves the
    /// guidance timeline at `truth.t_s` instead: a FIRST activation, which
    /// never slews and emits no transition record — exactly what tick 0 would
    /// have activated. As with [`FswPipeline::terminal_reference`], no sensors
    /// are sampled (zero RNG draws) and no command is produced; only the
    /// estimate channel advances so the guidance context is coherent at
    /// `truth.t_s`.
    pub fn initial_terminal_reference(
        &mut self,
        truth: &AttitudeTruth,
    ) -> LeibnizResult<AttitudeReference> {
        self.estimator.ingest_truth(truth);
        self.estimator.propagate_to(truth.t_s, None)?;
        let nav = self.estimator.navigation_state()?;
        let ctx = GuidanceContext {
            t_s: truth.t_s,
            nav: &nav,
            orbit_r_i_km: truth.position_i_km,
            orbit_v_i_km_s: truth.velocity_i_km_s,
            sun_direction_i: self.environment.sun_direction_i(truth.t_s),
            target: self.guidance_target.as_ref(),
        };
        let (reference, _first_activation) = self.mode_manager.resolve(&ctx)?;
        Ok(reference)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::{
        adcs::{
            allocation::{
                CompositeAllocator, MtqAllocator, WheelAllocatorConfig, WheelPseudoinverseAllocator,
            },
            control::{ControllerConfig, ControllerRegistry, MomentumManagerConfig, PdGains},
            estimation::PerfectNav,
            guidance::{GuidanceModeConfig, ModeTimeline, ModeTimelineEntry},
            sensors::{MeasurementKind, NullAocsEnvironment},
        },
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::attitude::{MagnetorquerSpec, ReactionWheelSpec},
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const SEED: u64 = 42;

    fn truth_at(t_s: f64) -> AttitudeTruth {
        AttitudeTruth {
            t_s,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: vec![0.0; 3],
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    fn identity_triad_allocator() -> Box<dyn TorqueAllocator> {
        let wheels: Vec<ReactionWheelSpec> = [
            ("rw-x", [1.0, 0.0, 0.0]),
            ("rw-y", [0.0, 1.0, 0.0]),
            ("rw-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| {
            ReactionWheelSpec::new(*name, *axis, 0.2, 50.0, 0.05).expect("wheel spec builds")
        })
        .collect();
        Box::new(
            WheelPseudoinverseAllocator::new(
                &wheels,
                WheelAllocatorConfig {
                    null_space_unload_per_s: 0.0,
                },
            )
            .expect("allocator builds"),
        )
    }

    fn pd_controller() -> Box<dyn AttitudeController> {
        ControllerRegistry::build(&ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: [0.1; 3],
                kd_nms_per_rad: [1.0; 3],
            },
        })
        .expect("controller builds")
    }

    fn inertial_mode_manager() -> ModeManager {
        let timeline = ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        }])
        .expect("timeline builds");
        ModeManager::new(&timeline, None).expect("manager builds")
    }

    fn two_mode_manager() -> ModeManager {
        let timeline = ModeTimeline::new(vec![
            ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
            ModeTimelineEntry {
                start_s: 100.0,
                mode: GuidanceModeConfig::LvlhHold,
            },
        ])
        .expect("timeline builds");
        ModeManager::new(&timeline, None).expect("manager builds")
    }

    /// Test sensor: emits a fixed measurement kind whenever sampled,
    /// drawing one uniform per sample and logging it (draw-order /
    /// isolation / cadence call-count probe).
    struct LoggingSensor {
        name: String,
        rate_hz: f64,
        kind: MeasurementKind,
        draws: Arc<Mutex<Vec<f64>>>,
    }

    impl AttitudeSensor for LoggingSensor {
        fn name(&self) -> &str {
            &self.name
        }

        fn kind(&self) -> SensorKind {
            self.kind.sensor_kind()
        }

        fn sample_rate_hz(&self) -> f64 {
            self.rate_hz
        }

        fn sample(
            &mut self,
            truth: &AttitudeTruth,
            _env: &dyn AocsEnvironment,
            rng: &mut SeededRng,
        ) -> Option<Measurement> {
            self.draws
                .lock()
                .expect("draw log lock")
                .push(rng.uniform());
            Some(Measurement {
                t_s: truth.t_s,
                sensor: self.name.clone(),
                kind: self.kind.clone(),
            })
        }
    }

    fn logging_sensor_at_rate(
        name: &str,
        kind: MeasurementKind,
        rate_hz: f64,
    ) -> (Box<dyn AttitudeSensor>, Arc<Mutex<Vec<f64>>>) {
        let draws = Arc::new(Mutex::new(Vec::new()));
        (
            Box::new(LoggingSensor {
                name: name.to_string(),
                rate_hz,
                kind,
                draws: Arc::clone(&draws),
            }),
            draws,
        )
    }

    fn logging_sensor(
        name: &str,
        kind: MeasurementKind,
    ) -> (Box<dyn AttitudeSensor>, Arc<Mutex<Vec<f64>>>) {
        logging_sensor_at_rate(name, kind, 1.0)
    }

    /// Test sensor: always drops out (returns `None`) and never draws.
    struct AlwaysDropoutSensor {
        name: String,
        rate_hz: f64,
    }

    impl AttitudeSensor for AlwaysDropoutSensor {
        fn name(&self) -> &str {
            &self.name
        }

        fn kind(&self) -> SensorKind {
            SensorKind::StarTracker
        }

        fn sample_rate_hz(&self) -> f64 {
            self.rate_hz
        }

        fn sample(
            &mut self,
            _truth: &AttitudeTruth,
            _env: &dyn AocsEnvironment,
            _rng: &mut SeededRng,
        ) -> Option<Measurement> {
            None
        }
    }

    fn gyro_kind(x: f64) -> MeasurementKind {
        MeasurementKind::GyroRate {
            omega_b_rad_s: [x, 0.0, 0.0],
        }
    }

    fn star_kind() -> MeasurementKind {
        MeasurementKind::StarTrackerQuaternion {
            q_bi: QUAT_IDENTITY,
            r_att_rad2: [[0.0; 3]; 3],
        }
    }

    /// Spy estimator: logs every propagate/update call so the tests can
    /// assert the frozen gyro-drives-propagation routing.
    #[derive(Debug, Clone, PartialEq)]
    enum SpyEvent {
        Propagate { t_s: f64, gyro: Option<Measurement> },
        Update(Measurement),
    }

    struct SpyEstimator {
        log: Arc<Mutex<Vec<SpyEvent>>>,
    }

    impl AttitudeEstimator for SpyEstimator {
        fn name(&self) -> &'static str {
            "spy"
        }

        fn initialize(&mut self, _t_s: f64) -> LeibnizResult<()> {
            Ok(())
        }

        fn propagate_to(&mut self, t_s: f64, gyro: Option<&Measurement>) -> LeibnizResult<()> {
            self.log
                .lock()
                .expect("spy log lock")
                .push(SpyEvent::Propagate {
                    t_s,
                    gyro: gyro.cloned(),
                });
            Ok(())
        }

        fn update(&mut self, measurement: &Measurement) -> LeibnizResult<()> {
            self.log
                .lock()
                .expect("spy log lock")
                .push(SpyEvent::Update(measurement.clone()));
            Ok(())
        }

        fn navigation_state(&self) -> LeibnizResult<NavigationState> {
            Ok(NavigationState {
                t_s: 0.0,
                q_bi: QUAT_IDENTITY,
                omega_b_rad_s: [0.0; 3],
                gyro_bias_rad_s: None,
                covariance: None,
            })
        }
    }

    /// Spy controller: counts resets, emits zero torque.
    struct SpyController {
        resets: Arc<Mutex<usize>>,
    }

    impl AttitudeController for SpyController {
        fn controller_id(&self) -> &'static str {
            "spy"
        }

        fn control(&mut self, _inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
            Ok(ControllerOutput::BodyTorque {
                torque_b_nm: [0.0; 3],
            })
        }

        fn reset(&mut self) {
            *self.resets.lock().expect("reset counter lock") += 1;
        }
    }

    #[test]
    fn gyro_measurement_drives_propagation_not_update() {
        let (gyro_a, _) = logging_sensor("gyro-a", gyro_kind(0.1));
        let (gyro_b, _) = logging_sensor("gyro-b", gyro_kind(0.2));
        let (star, _) = logging_sensor("star", star_kind());
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut pipeline = FswPipeline::new(
            vec![gyro_a, star, gyro_b],
            Box::new(SpyEstimator {
                log: Arc::clone(&log),
            }),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");
        pipeline.tick(&[truth_at(0.0)], 1.0).expect("tick");

        let log = log.lock().expect("spy log lock");
        // Propagation is driven by the FIRST gyro (declaration order).
        match &log[0] {
            SpyEvent::Propagate { t_s, gyro } => {
                assert_eq!(*t_s, 0.0);
                let gyro = gyro.as_ref().expect("propagate_to must receive the gyro");
                assert_eq!(gyro.kind, gyro_kind(0.1));
            }
            other => panic!("first estimator call must be propagate_to, got {other:?}"),
        }
        // The remaining measurements — star tracker AND the second gyro —
        // are fused through update, in sensed order; the first gyro never
        // reaches update.
        let updates: Vec<&Measurement> = log
            .iter()
            .filter_map(|event| match event {
                SpyEvent::Update(measurement) => Some(measurement),
                SpyEvent::Propagate { .. } => None,
            })
            .collect();
        assert_eq!(updates.len(), 2, "star tracker plus second gyro");
        assert_eq!(updates[0].kind, star_kind());
        assert_eq!(updates[1].kind, gyro_kind(0.2));
    }

    #[test]
    fn each_sensor_draws_from_its_own_named_substream() {
        // Pipeline with two sensors: beta's draws must come from ITS OWN
        // substream, unaffected by alpha's presence.
        let (alpha, alpha_draws) = logging_sensor("alpha", star_kind());
        let (beta, beta_draws) = logging_sensor("beta", star_kind());
        let mut pipeline = FswPipeline::new(
            vec![alpha, beta],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");
        pipeline.tick(&[truth_at(0.0)], 1.0).expect("tick");

        let alpha_first = alpha_draws.lock().expect("lock")[0];
        let beta_first = beta_draws.lock().expect("lock")[0];
        let mut alpha_stream = SeededRng::substream(SEED, "adcs.sensors.alpha");
        let mut beta_stream = SeededRng::substream(SEED, "adcs.sensors.beta");
        assert_eq!(
            alpha_first.to_bits(),
            alpha_stream.uniform().to_bits(),
            "alpha must draw from substream adcs.sensors.alpha",
        );
        assert_eq!(
            beta_first.to_bits(),
            beta_stream.uniform().to_bits(),
            "beta must draw from substream adcs.sensors.beta",
        );

        // Beta alone reproduces the exact same draw: removing alpha does
        // not perturb beta's noise sequence (per-sensor stream isolation).
        let (beta_only, beta_only_draws) = logging_sensor("beta", star_kind());
        let mut solo = FswPipeline::new(
            vec![beta_only],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        solo.initialize(0.0).expect("initialize");
        solo.tick(&[truth_at(0.0)], 1.0).expect("tick");
        assert_eq!(
            beta_only_draws.lock().expect("lock")[0].to_bits(),
            beta_first.to_bits(),
            "beta's noise must be bit-identical with and without alpha",
        );
    }

    #[test]
    fn duplicate_sensor_names_rejected() {
        let (first, _) = logging_sensor("dup", star_kind());
        let (second, _) = logging_sensor("dup", star_kind());
        let err = FswPipeline::new(
            vec![first, second],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .err()
        .expect("duplicate sensor names must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("dup"));
    }

    #[test]
    fn initialize_resets_mode_manager_and_controller() {
        let resets = Arc::new(Mutex::new(0_usize));
        let mut pipeline = FswPipeline::new(
            Vec::new(),
            Box::new(PerfectNav::new()),
            two_mode_manager(),
            Box::new(SpyController {
                resets: Arc::clone(&resets),
            }),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");

        pipeline.initialize(0.0).expect("initialize");
        assert_eq!(
            *resets.lock().expect("lock"),
            1,
            "initialize must reset the controller",
        );

        // Run past the mode transition at t = 100 s.
        let first = pipeline.tick(&[truth_at(0.0)], 1.0).expect("tick at 0");
        assert!(first.mode_transition.is_none());
        assert_eq!(first.active_mode, "inertial_hold");
        let second = pipeline.tick(&[truth_at(100.0)], 1.0).expect("tick at 100");
        assert!(second.mode_transition.is_some());
        assert_eq!(second.active_mode, "lvlh_hold");

        // Re-initialize and restart at t = 0: the stale LVLH active mode
        // must be forgotten — no spurious transition record on the first
        // tick after the restart.
        pipeline.initialize(0.0).expect("re-initialize");
        let restarted = pipeline
            .tick(&[truth_at(0.0)], 1.0)
            .expect("tick after restart");
        assert!(
            restarted.mode_transition.is_none(),
            "first tick after re-initialization is a first activation, \
             not a transition out of the stale mode",
        );
        assert_eq!(restarted.active_mode, "inertial_hold");
    }

    #[test]
    fn cadence_samples_5x_sensor_every_sub_sample_and_divisor_2_on_even_ticks() {
        let (fast, fast_draws) = logging_sensor_at_rate("fast", star_kind(), 5.0);
        let (slow, slow_draws) = logging_sensor_at_rate("slow", star_kind(), 0.5);
        let mut pipeline = FswPipeline::new(
            vec![fast, slow],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");
        let count = |draws: &Arc<Mutex<Vec<f64>>>| draws.lock().expect("draw log lock").len();

        // Tick 0: a single boundary truth (the t_start sample). Both the
        // 5x channel and the divisor-2 channel are due (tick 0 is due for
        // every d).
        pipeline.tick(&[truth_at(0.0)], 1.0).expect("tick 0");
        assert_eq!(
            count(&fast_draws),
            1,
            "5x sensor sampled at the t_start truth"
        );
        assert_eq!(count(&slow_draws), 1, "divisor-2 sensor due at tick 0");

        // Tick 1: five sub-samples (interior grid plus boundary). The 5x
        // channel is sampled at ALL of them; the divisor-2 channel is not
        // due on an odd tick.
        let truths: Vec<AttitudeTruth> = [1.2, 1.4, 1.6, 1.8, 2.0]
            .iter()
            .map(|&t| truth_at(t))
            .collect();
        pipeline.tick(&truths, 1.0).expect("tick 1");
        assert_eq!(
            count(&fast_draws),
            6,
            "5x sensor sampled at all 5 sub-samples"
        );
        assert_eq!(count(&slow_draws), 1, "divisor-2 sensor not due at tick 1");

        // Tick 2: the divisor-2 channel is due again, at the boundary
        // sample only.
        let truths: Vec<AttitudeTruth> = [2.2, 2.4, 2.6, 2.8, 3.0]
            .iter()
            .map(|&t| truth_at(t))
            .collect();
        pipeline.tick(&truths, 1.0).expect("tick 2");
        assert_eq!(count(&fast_draws), 11);
        assert_eq!(
            count(&slow_draws),
            2,
            "divisor-2 sensor due only on even ticks"
        );
    }

    #[test]
    fn non_integer_rate_ratios_rejected_at_assembly() {
        // 3.3x the control rate: neither an integer multiplicity nor a
        // divisor.
        let (bad_fast, _) = logging_sensor_at_rate("bad-fast", star_kind(), 3.3);
        let err = FswPipeline::new(
            vec![bad_fast],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .err()
        .expect("non-integer multiplicity must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(
            message.contains("bad-fast"),
            "message names the sensor: {message}"
        );
        assert!(
            message.contains("integer"),
            "message names the rule: {message}"
        );

        // 0.3x the control rate: 1/r = 3.33... is not an integer divisor.
        let (bad_slow, _) = logging_sensor_at_rate("bad-slow", star_kind(), 0.3);
        let err = FswPipeline::new(
            vec![bad_slow],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .err()
        .expect("non-integer divisor must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("bad-slow"));
    }

    #[test]
    fn distinct_interior_multiplicities_rejected_at_assembly() {
        let (five_x, _) = logging_sensor_at_rate("five-x", gyro_kind(0.1), 5.0);
        let (three_x, _) = logging_sensor_at_rate("three-x", gyro_kind(0.2), 3.0);
        let err = FswPipeline::new(
            vec![five_x, three_x],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .err()
        .expect("a second distinct interior multiplicity must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(message.contains("five-x") && message.contains("three-x"));
    }

    #[test]
    fn dropout_records_carry_the_due_sample_time() {
        let mut pipeline = FswPipeline::new(
            vec![Box::new(AlwaysDropoutSensor {
                name: "drop".to_string(),
                rate_hz: 2.0,
            })],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");

        let output = pipeline
            .tick(&[truth_at(0.5), truth_at(1.0)], 1.0)
            .expect("tick with a dropping sensor still runs");
        assert_eq!(output.dropouts.len(), 2, "one dropout per due sub-sample");
        assert_eq!(
            output.dropouts[0],
            SensorDropoutRecord {
                t_s: 0.5,
                sensor: "drop".to_string(),
            },
        );
        assert_eq!(output.dropouts[1].t_s.to_bits(), 1.0f64.to_bits());
        assert_eq!(output.dropouts[1].sensor, "drop");
    }

    #[test]
    fn tick_records_raw_sensor_samples_with_cadence_and_dropout_validity() {
        // Three channels: a control-rate star tracker (divisor 1), a
        // divisor-2 star tracker, and an always-dropping sensor. The raw
        // sensor-sample records must carry declaration order, kind, the
        // boundary measurement for produced samples, `None` for dropouts,
        // and OMIT channels that were not due this tick.
        let (fast, _) = logging_sensor_at_rate("fast", star_kind(), 1.0);
        let (slow, _) = logging_sensor_at_rate("slow", star_kind(), 0.5);
        let mut pipeline = FswPipeline::new(
            vec![
                fast,
                slow,
                Box::new(AlwaysDropoutSensor {
                    name: "drop".to_string(),
                    rate_hz: 1.0,
                }),
            ],
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");

        assert_eq!(
            pipeline.sensor_channel_summaries(),
            vec![
                ("fast".to_string(), SensorKind::StarTracker),
                ("slow".to_string(), SensorKind::StarTracker),
                ("drop".to_string(), SensorKind::StarTracker),
            ],
        );

        // Tick 0: every channel is due (tick 0 is due for every divisor).
        let tick0 = pipeline.tick(&[truth_at(0.0)], 1.0).expect("tick 0");
        assert_eq!(tick0.sensor_samples.len(), 3);
        assert_eq!(tick0.sensor_samples[0].sensor, "fast");
        assert_eq!(tick0.sensor_samples[0].kind, SensorKind::StarTracker);
        assert_eq!(tick0.sensor_samples[0].measurement, Some(star_kind()));
        assert_eq!(tick0.sensor_samples[1].sensor, "slow");
        assert_eq!(tick0.sensor_samples[1].measurement, Some(star_kind()));
        assert_eq!(tick0.sensor_samples[2].sensor, "drop");
        assert_eq!(
            tick0.sensor_samples[2].measurement, None,
            "a due sample that dropped out records None",
        );

        // Tick 1: the divisor-2 channel is NOT due and must be omitted.
        let tick1 = pipeline.tick(&[truth_at(1.0)], 1.0).expect("tick 1");
        assert_eq!(tick1.sensor_samples.len(), 2);
        assert_eq!(tick1.sensor_samples[0].sensor, "fast");
        assert_eq!(tick1.sensor_samples[1].sensor, "drop");
    }

    #[test]
    fn non_increasing_truth_times_rejected() {
        let mut pipeline = FswPipeline::new(
            Vec::new(),
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");
        assert!(matches!(
            pipeline.tick(&[], 1.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            pipeline.tick(&[truth_at(1.0), truth_at(1.0)], 1.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            pipeline.tick(&[truth_at(1.0), truth_at(0.5)], 1.0),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn terminal_reference_evaluates_active_mode_at_terminal_time() {
        let mut pipeline = FswPipeline::new(
            Vec::new(),
            Box::new(PerfectNav::new()),
            two_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
            None,
            Arc::new(NullAocsEnvironment),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");

        // Before any tick there is no active mode to evaluate.
        assert!(matches!(
            pipeline.terminal_reference(&truth_at(0.0)),
            Err(LeibnizError::Validation(_))
        ));

        // Tick into the LVLH mode, then evaluate the terminal reference at
        // a LATER time: it must be the LVLH reference AT that time (the
        // rotating frame has advanced), not a repeat of the tick reference.
        let tick = pipeline.tick(&[truth_at(100.0)], 1.0).expect("tick at 100");
        assert_eq!(tick.active_mode, "lvlh_hold");

        let dt = 5.0;
        let mut terminal_truth = truth_at(100.0 + dt);
        // Advance the circular orbit by the mean anomaly n*dt so the LVLH
        // frame has visibly rotated.
        let n = (MU_EARTH_KM3_S2 / 7000.0_f64.powi(3)).sqrt();
        let (sin, cos) = (n * dt).sin_cos();
        terminal_truth.position_i_km = [7000.0 * cos, 7000.0 * sin, 0.0];
        let v = (MU_EARTH_KM3_S2 / 7000.0).sqrt();
        terminal_truth.velocity_i_km_s = [-v * sin, v * cos, 0.0];

        let reference = pipeline
            .terminal_reference(&terminal_truth)
            .expect("terminal reference");
        assert_ne!(
            reference.q_ri, tick.reference.q_ri,
            "the rotating LVLH reference at t_final must differ from the \
             previous tick's reference",
        );
    }

    // ------------------------------------------------------------------
    // M6 momentum stage wiring.
    // ------------------------------------------------------------------

    /// Test environment: fixed inertial magnetic field, no sun, no eclipse.
    struct FixedFieldEnvironment {
        b_i_t: [f64; 3],
    }

    impl AocsEnvironment for FixedFieldEnvironment {
        fn sun_direction_i(&self, _t_s: f64) -> Option<[f64; 3]> {
            None
        }

        fn shadow_factor(&self, _t_s: f64, _r_i_km: [f64; 3]) -> f64 {
            1.0
        }

        fn b_field_i_t(&self, _t_s: f64, _r_i_km: [f64; 3]) -> Option<[f64; 3]> {
            Some(self.b_i_t)
        }
    }

    /// Spy controller emitting a FIXED body torque.
    struct FixedTorqueController {
        torque_b_nm: [f64; 3],
    }

    impl AttitudeController for FixedTorqueController {
        fn controller_id(&self) -> &'static str {
            "fixed_torque"
        }

        fn control(&mut self, _inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
            Ok(ControllerOutput::BodyTorque {
                torque_b_nm: self.torque_b_nm,
            })
        }

        fn reset(&mut self) {}
    }

    fn identity_wheels() -> Vec<ReactionWheelSpec> {
        [
            ("rw-x", [1.0, 0.0, 0.0]),
            ("rw-y", [0.0, 1.0, 0.0]),
            ("rw-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| {
            ReactionWheelSpec::new(*name, *axis, 0.2, 50.0, 0.05).expect("wheel spec builds")
        })
        .collect()
    }

    fn mtq_triad_allocator() -> MtqAllocator {
        let mtqs: Vec<MagnetorquerSpec> = [
            ("mtq-x", [1.0, 0.0, 0.0]),
            ("mtq-y", [0.0, 1.0, 0.0]),
            ("mtq-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| MagnetorquerSpec::new(*name, *axis, 1000.0).expect("mtq builds"))
        .collect();
        MtqAllocator::new(&mtqs).expect("mtq allocator builds")
    }

    fn momentum_manager(trigger: f64) -> MomentumManager {
        MomentumManager::new(
            &identity_wheels(),
            MomentumManagerConfig {
                h_trigger_nms: trigger,
                h_target_nms: 1.0,
                k_mtq_per_s: 0.002,
                rcs: None,
            },
        )
        .expect("momentum manager builds")
    }

    fn truth_with_momenta(t_s: f64, wheel_momenta_nms: Vec<f64>) -> AttitudeTruth {
        let mut truth = truth_at(t_s);
        truth.wheel_momenta_nms = wheel_momenta_nms;
        truth
    }

    #[test]
    fn momentum_stage_runs_between_control_and_allocate_and_surfaces_desat() {
        let spy_torque = [0.01, 0.02, 0.03];
        let composite = CompositeAllocator::new(
            identity_triad_allocator(),
            3,
            0,
            Some(mtq_triad_allocator()),
            None,
            0,
        );
        let mut pipeline = FswPipeline::new(
            Vec::new(),
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            Box::new(FixedTorqueController {
                torque_b_nm: spy_torque,
            }),
            Box::new(composite),
            Some(momentum_manager(3.0)),
            Arc::new(FixedFieldEnvironment {
                b_i_t: [0.0, 3.0e-5, 0.0],
            }),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");

        // Tick 0: |h| = 4 over the trigger 3 opens a window; the desat
        // dipole merges into Both, so the body-torque component (the spy
        // torque) survives into telemetry AND the wheel channel while the
        // MTQ channel carries the desat dipole.
        let over = pipeline
            .tick(&[truth_with_momenta(0.0, vec![4.0, 0.0, 0.0])], 1.0)
            .expect("tick 0");
        assert!(over.desat_active, "over-trigger momenta open a window");
        assert!(over.desat_events.is_empty(), "no window closed yet");
        for axis in 0..3 {
            assert_eq!(
                over.torque_cmd_b_nm[axis].to_bits(),
                spy_torque[axis].to_bits(),
                "the body-torque component survives the momentum merge",
            );
            assert_eq!(
                over.allocation.commands.wheel_torques_nm[axis].to_bits(),
                (-spy_torque[axis]).to_bits(),
                "identity triad realizes the spy torque (frozen sign contract)",
            );
        }
        // Truth q is identity, so B_b = B_i = [0, 3e-5, 0] and the desat
        // dipole is 0.002 * cross([4,0,0], B) / |B|^2 ~ [0, 0, 266.67].
        let dipoles = &over.allocation.commands.mtq_dipoles_a_m2;
        assert_eq!(dipoles.len(), 3);
        assert_eq!(dipoles[0], 0.0);
        assert_eq!(dipoles[1], 0.0);
        assert!(
            (dipoles[2] - 266.666_666_666_666_66).abs() <= 1e-9,
            "desat dipole on +z, got {}",
            dipoles[2],
        );
        // The commanded-dipole telemetry carries the post-momentum TOTAL
        // body dipole (the identity MTQ triad realizes it bit-for-bit).
        for (commanded, realized) in over.mtq_dipole_cmd_b_a_m2.iter().zip(dipoles) {
            assert_eq!(
                commanded.to_bits(),
                realized.to_bits(),
                "mtq_dipole_cmd_b_a_m2 is the merged desat dipole command",
            );
        }

        // Tick 1: |h| = 0.5 under the target 1 closes the window; the
        // completed event surfaces on THIS tick.
        let closing = pipeline
            .tick(&[truth_with_momenta(1.0, vec![0.5, 0.0, 0.0])], 1.0)
            .expect("tick 1");
        assert!(!closing.desat_active);
        assert_eq!(
            closing.mtq_dipole_cmd_b_a_m2, [0.0; 3],
            "a pure BodyTorque tick records a zero commanded dipole",
        );
        assert_eq!(
            closing.desat_events.len(),
            1,
            "the closing tick surfaces the event"
        );
        let record = &closing.desat_events[0];
        assert_eq!(record.start_time_s, 0.0);
        assert_eq!(record.end_time_s, 1.0);
        assert!((record.delta_momentum_nms - 3.5).abs() <= 1e-12);
        assert_eq!(
            closing.allocation.commands.mtq_dipoles_a_m2,
            vec![0.0; 3],
            "a closed window stages no dipole (suite-shaped zeros)",
        );
    }

    #[test]
    fn momentum_none_is_bit_identical_to_a_never_triggering_manager() {
        // Regression: the momentum stage with no manager must be
        // bit-identical to the M5 pipeline; a manager that never triggers
        // must pass everything through bit-identically too.
        let build = |momentum: Option<MomentumManager>| {
            let mut pipeline = FswPipeline::new(
                Vec::new(),
                Box::new(PerfectNav::new()),
                inertial_mode_manager(),
                pd_controller(),
                identity_triad_allocator(),
                momentum,
                Arc::new(FixedFieldEnvironment {
                    b_i_t: [0.0, 3.0e-5, 0.0],
                }),
                1.0,
                SEED,
            )
            .expect("pipeline builds");
            pipeline.initialize(0.0).expect("initialize");
            pipeline
                .tick(&[truth_with_momenta(0.0, vec![0.5, 0.0, 0.0])], 1.0)
                .expect("tick")
        };

        let without = build(None);
        let with_idle = build(Some(momentum_manager(1.0e6)));

        assert!(!without.desat_active && !with_idle.desat_active);
        assert!(without.desat_events.is_empty() && with_idle.desat_events.is_empty());
        for axis in 0..4 {
            assert_eq!(
                without.nav.q_bi[axis].to_bits(),
                with_idle.nav.q_bi[axis].to_bits(),
            );
            assert_eq!(
                without.reference.q_ri[axis].to_bits(),
                with_idle.reference.q_ri[axis].to_bits(),
            );
        }
        for axis in 0..3 {
            assert_eq!(
                without.torque_cmd_b_nm[axis].to_bits(),
                with_idle.torque_cmd_b_nm[axis].to_bits(),
            );
            assert_eq!(
                without.allocation.torque_achieved_b_nm[axis].to_bits(),
                with_idle.allocation.torque_achieved_b_nm[axis].to_bits(),
            );
            assert_eq!(
                without.allocation.commands.wheel_torques_nm[axis].to_bits(),
                with_idle.allocation.commands.wheel_torques_nm[axis].to_bits(),
            );
        }
        assert_eq!(without.allocation.saturated, with_idle.allocation.saturated);
        assert_eq!(
            without.allocation.singularity_measure.to_bits(),
            with_idle.allocation.singularity_measure.to_bits(),
        );
    }

    /// Spy allocator recording the feedback channels it was handed.
    struct SpyAllocator {
        feedback_log: Arc<Mutex<Vec<(Option<[f64; 3]>, Vec<f64>, f64, Option<[f64; 3]>)>>>,
    }

    impl TorqueAllocator for SpyAllocator {
        fn allocator_id(&self) -> &'static str {
            "spy_allocator"
        }

        fn allocate(
            &mut self,
            _output: &ControllerOutput,
            feedback: &AllocationFeedback<'_>,
        ) -> LeibnizResult<AllocationResult> {
            self.feedback_log.lock().expect("spy lock").push((
                feedback.b_field_b_t,
                feedback.gimbal_angles_rad.to_vec(),
                feedback.dt_s,
                feedback.rcs_torque_request_b_nm,
            ));
            Ok(AllocationResult {
                commands: Default::default(),
                torque_achieved_b_nm: [0.0; 3],
                saturated: false,
                singularity_measure: 1.0,
            })
        }
    }

    #[test]
    fn allocation_feedback_carries_the_estimated_body_field_and_truth_channels() {
        let feedback_log = Arc::new(Mutex::new(Vec::new()));
        let b_i_t = [1.2e-5, -3.4e-5, 2.1e-5];
        let mut pipeline = FswPipeline::new(
            Vec::new(),
            Box::new(PerfectNav::new()),
            inertial_mode_manager(),
            pd_controller(),
            Box::new(SpyAllocator {
                feedback_log: Arc::clone(&feedback_log),
            }),
            None,
            Arc::new(FixedFieldEnvironment { b_i_t }),
            1.0,
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");

        let mut truth = truth_at(0.0);
        truth.q_bi = [0.5, 0.5, 0.5, 0.5]; // Unit, non-identity.
        truth.gimbal_angles_rad = vec![0.3, -0.2];
        let dt_s = 0.25;
        pipeline.tick(&[truth.clone()], dt_s).expect("tick");

        let log = feedback_log.lock().expect("spy lock");
        assert_eq!(log.len(), 1);
        let (b_field_b_t, gimbal_angles_rad, fed_dt_s, rcs_request) = &log[0];

        // PerfectNav: nav.q_bi is the truth attitude, so the FSW body
        // field is quat_rotate_inv(nav.q_bi, B_i), bit-for-bit.
        let expected_b = quat_rotate_inv(truth.q_bi, b_i_t);
        let b_field_b_t = b_field_b_t.expect("field model configured");
        for axis in 0..3 {
            assert_eq!(
                b_field_b_t[axis].to_bits(),
                expected_b[axis].to_bits(),
                "feedback field must be the estimated-attitude body field",
            );
        }
        assert_eq!(
            gimbal_angles_rad, &truth.gimbal_angles_rad,
            "feedback gimbal angles are the truth sample's",
        );
        assert_eq!(
            fed_dt_s.to_bits(),
            dt_s.to_bits(),
            "feedback dt is the tick dt"
        );
        assert!(rcs_request.is_none(), "no momentum manager: no RCS request");
    }
}
