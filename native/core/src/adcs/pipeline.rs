//! FSW pipeline (M4): one control tick in the FROZEN order sense ->
//! estimate -> guide -> control -> allocate.
//!
//! Determinism: all sensor noise comes from `SeededRng` substreams
//! (`math/rng.rs`); bit-identical replay is a test invariant. Each sensor
//! draws ONLY from its own named substream (see [`FswPipeline::new`]), so
//! adding, removing, or reordering one sensor — or a dropout that skips
//! draws — never perturbs any other sensor's noise sequence.

use std::sync::Arc;

use super::{
    allocation::{AllocationResult, TorqueAllocator},
    control::{AttitudeController, ControlInputs, ControllerOutput},
    estimation::{AttitudeEstimator, AttitudeTruth, NavigationState},
    guidance::{AttitudeReference, GuidanceContext, GuidanceTargetQuery, ModeManager},
    sensors::{AttitudeSensor, Measurement},
};
use crate::{
    analysis::adcs::ModeTransitionRecord,
    math::rng::SeededRng,
    runtime::errors::{LeibnizError, LeibnizResult},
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
    /// Allocation result (commands, achieved torque, saturation).
    pub allocation: AllocationResult,
    /// Mode transition that occurred this tick, if any.
    pub mode_transition: Option<ModeTransitionRecord>,
}

/// One attitude sensor paired with its private noise substream.
///
/// FROZEN determinism convention (per-sensor stream isolation, matching the
/// plan and `math/rng.rs`): the stream is
/// `SeededRng::substream(master_seed, "adcs.sensors.<name>")`, derived at
/// pipeline assembly. Sensors draw noise ONLY from this supplied stream.
struct SensorChannel {
    sensor: Box<dyn AttitudeSensor>,
    rng: SeededRng,
}

/// Tick-driven FSW pipeline (Template Method: one pipeline; the M4 truth
/// loop and the future M6 coupled-truth loop are its two drivers). Internal
/// representation is owned by the adcs-simulation package.
pub struct FswPipeline {
    /// Attitude sensors sampled every tick, in declaration order, each with
    /// its own named noise substream (empty in M4; concrete sensor models
    /// arrive in M5 behind the frozen seam).
    sensors: Vec<SensorChannel>,
    /// Attitude estimator (M4: the explicit `PerfectNav` debug estimator).
    estimator: Box<dyn AttitudeEstimator>,
    /// Guidance mode manager resolving the reference per tick.
    mode_manager: ModeManager,
    /// Attitude controller (reset on every mode transition).
    controller: Box<dyn AttitudeController>,
    /// Torque allocator mapping controller outputs onto actuator commands.
    allocator: Box<dyn TorqueAllocator>,
    /// Optional guidance environment facet (C9): inertial target
    /// kinematics for the closed-loop tracking modes, handed to every
    /// tick's [`GuidanceContext`]. `None` means no tracking mode may be
    /// active (the modes fail loudly).
    guidance_targets: Option<Arc<dyn GuidanceTargetQuery>>,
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
    pub fn new(
        sensors: Vec<Box<dyn AttitudeSensor>>,
        estimator: Box<dyn AttitudeEstimator>,
        mode_manager: ModeManager,
        controller: Box<dyn AttitudeController>,
        allocator: Box<dyn TorqueAllocator>,
        master_seed: u64,
    ) -> LeibnizResult<Self> {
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
        let sensors = sensors
            .into_iter()
            .map(|sensor| {
                let rng =
                    SeededRng::substream(master_seed, &format!("adcs.sensors.{}", sensor.name()));
                SensorChannel { sensor, rng }
            })
            .collect();
        Ok(Self {
            sensors,
            estimator,
            mode_manager,
            controller,
            allocator,
            guidance_targets: None,
        })
    }

    /// Attach the guidance environment facet (C9 builder): the closed-loop
    /// tracking modes (`GroundStationTrack` / `TargetTrack`) resolve their
    /// target kinematics through it per tick. Without it the facet slot in
    /// the [`GuidanceContext`] stays `None` — the exact pre-C9 behavior —
    /// and any tracking mode fails loudly on its first tick.
    pub fn with_guidance_targets(mut self, targets: Arc<dyn GuidanceTargetQuery>) -> Self {
        self.guidance_targets = Some(targets);
        self
    }

    /// Initialize ALL stateful stages at the simulation start time: the mode
    /// manager forgets its active mode (so the next resolve is a first
    /// activation, never a spurious transition), the controller clears any
    /// internal state (integrators, filters), and the estimator resets to
    /// `t_start_s`. A reused pipeline therefore carries no state across a
    /// restart.
    pub fn initialize(&mut self, t_start_s: f64) -> LeibnizResult<()> {
        self.mode_manager.reset();
        self.controller.reset();
        self.estimator.initialize(t_start_s)
    }

    /// Run one tick in the frozen order — the plan's
    /// sense-estimate-guide-control-allocate skeleton:
    ///
    /// 1. SENSE: sample every sensor against truth, each drawing noise from
    ///    its own seeded substream (no draws in M4: the sensor list is
    ///    empty). The FIRST gyro-rate measurement (sensor declaration
    ///    order) is selected out to drive estimator propagation; any
    ///    additional measurements — including further gyros — go to the
    ///    update path.
    /// 2. ESTIMATE: feed the explicit truth channel, propagate to the tick
    ///    time DRIVEN BY THE GYRO measurement (frozen plan skeleton:
    ///    `propagate_to(t, gyro)`, then vector/star-tracker updates), fuse
    ///    the remaining measurements, read the navigation state.
    /// 3. GUIDE: resolve the active mode's attitude reference; on a mode
    ///    transition reset the controller (FROZEN: controller state never
    ///    leaks across mode boundaries).
    /// 4. CONTROL: compute the control command from the estimate and the
    ///    reference.
    /// 5. ALLOCATE: map the command onto actuator commands.
    pub fn tick(&mut self, truth: &AttitudeTruth, dt_s: f64) -> LeibnizResult<FswTickOutput> {
        // (1) SENSE. Each sensor draws from ITS OWN substream; the first
        // gyro-rate measurement is routed to the propagation step below.
        let mut gyro: Option<Measurement> = None;
        let mut measurements: Vec<Measurement> = Vec::with_capacity(self.sensors.len());
        for channel in &mut self.sensors {
            if let Some(measurement) = channel.sensor.sample(truth, &mut channel.rng) {
                if gyro.is_none() && measurement.kind.drives_propagation() {
                    gyro = Some(measurement);
                } else {
                    measurements.push(measurement);
                }
            }
        }

        // (2) ESTIMATE. `ingest_truth` is the explicit perfect-navigation
        // debug channel; honest estimators keep it a no-op. The gyro drives
        // propagation; the remaining measurements are fused via update.
        self.estimator.ingest_truth(truth);
        self.estimator.propagate_to(truth.t_s, gyro.as_ref())?;
        for measurement in &measurements {
            self.estimator.update(measurement)?;
        }
        let nav = self.estimator.navigation_state()?;

        // (3) GUIDE.
        let ctx = GuidanceContext {
            t_s: truth.t_s,
            nav: &nav,
            orbit_r_i_km: truth.position_i_km,
            orbit_v_i_km_s: truth.velocity_i_km_s,
            targets: self.guidance_targets.as_deref(),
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
        })?;
        // Deliberately no wildcard arm: a new ControllerOutput variant must
        // decide its telemetry story at compile time. Dipole and Both are
        // impossible from the M4 registry (the PD only emits BodyTorque);
        // the placeholder never reaches telemetry because the M4 wheel
        // allocator below rejects those variants with a validation error
        // (allocator errors cover future variants).
        let torque_cmd_b_nm = match &output {
            ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => [0.0; 3],
        };

        // (5) ALLOCATE.
        let allocation = self.allocator.allocate(&output, &truth.wheel_momenta_nms)?;

        Ok(FswTickOutput {
            nav,
            reference,
            active_mode,
            torque_cmd_b_nm,
            allocation,
            mode_transition,
        })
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
            targets: self.guidance_targets.as_deref(),
        };
        self.mode_manager.active_reference(&ctx)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::{
        adcs::{
            allocation::{WheelAllocatorConfig, WheelPseudoinverseAllocator},
            control::{ControllerConfig, ControllerRegistry, PdGains},
            estimation::PerfectNav,
            guidance::{GuidanceModeConfig, ModeTimeline, ModeTimelineEntry},
            sensors::MeasurementKind,
        },
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::attitude::ReactionWheelSpec,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const SEED: u64 = 42;

    fn truth_at(t_s: f64) -> AttitudeTruth {
        AttitudeTruth {
            t_s,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: vec![0.0; 3],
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
        ModeManager::new(&timeline).expect("manager builds")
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
        ModeManager::new(&timeline).expect("manager builds")
    }

    /// Test sensor: emits a fixed measurement kind every tick, drawing one
    /// uniform per sample and logging it (draw-order/isolation probe).
    struct LoggingSensor {
        name: String,
        kind: MeasurementKind,
        draws: Arc<Mutex<Vec<f64>>>,
    }

    impl AttitudeSensor for LoggingSensor {
        fn name(&self) -> &str {
            &self.name
        }

        fn sample_rate_hz(&self) -> f64 {
            1.0
        }

        fn sample(&mut self, truth: &AttitudeTruth, rng: &mut SeededRng) -> Option<Measurement> {
            self.draws
                .lock()
                .expect("draw log lock")
                .push(rng.uniform());
            Some(Measurement {
                t_s: truth.t_s,
                kind: self.kind.clone(),
            })
        }
    }

    fn logging_sensor(
        name: &str,
        kind: MeasurementKind,
    ) -> (Box<dyn AttitudeSensor>, Arc<Mutex<Vec<f64>>>) {
        let draws = Arc::new(Mutex::new(Vec::new()));
        (
            Box::new(LoggingSensor {
                name: name.to_string(),
                kind,
                draws: Arc::clone(&draws),
            }),
            draws,
        )
    }

    fn gyro_kind(x: f64) -> MeasurementKind {
        MeasurementKind::GyroRate {
            omega_b_rad_s: [x, 0.0, 0.0],
        }
    }

    fn star_kind() -> MeasurementKind {
        MeasurementKind::StarTrackerQuaternion {
            q_bi: QUAT_IDENTITY,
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
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");
        pipeline.tick(&truth_at(0.0), 1.0).expect("tick");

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
            SEED,
        )
        .expect("pipeline builds");
        pipeline.initialize(0.0).expect("initialize");
        pipeline.tick(&truth_at(0.0), 1.0).expect("tick");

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
            SEED,
        )
        .expect("pipeline builds");
        solo.initialize(0.0).expect("initialize");
        solo.tick(&truth_at(0.0), 1.0).expect("tick");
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
        let first = pipeline.tick(&truth_at(0.0), 1.0).expect("tick at 0");
        assert!(first.mode_transition.is_none());
        assert_eq!(first.active_mode, "inertial_hold");
        let second = pipeline.tick(&truth_at(100.0), 1.0).expect("tick at 100");
        assert!(second.mode_transition.is_some());
        assert_eq!(second.active_mode, "lvlh_hold");

        // Re-initialize and restart at t = 0: the stale LVLH active mode
        // must be forgotten — no spurious transition record on the first
        // tick after the restart.
        pipeline.initialize(0.0).expect("re-initialize");
        let restarted = pipeline
            .tick(&truth_at(0.0), 1.0)
            .expect("tick after restart");
        assert!(
            restarted.mode_transition.is_none(),
            "first tick after re-initialization is a first activation, \
             not a transition out of the stale mode",
        );
        assert_eq!(restarted.active_mode, "inertial_hold");
    }

    #[test]
    fn terminal_reference_evaluates_active_mode_at_terminal_time() {
        let mut pipeline = FswPipeline::new(
            Vec::new(),
            Box::new(PerfectNav::new()),
            two_mode_manager(),
            pd_controller(),
            identity_triad_allocator(),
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
        let tick = pipeline.tick(&truth_at(100.0), 1.0).expect("tick at 100");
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
}
