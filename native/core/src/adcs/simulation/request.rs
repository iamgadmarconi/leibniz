//! AOCS closed-loop simulation request (M4).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad, rad/s, N*m*s); seeded RNG
//! substreams derive from `seed` via `math/rng.rs` only.

use super::super::{
    allocation::WheelAllocatorConfig,
    control::ControllerConfig,
    estimation::{InitialAttitude, MekfConfig},
    guidance::ModeTimeline,
    sensors::{AocsEnvironmentSpec, SensorSuiteSpec},
};
use crate::{
    dynamics::{
        attitude::{RigidBodySpec, commands::MAX_ZOH_COMMAND_TICKS, torques::TorqueModelConfig},
        integrators::{IntegratorConfig, IntegratorMethod, validate_steps, validate_tol},
    },
    math::numerics::{math::is_finite_vec3, quaternion::quat_norm},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            Validatable, Validated, require_all_finite, require_finite, require_positive_finite,
        },
    },
};

/// Maximum allowed deviation of the initial quaternion norm from unity.
const UNIT_QUAT_TOL: f64 = 1e-9;

/// Absolute tolerance for the integer sensor-cadence checks (FROZEN
/// cadence model, mirrored by the FSW pipeline's `classify_cadence`).
const CADENCE_INTEGRALITY_TOL: f64 = 1.0e-6;

/// Maximum interior gyro multiplicity `m` (FROZEN cadence model: every
/// gyro shares one rate `m x` the control rate, integer `m` in `1..=100`).
const MAX_INTERIOR_MULTIPLICITY: f64 = 100.0;

/// Maximum cadence divisor `d` for non-gyro sensors (FROZEN cadence model:
/// every non-gyro sensor rate divides the control rate, integer `d` in
/// `1..=1_000_000`).
const MAX_SENSOR_DIVISOR: f64 = 1_000_000.0;

/// Validated executable input for one closed-loop AOCS simulation.
#[derive(Debug, Clone)]
pub struct AocsSimulationRequest {
    /// Rigid-body truth dynamics spec (attitude-only layout).
    pub rigid_body: RigidBodySpec,
    /// Initial body-to-inertial quaternion, scalar-first Hamilton.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta0_nms: Vec<f64>,
    /// Simulation start time, seconds.
    pub t_start_s: f64,
    /// Control tick length, seconds.
    pub control_dt_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Estimator configuration.
    pub estimator: EstimatorConfig,
    /// Sensor suite specification (the `Default` empty suite means no
    /// sensors, the M4-equivalent behavior).
    pub sensors: SensorSuiteSpec,
    /// AOCS environment specification (the `Default` all-`None` spec
    /// builds the null environment).
    pub environment: AocsEnvironmentSpec,
    /// Guidance mode timeline.
    pub guidance: ModeTimeline,
    /// Controller configuration.
    pub controller: ControllerConfig,
    /// Torque allocator configuration.
    pub allocator: WheelAllocatorConfig,
    /// Truth-segment integrator configuration.
    pub integrator: IntegratorConfig,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

impl AocsSimulationRequest {
    /// Default truth-segment integrator configuration: the plan-frozen
    /// DOP853 values mirrored from `tests/attitude_actuators_m3.rs`.
    pub fn default_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 4,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: 1.0e6,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        }
    }
}

/// Estimator configuration: the explicit debug estimator, deliberately NOT
/// a `Default` so requests must name it (plan decision: closed-loop results
/// are never silently produced with perfect knowledge).
#[derive(Debug, Clone)]
pub enum EstimatorConfig {
    /// Perfect navigation (truth echoed as the estimate).
    PerfectNav,
    /// Multiplicative EKF (M5, `crate::adcs::estimation::mekf`).
    Mekf(MekfConfig),
}

impl EstimatorConfig {
    /// Structural validation of the estimator configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            EstimatorConfig::PerfectNav => Ok(()),
            EstimatorConfig::Mekf(config) => config.validate(),
        }
    }
}

impl Validatable for AocsSimulationRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        // Structural spec validation first: layout/suite wheel-count
        // agreement and gimbal_count == 0 are enforced there.
        self.rigid_body.validate()?;

        if self.rigid_body.layout.coupled() {
            return Err(LeibnizError::validation(
                "aocs simulation request: rigid_body.layout must not be coupled — the \
                 M4 closed loop is attitude-only and coupled truth arrives M6",
            ));
        }

        let Some(actuators) = self.rigid_body.actuators.as_ref() else {
            return Err(LeibnizError::validation(
                "aocs simulation request: rigid_body.actuators must declare a \
                 reaction-wheel suite (three-axis closed-loop control needs at \
                 least 3 wheels)",
            ));
        };
        let wheel_count = actuators.reaction_wheels.len();
        if wheel_count < 3 {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: rigid_body.actuators must declare at \
                 least 3 reaction wheels for three-axis closed-loop control \
                 (got {wheel_count})",
            )));
        }
        if !actuators.magnetorquers.is_empty() || actuators.rcs.is_some() {
            return Err(LeibnizError::validation(
                "aocs simulation request: rigid_body.actuators must carry no \
                 magnetorquers and no rcs — MTQ and RCS allocation arrive M6",
            ));
        }

        for torque in &self.rigid_body.torques {
            if matches!(torque, TorqueModelConfig::Srp { .. }) {
                return Err(LeibnizError::validation(
                    "aocs simulation request: rigid_body.torques must not contain \
                     the Srp variant — SRP torque needs a resolved environment; \
                     environment plumbing arrives with the coupled-truth milestone \
                     (GravityGradient, Magnetic, Aero all build with a None \
                     environment)",
                ));
            }
        }

        if !self.q0_bi.iter().all(|component| component.is_finite()) {
            return Err(LeibnizError::validation(
                "aocs simulation request: q0_bi components must be finite",
            ));
        }
        if (quat_norm(self.q0_bi) - 1.0).abs() > UNIT_QUAT_TOL {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: q0_bi must have unit norm within \
                 {UNIT_QUAT_TOL:e} (got norm {})",
                quat_norm(self.q0_bi),
            )));
        }
        if !is_finite_vec3(self.omega0_b_rad_s) {
            return Err(LeibnizError::validation(
                "aocs simulation request: omega0_b_rad_s components must be finite",
            ));
        }

        let layout_wheel_count = self.rigid_body.layout.wheel_count();
        if self.wheel_momenta0_nms.len() != layout_wheel_count {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: wheel_momenta0_nms length {} does not \
                 match the layout wheel count {layout_wheel_count}",
                self.wheel_momenta0_nms.len(),
            )));
        }
        require_all_finite(
            &self.wheel_momenta0_nms,
            "aocs simulation request wheel_momenta0_nms",
        )?;
        // Initial wheel momenta must respect each wheel's momentum limit:
        // the truth dynamics zeroes motor torque commanded into a saturated
        // wheel while the FSW allocator knows only the torque limit, so a
        // wheel starting beyond its limit would make telemetry silently
        // diverge from truth (commanded/achieved torque recorded, zero
        // torque applied) from tick 0. RigidBodySpec::validate has already
        // enforced suite/layout wheel-count agreement, so the zip is total.
        for (index, (momentum, wheel)) in self
            .wheel_momenta0_nms
            .iter()
            .zip(&actuators.reaction_wheels)
            .enumerate()
        {
            if momentum.abs() > wheel.max_momentum_nms() {
                return Err(LeibnizError::validation(format!(
                    "aocs simulation request: wheel_momenta0_nms[{index}] = \
                     {momentum} N*m*s exceeds the max_momentum_nms {} of \
                     wheel '{}' — the wheel would be saturated from tick 0 \
                     (truth applies zero motor torque while telemetry \
                     records the commanded torque)",
                    wheel.max_momentum_nms(),
                    wheel.name(),
                )));
            }
        }

        require_finite(self.t_start_s, "aocs simulation request t_start_s")?;
        require_positive_finite(self.control_dt_s, "aocs simulation request control_dt_s")?;

        if self.tick_count < 1 {
            return Err(LeibnizError::validation(
                "aocs simulation request: tick_count must be at least 1",
            ));
        }
        if self.tick_count > MAX_ZOH_COMMAND_TICKS {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: tick_count {} exceeds the supported \
                 limit of {MAX_ZOH_COMMAND_TICKS} (every tick becomes one truth \
                 integration segment)",
                self.tick_count,
            )));
        }

        // The control tick must be resolvable on the f64 time grid across
        // the whole run: tick times are t_k = t_start_s + k * control_dt_s.
        // When control_dt_s falls near or below the floating-point
        // resolution (ulp) at either end of the grid, consecutive tick
        // times collapse to the same f64 (or leave the integrator an
        // unresolvable sliver) and the run dies mid-flight with a
        // misleading truth-corruption or step-underflow diagnosis. Reject
        // at the request boundary instead, with a 4-ulp margin (mirroring
        // the strictly-increasing guard on timeline starts).
        let t_end_s = self.t_start_s + self.tick_count as f64 * self.control_dt_s;
        if !t_end_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: t_start_s + tick_count * \
                 control_dt_s overflows f64 (t_start_s {}, control_dt_s {}, \
                 tick_count {})",
                self.t_start_s, self.control_dt_s, self.tick_count,
            )));
        }
        let grid_scale = self.t_start_s.abs().max(t_end_s.abs());
        let min_resolvable_dt_s = 4.0 * f64::EPSILON * grid_scale;
        if self.control_dt_s <= min_resolvable_dt_s {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: control_dt_s = {} s is at or below \
                 the f64 time-grid resolution for this epoch (grid times \
                 reach |t| = {grid_scale} s, requiring control_dt_s > \
                 {min_resolvable_dt_s:e} s): consecutive control-tick times \
                 would not be distinct, resolvable f64 values",
                self.control_dt_s,
            )));
        }

        if self.guidance.first_start_s() > self.t_start_s {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: guidance timeline first start {} s is \
                 after t_start_s {} s — a guidance mode must be active at every \
                 control tick",
                self.guidance.first_start_s(),
                self.t_start_s,
            )));
        }

        self.estimator.validate()?;
        self.sensors.validate()?;
        self.environment.validate()?;

        // M5 sensor cadence (FROZEN cadence model, mirrored by the FSW
        // pipeline's classify_cadence): every gyro samples at an integer
        // multiple m in 1..=100 of the control rate — the truth segment's
        // interior sub-grid multiplicity — and every non-gyro sensor rate
        // divides the control rate with an integer divisor d in
        // 1..=1_000_000 (due only at control-tick boundaries).
        let control_rate_hz = 1.0 / self.control_dt_s;
        for gyro in &self.sensors.gyros {
            let rate = gyro.sample_rate_hz();
            let ratio = rate * self.control_dt_s;
            let multiplicity = ratio.round();
            if multiplicity < 1.0 || (ratio - multiplicity).abs() > CADENCE_INTEGRALITY_TOL {
                return Err(LeibnizError::validation(format!(
                    "aocs simulation request: gyro '{}' sample_rate_hz {rate} \
                     Hz is not an integer multiple of the control rate \
                     {control_rate_hz} Hz (rate * control_dt_s = {ratio} must \
                     be an integer within {CADENCE_INTEGRALITY_TOL:e}) — the \
                     truth segment's interior sub-grid derives from the gyro \
                     rate",
                    gyro.name(),
                )));
            }
            if multiplicity > MAX_INTERIOR_MULTIPLICITY {
                return Err(LeibnizError::validation(format!(
                    "aocs simulation request: gyro '{}' sample_rate_hz {rate} \
                     Hz gives interior multiplicity {multiplicity}, above the \
                     supported maximum {MAX_INTERIOR_MULTIPLICITY} sub-samples \
                     per control tick",
                    gyro.name(),
                )));
            }
        }
        let mut non_gyro_sensors: Vec<(&str, &str, f64)> = Vec::new();
        for star_tracker in &self.sensors.star_trackers {
            non_gyro_sensors.push((
                "star tracker",
                star_tracker.name(),
                star_tracker.sample_rate_hz(),
            ));
        }
        for magnetometer in &self.sensors.magnetometers {
            non_gyro_sensors.push((
                "magnetometer",
                magnetometer.name(),
                magnetometer.sample_rate_hz(),
            ));
        }
        for sun_sensor in &self.sensors.sun_sensors {
            non_gyro_sensors.push(("sun sensor", sun_sensor.name(), sun_sensor.sample_rate_hz()));
        }
        for (category, name, rate) in non_gyro_sensors {
            let ratio = rate * self.control_dt_s;
            let inverse = 1.0 / ratio;
            let divisor = inverse.round();
            if divisor < 1.0 || (inverse - divisor).abs() > CADENCE_INTEGRALITY_TOL {
                return Err(LeibnizError::validation(format!(
                    "aocs simulation request: {category} '{name}' \
                     sample_rate_hz {rate} Hz does not divide the control \
                     rate {control_rate_hz} Hz (1 / (rate * control_dt_s) = \
                     {inverse} must be an integer within \
                     {CADENCE_INTEGRALITY_TOL:e}) — non-gyro sensors are due \
                     only at control-tick boundaries",
                )));
            }
            if divisor > MAX_SENSOR_DIVISOR {
                return Err(LeibnizError::validation(format!(
                    "aocs simulation request: {category} '{name}' \
                     sample_rate_hz {rate} Hz gives cadence divisor \
                     {divisor}, above the supported maximum \
                     {MAX_SENSOR_DIVISOR}",
                )));
            }
        }

        // Sensor/environment pairings: the FSW sensor models read their
        // reference vectors from the environment facade.
        if !self.sensors.magnetometers.is_empty() && self.environment.magnetic_field.is_none() {
            return Err(LeibnizError::validation(
                "aocs simulation request: the sensor suite declares \
                 magnetometer(s) but environment.magnetic_field is None — \
                 the magnetometer model needs the environment's reference \
                 field",
            ));
        }
        if !self.sensors.sun_sensors.is_empty() && self.environment.sun.is_none() {
            return Err(LeibnizError::validation(
                "aocs simulation request: the sensor suite declares sun \
                 sensor(s) but environment.sun is None — the sun sensor \
                 model needs the environment's sun direction",
            ));
        }

        // MEKF wiring rules.
        if let EstimatorConfig::Mekf(config) = &self.estimator {
            if self.sensors.gyros.is_empty() {
                return Err(LeibnizError::validation(
                    "aocs simulation request: EstimatorConfig::Mekf requires \
                     at least one gyro in the sensor suite (the MEKF \
                     propagates by gyro measurements)",
                ));
            }
            if matches!(config.initial_attitude, InitialAttitude::Triad) {
                // TRIAD initializes from a same-epoch vector pair (or a
                // star-tracker quaternion) at the tick-0 boundary sample,
                // so the initializing sensors must be due at EVERY tick
                // boundary: divisor 1, i.e. sample rate equal to the
                // control rate.
                let divisor_one = |rate_hz: f64| {
                    (rate_hz * self.control_dt_s - 1.0).abs() <= CADENCE_INTEGRALITY_TOL
                };
                let star_tracker_each_tick = self
                    .sensors
                    .star_trackers
                    .iter()
                    .any(|star_tracker| divisor_one(star_tracker.sample_rate_hz()));
                let sun_each_tick = self.environment.sun.is_some()
                    && self
                        .sensors
                        .sun_sensors
                        .iter()
                        .any(|sun_sensor| divisor_one(sun_sensor.sample_rate_hz()));
                let magnetometer_each_tick = self.environment.magnetic_field.is_some()
                    && self
                        .sensors
                        .magnetometers
                        .iter()
                        .any(|magnetometer| divisor_one(magnetometer.sample_rate_hz()));
                if !(star_tracker_each_tick || (sun_each_tick && magnetometer_each_tick)) {
                    return Err(LeibnizError::validation(
                        "aocs simulation request: InitialAttitude::Triad \
                         needs same-tick vector pairs at tick 0 — declare \
                         either a star tracker with divisor 1 (sample rate \
                         equal to the control rate) or BOTH a sun sensor \
                         and a magnetometer with divisor 1 (plus \
                         environment.sun and environment.magnetic_field) so \
                         TRIAD can initialize at t_start",
                    ));
                }
            }
        }

        self.controller.validate()?;
        self.allocator.validate()?;
        // Discrete-time stability of the null-space momentum unload: the
        // allocator's never-grows-momentum invariant is continuous-time,
        // but the closed loop holds the unload torque over one control
        // tick, mapping the null-space momentum to (1 - k*dt) h per tick.
        // That bleeds only for k*dt < 2: at exactly 2 the momentum flips
        // sign forever, above 2 it GROWS until the torque clamp and the
        // wheels chatter at full torque indefinitely. The request has both
        // the gain and the tick in hand, so it must reject the pairing.
        let unload_per_tick = self.allocator.null_space_unload_per_s * self.control_dt_s;
        if unload_per_tick >= 2.0 {
            return Err(LeibnizError::validation(format!(
                "aocs simulation request: null_space_unload_per_s ({} 1/s) \
                 times control_dt_s ({} s) is {unload_per_tick}, but the \
                 discrete null-space momentum update (1 - k*dt) h bleeds \
                 momentum only for k*dt < 2 — at or above 2 the unload term \
                 sustains or grows the stored momentum instead of unloading \
                 it",
                self.allocator.null_space_unload_per_s, self.control_dt_s,
            )));
        }
        validate_tol(self.integrator.rtol, self.integrator.atol)?;
        validate_steps(
            self.integrator.max_step,
            self.integrator.min_step,
            self.integrator.max_steps,
        )?;

        Ok(Validated::new(self))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            control::PdGains,
            guidance::{GuidanceModeConfig, ModeTimelineEntry},
        },
        dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit},
        environment::{eclipse::EclipseModel, magnetics::MagneticFieldConfig},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{
                GyroSpec, MagnetometerSpec, MagnetorquerSpec, MassProperties, ReactionWheelSpec,
                StarTrackerSpec,
            },
            scenario::BodyId,
            spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        },
        runtime::{
            rigid_body_layout::RigidBodyLayout,
            units::{AreaM2, BodyRadiusKm},
        },
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn mass_properties() -> MassProperties {
        MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds")
    }

    fn wheel(name: &str, axis: [f64; 3]) -> ReactionWheelSpec {
        ReactionWheelSpec::new(name, axis, 0.2, 50.0, 0.05).expect("wheel spec builds")
    }

    /// Body-axis wheel suite: x, y, z (then repeats for count > 3).
    fn suite(count: usize) -> ActuatorSuiteSpec {
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        ActuatorSuiteSpec {
            reaction_wheels: (0..count)
                .map(|i| wheel(&format!("rw-{i}"), axes[i % 3]))
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
        }
    }

    fn kepler() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    fn rigid_body(wheels: u8) -> RigidBodySpec {
        RigidBodySpec {
            mass_properties: mass_properties(),
            layout: RigidBodyLayout::new(false, false, wheels, 0).expect("layout builds"),
            torques: Vec::new(),
            reference_orbit: Some(kepler()),
            actuators: Some(suite(wheels as usize)),
        }
    }

    fn timeline_at(start_s: f64) -> ModeTimeline {
        ModeTimeline::new(vec![ModeTimelineEntry {
            start_s,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        }])
        .expect("timeline builds")
    }

    fn base_request() -> AocsSimulationRequest {
        AocsSimulationRequest {
            rigid_body: rigid_body(3),
            q0_bi: QUAT_IDENTITY,
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; 3],
            t_start_s: 0.0,
            control_dt_s: 1.0,
            tick_count: 10,
            estimator: EstimatorConfig::PerfectNav,
            sensors: SensorSuiteSpec::default(),
            environment: AocsEnvironmentSpec::default(),
            guidance: timeline_at(0.0),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.1; 3],
                    kd_nms_per_rad: [1.0; 3],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsSimulationRequest::default_integrator(),
            seed: 42,
        }
    }

    /// Assert the request is rejected with a validation error whose message
    /// contains every needle.
    fn expect_validation_containing(request: AocsSimulationRequest, needles: &[&str]) {
        let err = match request.validate() {
            Ok(_) => panic!("request must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected LeibnizError::Validation, got {err:?}"
        );
        let msg = err.to_string();
        for needle in needles {
            assert!(
                msg.contains(needle),
                "error message {msg:?} does not contain {needle:?}"
            );
        }
    }

    #[test]
    fn well_formed_request_validates() {
        base_request().validate().expect("baseline validates");
    }

    #[test]
    fn coupled_layout_rejected_until_m6() {
        let mut request = base_request();
        request.rigid_body.layout =
            RigidBodyLayout::new(true, false, 3, 0).expect("coupled layout builds");
        request.rigid_body.reference_orbit = None;
        expect_validation_containing(request, &["M6", "attitude-only"]);
    }

    #[test]
    fn srp_torque_config_rejected_without_environment() {
        let mut request = base_request();
        request.rigid_body.torques = vec![TorqueModelConfig::Srp {
            occulting_body: BodyId::new("earth").expect("body id builds"),
            cr: 1.2,
            area_m2: AreaM2::new(2.0),
            cp_offset_b_m: [0.3, -0.2, 0.5],
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Conical,
        }];
        expect_validation_containing(request, &["Srp", "environment"]);
    }

    #[test]
    fn mtq_in_suite_rejected_until_m6() {
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.magnetorquers =
            vec![MagnetorquerSpec::new("mtq-x", [1.0, 0.0, 0.0], 20.0).expect("mtq spec builds")];
        actuators.magnetic_field = Some(MagneticFieldConfig::Dipole {
            epoch_decimal_year: 2025.0,
            gmst0_rad: 0.0,
        });
        request.rigid_body.actuators = Some(actuators);
        expect_validation_containing(request, &["M6"]);
    }

    #[test]
    fn rcs_in_suite_rejected_until_m6() {
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(
            PropulsionSystem::new(
                vec![FuelTank::new("tank", 10.0).expect("tank builds")],
                vec![
                    ThrusterSpec::new("thr", [0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 1.0, 220.0)
                        .expect("thruster builds"),
                ],
                vec![0],
            )
            .expect("propulsion system builds"),
        );
        request.rigid_body.actuators = Some(actuators);
        expect_validation_containing(request, &["M6"]);
    }

    #[test]
    fn fewer_than_three_wheels_rejected() {
        let mut request = base_request();
        request.rigid_body = rigid_body(2);
        request.wheel_momenta0_nms = vec![0.0; 2];
        expect_validation_containing(request, &["at least 3", "got 2"]);
    }

    #[test]
    fn tick_count_bounds_rejected() {
        let mut zero = base_request();
        zero.tick_count = 0;
        expect_validation_containing(zero, &["tick_count", "at least 1"]);

        let mut oversized = base_request();
        oversized.tick_count = MAX_ZOH_COMMAND_TICKS + 1;
        expect_validation_containing(oversized, &["tick_count", "limit"]);
    }

    #[test]
    fn non_unit_q0_rejected() {
        let mut request = base_request();
        request.q0_bi = [1.01, 0.0, 0.0, 0.0];
        expect_validation_containing(request, &["q0_bi", "unit norm"]);

        let mut non_finite = base_request();
        non_finite.q0_bi = [f64::NAN, 0.0, 0.0, 0.0];
        expect_validation_containing(non_finite, &["q0_bi", "finite"]);
    }

    #[test]
    fn timeline_starting_after_t_start_rejected() {
        let mut request = base_request();
        request.guidance = timeline_at(10.0);
        expect_validation_containing(request, &["guidance timeline", "t_start_s"]);
    }

    #[test]
    fn wheel_momenta_length_mismatch_rejected() {
        let mut request = base_request();
        request.wheel_momenta0_nms = vec![0.0; 2];
        expect_validation_containing(request, &["wheel_momenta0_nms", "wheel count 3"]);
    }

    #[test]
    fn wheel_momenta_beyond_spec_limit_rejected() {
        // The fixture wheels carry max_momentum_nms = 50.
        let mut over = base_request();
        over.wheel_momenta0_nms = vec![0.0, 60.0, 0.0];
        expect_validation_containing(
            over,
            &["wheel_momenta0_nms[1]", "max_momentum_nms", "rw-1"],
        );

        let mut negative_over = base_request();
        negative_over.wheel_momenta0_nms = vec![-50.001, 0.0, 0.0];
        expect_validation_containing(negative_over, &["wheel_momenta0_nms[0]"]);

        // Exactly at the limit is allowed (saturated but consistent).
        let mut at_limit = base_request();
        at_limit.wheel_momenta0_nms = vec![50.0, -50.0, 0.0];
        at_limit
            .validate()
            .expect("momenta at exactly the limit validate");
    }

    #[test]
    fn unstable_null_space_unload_gain_rejected() {
        // k * dt = 2.5: the discrete null-space update (1 - k*dt) h grows.
        let mut unstable = base_request();
        unstable.control_dt_s = 5.0;
        unstable.allocator.null_space_unload_per_s = 0.5;
        expect_validation_containing(
            unstable,
            &["null_space_unload_per_s", "control_dt_s", "k*dt"],
        );

        // k * dt = 2 exactly: momentum flips sign forever, never bleeds.
        let mut marginal = base_request();
        marginal.control_dt_s = 1.0;
        marginal.allocator.null_space_unload_per_s = 2.0;
        expect_validation_containing(marginal, &["null_space_unload_per_s"]);

        // k * dt < 2 is stable and accepted.
        let mut stable = base_request();
        stable.control_dt_s = 1.0;
        stable.allocator.null_space_unload_per_s = 1.9;
        stable.validate().expect("stable unload gain validates");
    }

    fn gyro_at(rate_hz: f64) -> GyroSpec {
        GyroSpec::new("imu", rate_hz, 1.0e-4, 1.0e-6, 1.0e-4, None).expect("gyro spec builds")
    }

    fn mekf_config(initial_attitude: InitialAttitude) -> MekfConfig {
        MekfConfig {
            sigma_v_rad_per_sqrt_s: 1.0e-4,
            sigma_u_rad_per_s_per_sqrt_s: 1.0e-6,
            initial_attitude,
            sigma_att0_rad: 1.0e-2,
            sigma_bias0_rad_s: 1.0e-4,
            gate_chi2: None,
        }
    }

    #[test]
    fn gyro_rate_not_integer_multiple_of_control_rate_rejected() {
        // 33 Hz gyro at 10 Hz ticks: rate * control_dt_s = 3.3.
        let mut request = base_request();
        request.control_dt_s = 0.1;
        request.sensors.gyros = vec![gyro_at(33.0)];
        expect_validation_containing(request, &["gyro 'imu'", "33", "integer"]);

        // 1010x the control rate: integer but above the multiplicity cap.
        let mut oversized = base_request();
        oversized.control_dt_s = 0.1;
        oversized.sensors.gyros = vec![gyro_at(10_100.0)];
        expect_validation_containing(oversized, &["gyro 'imu'", "maximum"]);
    }

    #[test]
    fn non_gyro_rate_not_dividing_control_rate_rejected() {
        // 3 Hz star tracker at 10 Hz ticks: 1/(rate*dt) = 3.33...
        let mut request = base_request();
        request.control_dt_s = 0.1;
        request.sensors.star_trackers = vec![
            StarTrackerSpec::new("st", 3.0, QUAT_IDENTITY, 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)
                .expect("star tracker spec builds"),
        ];
        expect_validation_containing(request, &["star tracker 'st'", "divide"]);
    }

    #[test]
    fn magnetometer_without_magnetic_field_rejected() {
        let mut request = base_request();
        request.sensors.magnetometers = vec![
            MagnetometerSpec::new("mag", 1.0, 1.0e-7, [0.0; 3], None)
                .expect("magnetometer spec builds"),
        ];
        expect_validation_containing(request, &["magnetometer", "magnetic_field"]);
    }

    #[test]
    fn mekf_without_gyro_rejected() {
        let mut request = base_request();
        request.estimator =
            EstimatorConfig::Mekf(mekf_config(InitialAttitude::Quaternion(QUAT_IDENTITY)));
        expect_validation_containing(request, &["Mekf", "gyro"]);
    }

    #[test]
    fn triad_without_same_tick_vector_sources_rejected() {
        // A gyro alone cannot seed TRIAD.
        let mut request = base_request();
        request.sensors.gyros = vec![gyro_at(1.0)];
        request.estimator = EstimatorConfig::Mekf(mekf_config(InitialAttitude::Triad));
        expect_validation_containing(request, &["TRIAD", "same-tick"]);

        // A star tracker at the control rate (divisor 1) satisfies the
        // rule.
        let mut with_star = base_request();
        with_star.sensors.gyros = vec![gyro_at(1.0)];
        with_star.sensors.star_trackers = vec![
            StarTrackerSpec::new("st", 1.0, QUAT_IDENTITY, 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)
                .expect("star tracker spec builds"),
        ];
        with_star.estimator = EstimatorConfig::Mekf(mekf_config(InitialAttitude::Triad));
        with_star
            .validate()
            .expect("a divisor-1 star tracker enables TRIAD initialization");

        // A star tracker slower than the control rate (divisor 2) does
        // NOT satisfy it: it is not guaranteed at tick 0's boundary pair
        // partner cadence for later re-initialization semantics.
        let mut slow_star = base_request();
        slow_star.sensors.gyros = vec![gyro_at(1.0)];
        slow_star.sensors.star_trackers = vec![
            StarTrackerSpec::new("st", 0.5, QUAT_IDENTITY, 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)
                .expect("star tracker spec builds"),
        ];
        slow_star.estimator = EstimatorConfig::Mekf(mekf_config(InitialAttitude::Triad));
        expect_validation_containing(slow_star, &["TRIAD", "same-tick"]);
    }

    #[test]
    fn control_dt_below_time_grid_resolution_rejected() {
        // dt far below the ulp of t_start: tick times collapse bitwise.
        let mut collapsed = base_request();
        collapsed.t_start_s = 1.0e15;
        collapsed.control_dt_s = 1.0e-3;
        expect_validation_containing(collapsed, &["control_dt_s", "resolution"]);

        // dt barely above the ulp of t_start (0.125 at 1e15): distinct
        // times but an unresolvable sliver — the 4-ulp margin catches it.
        let mut sliver = base_request();
        sliver.t_start_s = 1.0e15;
        sliver.control_dt_s = 0.1;
        expect_validation_containing(sliver, &["control_dt_s", "resolution"]);

        // A comfortably resolvable dt at the same epoch is accepted.
        let mut fine = base_request();
        fine.t_start_s = 1.0e15;
        fine.control_dt_s = 10.0;
        fine.validate().expect("resolvable dt validates");

        // Overflowing grids are named explicitly (10 ticks of 1e308 s).
        let mut overflow = base_request();
        overflow.control_dt_s = 1.0e308;
        expect_validation_containing(overflow, &["overflows"]);
    }
}
