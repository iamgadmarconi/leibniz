//! AOCS component-kernel request (M4/M5/M6).
//!
//! `AocsComponentRunRequest` is the public Rust request for the ADCS component
//! kernel. DTO lowering and the unified simulation API compile it into an ADCS
//! component lane.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI units (rad,
//! rad/s, N*m*s); seeded RNG substreams derive from `seed` via
//! `math/rng.rs` only.

use super::super::{
    allocation::{CmgSteeringConfig, WheelAllocatorConfig},
    control::{ControllerConfig, MomentumManagerConfig, ScriptedOutputKind},
    estimation::{InitialAttitude, MekfConfig},
    guidance::{GuidanceModeConfig, ModeTimeline, SlewConfig},
    sensors::{AocsEnvironmentSpec, SensorSuiteSpec},
};
use crate::{
    dynamics::{
        attitude::{
            ReferenceOrbit, RigidBodySpec, commands::MAX_ZOH_COMMAND_TICKS,
            torques::TorqueModelConfig,
        },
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

/// Validated executable input for one closed-loop ADCS component run.
#[derive(Debug, Clone)]
pub struct AocsComponentRunRequest {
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
    /// Eigenaxis slew shaping configuration applied on guidance mode
    /// transitions (M6); `None` preserves the M5 instantaneous-reference
    /// behavior.
    pub slew: Option<SlewConfig>,
    /// CMG steering allocator configuration (M6): `Some` selects the CMG
    /// cluster as the PRIMARY torque actuator (at least 3 CMGs / gimbal
    /// states; reaction wheels become optional), `None` keeps the wheel
    /// pseudoinverse primary (at least 3 wheels).
    pub cmg_allocator: Option<CmgSteeringConfig>,
    /// Wheel momentum manager configuration (M6, MTQ/RCS desaturation);
    /// requires a non-empty wheel suite and at least one desaturation
    /// authority (MTQs plus an FSW environment field, or an RCS stage plus
    /// an RCS suite).
    pub momentum_manager: Option<MomentumManagerConfig>,
    /// Coupled orbit+attitude truth configuration (M6): `Some` exactly when
    /// `rigid_body.layout` is coupled (the two-body translational base the
    /// rigid-body decorator wraps); `None` keeps the attitude-only truth
    /// sampling the reference orbit.
    pub coupled: Option<CoupledTruthConfig>,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

/// Coupled orbit+attitude truth configuration (M6): the two-body
/// translational base the rigid-body decorator wraps.
///
/// Units: mu km^3/s^2, position km, velocity km/s, mass kg (frozen
/// translational-km convention).
#[derive(Debug, Clone, PartialEq)]
pub struct CoupledTruthConfig {
    /// Central-body gravitational parameter, km^3/s^2.
    pub mu_km3_s2: f64,
    /// Initial inertial position, km.
    pub r0_km: [f64; 3],
    /// Initial inertial velocity, km/s.
    pub v0_km_s: [f64; 3],
    /// Initial spacecraft mass, kg; `Some` selects a mass-carrying layout
    /// (RCS mass flow coupling), `None` a massless 6-state base.
    pub mass0_kg: Option<f64>,
}

impl CoupledTruthConfig {
    /// Structural validation: finite mu/state, positive-finite mass when
    /// present, plus the orbit-geometry guards REUSED from
    /// [`ReferenceOrbit::Kepler`] validation — the single home for the
    /// rectilinear / exactly-parabolic / degenerate-state rejections (the
    /// coupled two-body base would silently propagate NaN otherwise).
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.mu_km3_s2, "coupled truth config mu_km3_s2")?;
        if !is_finite_vec3(self.r0_km) {
            return Err(LeibnizError::validation(
                "coupled truth config: r0_km components must be finite",
            ));
        }
        if !is_finite_vec3(self.v0_km_s) {
            return Err(LeibnizError::validation(
                "coupled truth config: v0_km_s components must be finite",
            ));
        }
        // Single home for the orbit-geometry guards (rectilinear, exactly
        // parabolic, zero-radius): the Kepler reference-orbit validation.
        ReferenceOrbit::Kepler {
            mu_km3_s2: self.mu_km3_s2,
            r0_km: self.r0_km,
            v0_km_s: self.v0_km_s,
        }
        .validate()?;
        if let Some(mass0_kg) = self.mass0_kg {
            require_positive_finite(mass0_kg, "coupled truth config mass0_kg")?;
        }
        Ok(())
    }
}

impl AocsComponentRunRequest {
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

/// FROZEN M5 sensor-cadence and MEKF pairing rules shared by the ADCS and RPO
/// component request boundaries (mirrored by the FSW pipeline's
/// `classify_cadence`, which both lane compilers assemble):
///
/// - every gyro samples at an integer multiple `m` in `1..=100` of the
///   control rate (the truth segment's interior sub-grid multiplicity);
/// - every non-gyro sensor rate divides the control rate with an integer
///   divisor `d` in `1..=1_000_000` (due only at control-tick boundaries);
/// - `EstimatorConfig::Mekf` requires at least one gyro, and
///   `InitialAttitude::Triad` requires a divisor-one initializing sensor
///   set (a star tracker at the control rate, or a same-tick sun sensor +
///   magnetometer pair with the paired environment fields).
///
/// `label` names the owning request in the error messages ("aocs
/// simulation request" / "rpo component-run request"). Enforcing these at
/// BOTH request boundaries keeps validate/run parity: everything the FSW
/// pipeline assembly rejects at prepare is rejected at validate.
pub(crate) fn validate_fsw_cadence_rules(
    sensors: &SensorSuiteSpec,
    estimator: &EstimatorConfig,
    environment: &AocsEnvironmentSpec,
    control_dt_s: f64,
    label: &str,
) -> LeibnizResult<()> {
    let control_rate_hz = 1.0 / control_dt_s;
    for gyro in &sensors.gyros {
        let rate = gyro.sample_rate_hz();
        let ratio = rate * control_dt_s;
        let multiplicity = ratio.round();
        if multiplicity < 1.0 || (ratio - multiplicity).abs() > CADENCE_INTEGRALITY_TOL {
            return Err(LeibnizError::validation(format!(
                "{label}: gyro '{}' sample_rate_hz {rate} \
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
                "{label}: gyro '{}' sample_rate_hz {rate} \
                 Hz gives interior multiplicity {multiplicity}, above the \
                 supported maximum {MAX_INTERIOR_MULTIPLICITY} sub-samples \
                 per control tick",
                gyro.name(),
            )));
        }
    }
    let mut non_gyro_sensors: Vec<(&str, &str, f64)> = Vec::new();
    for star_tracker in &sensors.star_trackers {
        non_gyro_sensors.push((
            "star tracker",
            star_tracker.name(),
            star_tracker.sample_rate_hz(),
        ));
    }
    for magnetometer in &sensors.magnetometers {
        non_gyro_sensors.push((
            "magnetometer",
            magnetometer.name(),
            magnetometer.sample_rate_hz(),
        ));
    }
    for sun_sensor in &sensors.sun_sensors {
        non_gyro_sensors.push(("sun sensor", sun_sensor.name(), sun_sensor.sample_rate_hz()));
    }
    for (category, name, rate) in non_gyro_sensors {
        let ratio = rate * control_dt_s;
        let inverse = 1.0 / ratio;
        let divisor = inverse.round();
        if divisor < 1.0 || (inverse - divisor).abs() > CADENCE_INTEGRALITY_TOL {
            return Err(LeibnizError::validation(format!(
                "{label}: {category} '{name}' \
                 sample_rate_hz {rate} Hz does not divide the control \
                 rate {control_rate_hz} Hz (1 / (rate * control_dt_s) = \
                 {inverse} must be an integer within \
                 {CADENCE_INTEGRALITY_TOL:e}) — non-gyro sensors are due \
                 only at control-tick boundaries",
            )));
        }
        if divisor > MAX_SENSOR_DIVISOR {
            return Err(LeibnizError::validation(format!(
                "{label}: {category} '{name}' \
                 sample_rate_hz {rate} Hz gives cadence divisor \
                 {divisor}, above the supported maximum \
                 {MAX_SENSOR_DIVISOR}",
            )));
        }
    }

    // MEKF wiring rules.
    if let EstimatorConfig::Mekf(config) = estimator {
        if sensors.gyros.is_empty() {
            return Err(LeibnizError::validation(format!(
                "{label}: EstimatorConfig::Mekf requires \
                 at least one gyro in the sensor suite (the MEKF \
                 propagates by gyro measurements)",
            )));
        }
        if matches!(config.initial_attitude, InitialAttitude::Triad) {
            // TRIAD initializes from a same-epoch vector pair (or a
            // star-tracker quaternion) at the tick-0 boundary sample,
            // so the initializing sensors must be due at EVERY tick
            // boundary: divisor 1, i.e. sample rate equal to the
            // control rate.
            let divisor_one =
                |rate_hz: f64| (rate_hz * control_dt_s - 1.0).abs() <= CADENCE_INTEGRALITY_TOL;
            let star_tracker_each_tick = sensors
                .star_trackers
                .iter()
                .any(|star_tracker| divisor_one(star_tracker.sample_rate_hz()));
            let sun_each_tick = environment.sun.is_some()
                && sensors
                    .sun_sensors
                    .iter()
                    .any(|sun_sensor| divisor_one(sun_sensor.sample_rate_hz()));
            let magnetometer_each_tick = environment.magnetic_field.is_some()
                && sensors
                    .magnetometers
                    .iter()
                    .any(|magnetometer| divisor_one(magnetometer.sample_rate_hz()));
            if !(star_tracker_each_tick || (sun_each_tick && magnetometer_each_tick)) {
                return Err(LeibnizError::validation(format!(
                    "{label}: InitialAttitude::Triad \
                     needs same-tick vector pairs at tick 0 — declare \
                     either a star tracker with divisor 1 (sample rate \
                     equal to the control rate) or BOTH a sun sensor \
                     and a magnetometer with divisor 1 (plus \
                     environment.sun and environment.magnetic_field) so \
                     TRIAD can initialize at t_start",
                )));
            }
        }
    }
    Ok(())
}

impl Validatable for AocsComponentRunRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        // Structural spec validation first: layout/suite wheel- and
        // CMG-count agreement and the coupled-xor-reference-orbit rule are
        // enforced there.
        self.rigid_body.validate()?;

        // Coupled-truth pairing: `coupled` is Some exactly when the layout
        // is coupled (RigidBodySpec::validate already pairs the layout with
        // reference_orbit None), and the mass slot pairs with has_mass.
        match (&self.coupled, self.rigid_body.layout.coupled()) {
            (None, true) => {
                return Err(LeibnizError::validation(
                    "aocs component-run request: a coupled rigid_body.layout \
                     requires a coupled truth config (request.coupled) — the \
                     translational base needs mu and an initial r0/v0 state",
                ));
            }
            (Some(_), false) => {
                return Err(LeibnizError::validation(
                    "aocs component-run request: request.coupled requires a \
                     coupled rigid_body.layout — attitude-only truth samples \
                     the reference orbit instead",
                ));
            }
            _ => {}
        }
        if let Some(coupled) = &self.coupled {
            coupled.validate()?;
            if coupled.mass0_kg.is_some() != self.rigid_body.layout.has_mass() {
                return Err(LeibnizError::validation(format!(
                    "aocs component-run request: coupled.mass0_kg must be Some \
                     exactly when the layout carries a mass state (layout \
                     has_mass = {}, mass0_kg = {:?})",
                    self.rigid_body.layout.has_mass(),
                    coupled.mass0_kg,
                )));
            }
        }

        let Some(actuators) = self.rigid_body.actuators.as_ref() else {
            return Err(LeibnizError::validation(
                "aocs component-run request: rigid_body.actuators must declare an \
                 actuator suite (three-axis closed-loop control needs at least \
                 3 reaction wheels, or at least 3 CMGs with cmg_allocator)",
            ));
        };
        // Primary actuator rule: a CMG steering config selects the CMG
        // cluster as the primary (wheels become optional); otherwise the
        // wheel pseudoinverse primary needs at least 3 wheels.
        if let Some(cmg_config) = &self.cmg_allocator {
            cmg_config.validate()?;
            let gimbal_count = self.rigid_body.layout.gimbal_count();
            if gimbal_count < 3 {
                return Err(LeibnizError::validation(format!(
                    "aocs component-run request: cmg_allocator requires a layout \
                     with at least 3 gimbal states backed by a matching CMG \
                     suite (got gimbal_count {gimbal_count}); wheel-only \
                     layouts use the wheel pseudoinverse primary \
                     (cmg_allocator: None)",
                )));
            }
        } else {
            let wheel_count = actuators.reaction_wheels.len();
            if wheel_count < 3 {
                return Err(LeibnizError::validation(format!(
                    "aocs component-run request: rigid_body.actuators must declare at \
                     least 3 reaction wheels for three-axis closed-loop control \
                     (got {wheel_count})",
                )));
            }
        }
        // Magnetorquer device-count minimum surfaced at the request
        // boundary: prepare() builds an MtqAllocator whenever the suite
        // declares ANY magnetorquers, and three-axis dipole allocation
        // needs at least 3 devices. Validated requests are the executable
        // contract, so the count minimum must be enforced (and the request
        // field named) here rather than failing inside the allocator
        // constructor.
        let mtq_count = actuators.magnetorquers.len();
        if mtq_count > 0 && mtq_count < 3 {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: rigid_body.actuators.magnetorquers \
                 declares {mtq_count} magnetorquer(s), but three-axis dipole \
                 allocation needs at least 3 devices spanning three axes — \
                 declare at least 3 magnetorquers or none",
            )));
        }
        // Coupled RCS 6DOF rule surfaced at the request boundary (the
        // coupled truth constructor enforces the same invariant): the live
        // mass state divides the RCS force and integrates the mass flow.
        if self.rigid_body.layout.coupled()
            && actuators.rcs.is_some()
            && !self.rigid_body.layout.has_mass()
        {
            return Err(LeibnizError::validation(
                "aocs component-run request: an RCS suite under coupled truth \
                 requires has_mass == true on the rigid-body layout (the live \
                 mass state divides the RCS force and integrates the mass \
                 flow)",
            ));
        }

        for torque in &self.rigid_body.torques {
            if matches!(torque, TorqueModelConfig::Srp { .. }) {
                return Err(LeibnizError::validation(
                    "aocs component-run request: rigid_body.torques must not contain \
                     the Srp variant — SRP torque needs a resolved environment, \
                     and that plumbing is deferred to a later \
                     environment-resolution milestone (GravityGradient, \
                     Magnetic, Aero all build with a None environment)",
                ));
            }
        }

        if !self.q0_bi.iter().all(|component| component.is_finite()) {
            return Err(LeibnizError::validation(
                "aocs component-run request: q0_bi components must be finite",
            ));
        }
        if (quat_norm(self.q0_bi) - 1.0).abs() > UNIT_QUAT_TOL {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: q0_bi must have unit norm within \
                 {UNIT_QUAT_TOL:e} (got norm {})",
                quat_norm(self.q0_bi),
            )));
        }
        if !is_finite_vec3(self.omega0_b_rad_s) {
            return Err(LeibnizError::validation(
                "aocs component-run request: omega0_b_rad_s components must be finite",
            ));
        }

        let layout_wheel_count = self.rigid_body.layout.wheel_count();
        if self.wheel_momenta0_nms.len() != layout_wheel_count {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: wheel_momenta0_nms length {} does not \
                 match the layout wheel count {layout_wheel_count}",
                self.wheel_momenta0_nms.len(),
            )));
        }
        require_all_finite(
            &self.wheel_momenta0_nms,
            "aocs component-run request wheel_momenta0_nms",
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
                    "aocs component-run request: wheel_momenta0_nms[{index}] = \
                     {momentum} N*m*s exceeds the max_momentum_nms {} of \
                     wheel '{}' — the wheel would be saturated from tick 0 \
                     (truth applies zero motor torque while telemetry \
                     records the commanded torque)",
                    wheel.max_momentum_nms(),
                    wheel.name(),
                )));
            }
        }

        require_finite(self.t_start_s, "aocs component-run request t_start_s")?;
        require_positive_finite(self.control_dt_s, "aocs component-run request control_dt_s")?;

        if self.tick_count < 1 {
            return Err(LeibnizError::validation(
                "aocs component-run request: tick_count must be at least 1",
            ));
        }
        if self.tick_count > MAX_ZOH_COMMAND_TICKS {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: tick_count {} exceeds the supported \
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
                "aocs component-run request: t_start_s + tick_count * \
                 control_dt_s overflows f64 (t_start_s {}, control_dt_s {}, \
                 tick_count {})",
                self.t_start_s, self.control_dt_s, self.tick_count,
            )));
        }
        let grid_scale = self.t_start_s.abs().max(t_end_s.abs());
        let min_resolvable_dt_s = 4.0 * f64::EPSILON * grid_scale;
        if self.control_dt_s <= min_resolvable_dt_s {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: control_dt_s = {} s is at or below \
                 the f64 time-grid resolution for this epoch (grid times \
                 reach |t| = {grid_scale} s, requiring control_dt_s > \
                 {min_resolvable_dt_s:e} s): consecutive control-tick times \
                 would not be distinct, resolvable f64 values",
                self.control_dt_s,
            )));
        }

        if self.guidance.first_start_s() > self.t_start_s {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: guidance timeline first start {} s is \
                 after t_start_s {} s — a guidance mode must be active at every \
                 control tick",
                self.guidance.first_start_s(),
                self.t_start_s,
            )));
        }

        self.estimator.validate()?;
        self.sensors.validate()?;
        self.environment.validate()?;

        // M5 sensor cadence + MEKF TRIAD pairing (FROZEN cadence model,
        // mirrored by the FSW pipeline's classify_cadence); shared with the
        // RPO component request boundary.
        validate_fsw_cadence_rules(
            &self.sensors,
            &self.estimator,
            &self.environment,
            self.control_dt_s,
            "aocs component-run request",
        )?;

        // Sensor/environment pairings: the FSW sensor models read their
        // reference vectors from the environment facade.
        if !self.sensors.magnetometers.is_empty() && self.environment.magnetic_field.is_none() {
            return Err(LeibnizError::validation(
                "aocs component-run request: the sensor suite declares \
                 magnetometer(s) but environment.magnetic_field is None — \
                 the magnetometer model needs the environment's reference \
                 field",
            ));
        }
        if !self.sensors.sun_sensors.is_empty() && self.environment.sun.is_none() {
            return Err(LeibnizError::validation(
                "aocs component-run request: the sensor suite declares sun \
                 sensor(s) but environment.sun is None — the sun sensor \
                 model needs the environment's sun direction",
            ));
        }

        // M6 slew shaping: structural validation only (the ModeManager
        // re-validates at assembly).
        if let Some(slew) = &self.slew {
            slew.validate()?;
        }

        // M6 momentum manager: momentum to manage (a non-empty wheel suite)
        // plus at least one desaturation AUTHORITY — an MTQ path (unload
        // gain above zero, magnetorquers in the suite, and an FSW
        // environment field to steer against) or an RCS path (an RCS stage
        // configured and an RCS suite present).
        if let Some(momentum_manager) = &self.momentum_manager {
            momentum_manager.validate()?;
            if actuators.reaction_wheels.is_empty() {
                return Err(LeibnizError::validation(
                    "aocs component-run request: momentum_manager requires a \
                     non-empty reaction-wheel suite (there is no wheel \
                     momentum to manage)",
                ));
            }
            let mtq_authority = momentum_manager.k_mtq_per_s > 0.0
                && !actuators.magnetorquers.is_empty()
                && self.environment.magnetic_field.is_some();
            let rcs_authority = momentum_manager.rcs.is_some() && actuators.rcs.is_some();
            if !(mtq_authority || rcs_authority) {
                return Err(LeibnizError::validation(
                    "aocs component-run request: momentum_manager has no \
                     desaturation authority — declare either the MTQ path \
                     (k_mtq_per_s > 0, magnetorquers in the actuator suite, \
                     AND environment.magnetic_field) or the RCS path (an rcs \
                     stage config AND an RCS suite)",
                ));
            }
            // MTQ gain pairing, independent of which authority satisfied
            // the OR above: while a desat window is open the manager
            // merges the unload dipole whenever k_mtq_per_s > 0 and an
            // FSW field sample is present, and the composite allocator
            // hard-errors mid-run on a dipole without an MtqAllocator
            // (which prepare() builds only from suite magnetorquers).
            if momentum_manager.k_mtq_per_s > 0.0 && actuators.magnetorquers.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "aocs component-run request: momentum_manager.k_mtq_per_s = \
                     {} is above 0 but the actuator suite declares no \
                     magnetorquers — the staged desaturation dipole would \
                     have no MTQ allocator to realize it (set k_mtq_per_s \
                     to 0 for RCS-only desaturation, or declare \
                     magnetorquers)",
                    momentum_manager.k_mtq_per_s,
                )));
            }
            // RCS stage pairing, independent of which authority satisfied
            // the OR above: the manager stages an RCS torque request on
            // EVERY open-window tick when the rcs config is present, and
            // the composite allocator hard-errors mid-run unless an
            // RcsAllocator exists — which prepare() builds only from a
            // suite RCS system with at least 3 thrusters spanning three
            // torque axes.
            if momentum_manager.rcs.is_some() {
                match actuators.rcs.as_ref() {
                    None => {
                        return Err(LeibnizError::validation(
                            "aocs component-run request: momentum_manager.rcs is \
                             configured but rigid_body.actuators.rcs is None \
                             — the staged RCS desaturation torque needs an \
                             RCS suite to allocate onto",
                        ));
                    }
                    Some(system) => {
                        let thruster_count = system.thrusters().len();
                        if thruster_count < 3 {
                            return Err(LeibnizError::validation(format!(
                                "aocs component-run request: momentum_manager.rcs \
                                 requires at least 3 RCS thrusters for \
                                 three-axis torque allocation \
                                 (rigid_body.actuators.rcs declares \
                                 {thruster_count})",
                            )));
                        }
                    }
                }
            }
        }

        // Magnetic controller pairing: B-dot derives its dipole from the
        // FSW-side body field (the pipeline computes b_field_b_t from the
        // AOCS environment), and its dipole must be realizable by suite
        // magnetorquers.
        if matches!(self.controller, ControllerConfig::Bdot { .. }) {
            if self.environment.magnetic_field.is_none() {
                return Err(LeibnizError::validation(
                    "aocs component-run request: ControllerConfig::Bdot requires \
                     environment.magnetic_field — the pipeline derives the \
                     controller's b_field_b_t from the AOCS environment",
                ));
            }
            if actuators.magnetorquers.is_empty() {
                return Err(LeibnizError::validation(
                    "aocs component-run request: ControllerConfig::Bdot requires \
                     at least one magnetorquer in the actuator suite (its \
                     dipole command must be realizable)",
                ));
            }
        }

        // Scripted-controller dipole pairing (M7): a scripted controller
        // with output Dipole emits a dipole command every tick, and the
        // composite allocator hard-errors mid-run on a dipole without an
        // MtqAllocator — which prepare() builds only from suite
        // magnetorquers. Unlike B-dot, the ENVIRONMENT field is NOT
        // required: the scripted controller reads its field slots
        // (y[16..19]) as zeros when environment.magnetic_field is None,
        // which is legal configuration.
        if let ControllerConfig::Scripted { config } = &self.controller
            && config.output == ScriptedOutputKind::Dipole
            && actuators.magnetorquers.is_empty()
        {
            return Err(LeibnizError::validation(
                "aocs component-run request: a Scripted controller with output \
                 Dipole requires at least one magnetorquer in the actuator \
                 suite (its dipole command must be realizable by an MTQ \
                 allocator)",
            ));
        }

        // Sun-consuming guidance pairing: SunPointing anywhere in the
        // timeline needs the environment's sun direction.
        if self.environment.sun.is_none()
            && self
                .guidance
                .entries()
                .iter()
                .any(|entry| matches!(entry.mode, GuidanceModeConfig::SunPointing { .. }))
        {
            return Err(LeibnizError::validation(
                "aocs component-run request: the guidance timeline contains a \
                 SunPointing mode but environment.sun is None — sun-pointing \
                 guidance needs the environment's sun direction",
            ));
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
                "aocs component-run request: null_space_unload_per_s ({} 1/s) \
                 times control_dt_s ({} s) is {unload_per_tick}, but the \
                 discrete null-space momentum update (1 - k*dt) h bleeds \
                 momentum only for k*dt < 2 — at or above 2 the unload term \
                 sustains or grows the stored momentum instead of unloading \
                 it",
                self.allocator.null_space_unload_per_s, self.control_dt_s,
            )));
        }
        // The scripted controller's integral slots obey the SAME discrete
        // per-tick update, i_new = (1 - leak*dt) i_old + e*dt (scripted.rs
        // control() step 3), so the identical stability bound applies: at
        // leak*dt >= 2 the stored integral grows every tick until it pins
        // at the clamp and chatters. The request has both values in hand,
        // exactly as for the allocator gain above, so it rejects the
        // pairing here.
        if let ControllerConfig::Scripted { config } = &self.controller {
            let leak_per_tick = config.integral_leak_per_s * self.control_dt_s;
            if leak_per_tick >= 2.0 {
                return Err(LeibnizError::validation(format!(
                    "aocs component-run request: the scripted controller's \
                     integral_leak_per_s ({} 1/s) times control_dt_s ({} s) \
                     is {leak_per_tick}, but the discrete integral update \
                     (1 - leak*dt) i + e*dt bleeds the stored integral only \
                     for leak*dt < 2 — at or above 2 the integral slots \
                     grow every tick until they pin at integral_limit_rad_s",
                    config.integral_leak_per_s, self.control_dt_s,
                )));
            }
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
            control::{BdotConfig, PdGains, RcsDesatConfig, ScriptedControllerConfig},
            guidance::ModeTimelineEntry,
        },
        dynamics::attitude::ActuatorSuiteSpec,
        environment::{eclipse::EclipseModel, magnetics::MagneticFieldConfig},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{
                CmgSpec, GyroSpec, MagnetometerSpec, MagnetorquerSpec, MassProperties,
                ReactionWheelSpec, StarTrackerSpec,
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
            cmgs: Vec::new(),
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

    fn base_request() -> AocsComponentRunRequest {
        AocsComponentRunRequest {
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
            integrator: AocsComponentRunRequest::default_integrator(),
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            coupled: None,
            seed: 42,
        }
    }

    /// Assert the request is rejected with a validation error whose message
    /// contains every needle.
    fn expect_validation_containing(request: AocsComponentRunRequest, needles: &[&str]) {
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

    /// Coupled config for the base 7000-km circular orbit.
    fn coupled_config(mass0_kg: Option<f64>) -> CoupledTruthConfig {
        CoupledTruthConfig {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
            mass0_kg,
        }
    }

    /// Base request reshaped onto a coupled layout (no reference orbit).
    fn coupled_request(has_mass: bool, mass0_kg: Option<f64>) -> AocsComponentRunRequest {
        let mut request = base_request();
        request.rigid_body.layout =
            RigidBodyLayout::new(true, has_mass, 3, 0).expect("coupled layout builds");
        request.rigid_body.reference_orbit = None;
        request.coupled = Some(coupled_config(mass0_kg));
        request
    }

    #[test]
    fn coupled_layout_and_coupled_config_must_pair() {
        // Happy path: coupled layout plus a coupled config validates.
        coupled_request(false, None)
            .validate()
            .expect("coupled request validates");
        coupled_request(true, Some(500.0))
            .validate()
            .expect("coupled mass-carrying request validates");

        // Coupled layout WITHOUT a coupled config.
        let mut missing = coupled_request(false, None);
        missing.coupled = None;
        expect_validation_containing(missing, &["coupled", "request.coupled"]);

        // Coupled config on an attitude-only layout.
        let mut extra = base_request();
        extra.coupled = Some(coupled_config(None));
        expect_validation_containing(extra, &["request.coupled", "attitude-only"]);
    }

    #[test]
    fn coupled_mass_slot_must_pair_with_has_mass() {
        // mass0 present without a mass state.
        expect_validation_containing(
            coupled_request(false, Some(500.0)),
            &["mass0_kg", "has_mass"],
        );
        // mass state without mass0.
        expect_validation_containing(coupled_request(true, None), &["mass0_kg", "has_mass"]);
    }

    #[test]
    fn coupled_config_reuses_the_kepler_orbit_geometry_guards() {
        // Rectilinear (v0 parallel to r0): the Kepler single home rejects.
        let mut rectilinear = coupled_request(false, None);
        rectilinear.coupled = Some(CoupledTruthConfig {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [1.0, 0.0, 0.0],
            mass0_kg: None,
        });
        expect_validation_containing(rectilinear, &["rectilinear"]);

        // Non-finite state components are named.
        let mut non_finite = coupled_request(false, None);
        non_finite.coupled = Some(CoupledTruthConfig {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [f64::NAN, 0.0, 0.0],
            v0_km_s: [0.0, 7.5, 0.0],
            mass0_kg: None,
        });
        expect_validation_containing(non_finite, &["r0_km", "finite"]);
    }

    #[test]
    fn coupled_rcs_without_mass_state_rejected_naming_has_mass() {
        let mut request = coupled_request(false, None);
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
        expect_validation_containing(request, &["RCS", "has_mass"]);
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
        // The message must say the plumbing is deferred to a later
        // milestone — NOT promise it "arrives with the M7 transport
        // milestone" (M7 shipped without it).
        expect_validation_containing(request, &["Srp", "environment", "deferred"]);
    }

    /// Wheel suite plus a magnetorquer triad and its truth-side field.
    fn suite_with_mtqs(max_dipole_a_m2: f64) -> ActuatorSuiteSpec {
        let mut actuators = suite(3);
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        actuators.magnetorquers = axes
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                MagnetorquerSpec::new(format!("mtq-{i}"), axis, max_dipole_a_m2)
                    .expect("mtq spec builds")
            })
            .collect();
        actuators.magnetic_field = Some(dipole_field());
        actuators
    }

    fn dipole_field() -> MagneticFieldConfig {
        MagneticFieldConfig::Dipole {
            epoch_decimal_year: 2025.0,
            gmst0_rad: 0.0,
        }
    }

    #[test]
    fn mtq_and_rcs_suites_are_allowed_in_attitude_only_truth() {
        // MTQs (with the mandatory truth-side field) validate.
        let mut with_mtqs = base_request();
        with_mtqs.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        with_mtqs
            .validate()
            .expect("a magnetorquer suite validates in attitude-only truth");

        // Attitude-only RCS stays torque-only (M3 semantics) and validates.
        let mut with_rcs = base_request();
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
        with_rcs.rigid_body.actuators = Some(actuators);
        with_rcs
            .validate()
            .expect("an RCS suite validates in attitude-only truth");
    }

    #[test]
    fn bdot_requires_environment_field_and_magnetorquers() {
        let bdot = ControllerConfig::Bdot {
            config: BdotConfig {
                gain_a_m2_s_per_t: 2.0e6,
                filter_time_constant_s: 20.0,
            },
        };

        // No environment field: rejected naming the environment seam.
        let mut no_field = base_request();
        no_field.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        no_field.controller = bdot.clone();
        expect_validation_containing(no_field, &["Bdot", "environment.magnetic_field"]);

        // Environment field but no magnetorquers: dipole unrealizable.
        let mut no_mtqs = base_request();
        no_mtqs.environment.magnetic_field = Some(dipole_field());
        no_mtqs.controller = bdot.clone();
        expect_validation_containing(no_mtqs, &["Bdot", "magnetorquer"]);

        // Both present: validates.
        let mut wired = base_request();
        wired.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        wired.environment.magnetic_field = Some(dipole_field());
        wired.controller = bdot;
        wired
            .validate()
            .expect("a fully wired B-dot request validates");
    }

    /// Scripted controller config emitting the given output kind (trivial
    /// zero expressions; the pairing rule only reads the output kind).
    fn scripted_controller(output: ScriptedOutputKind) -> ControllerConfig {
        ControllerConfig::Scripted {
            config: ScriptedControllerConfig {
                tau_x: "0".to_string(),
                tau_y: "0".to_string(),
                tau_z: "0".to_string(),
                params: Vec::new(),
                output,
                integral_leak_per_s: 0.0,
                integral_limit_rad_s: 1.0,
                output_limit: [1.0; 3],
            },
        }
    }

    #[test]
    fn scripted_dipole_requires_magnetorquers_but_not_the_environment_field() {
        // Dipole output with no magnetorquers: rejected naming the
        // magnetorquer requirement.
        let mut no_mtqs = base_request();
        no_mtqs.controller = scripted_controller(ScriptedOutputKind::Dipole);
        expect_validation_containing(no_mtqs, &["Scripted", "Dipole", "magnetorquer"]);

        // A 3-MTQ suite (with its mandatory truth-side field) validates —
        // even though environment.magnetic_field stays None: the scripted
        // controller reads its field slots as zeros, which is legal.
        let mut wired = base_request();
        wired.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        wired.controller = scripted_controller(ScriptedOutputKind::Dipole);
        assert!(wired.environment.magnetic_field.is_none());
        wired
            .validate()
            .expect("a Scripted-Dipole request with suite magnetorquers validates");

        // BodyTorque output needs no magnetorquers at all.
        let mut torque = base_request();
        torque.controller = scripted_controller(ScriptedOutputKind::BodyTorque);
        torque
            .validate()
            .expect("a Scripted-BodyTorque request validates without magnetorquers");
    }

    /// The scripted integral leak obeys the same discrete-stability bound
    /// as the allocator's null-space unload gain: leak*dt must stay below
    /// 2 or the per-tick update (1 - leak*dt) i + e*dt grows the stored
    /// integral instead of bleeding it.
    #[test]
    fn scripted_integral_leak_times_control_dt_at_or_above_two_rejected() {
        let scripted_with_leak = |leak_per_s: f64, control_dt_s: f64| {
            let mut request = base_request();
            request.control_dt_s = control_dt_s;
            let mut controller = scripted_controller(ScriptedOutputKind::BodyTorque);
            if let ControllerConfig::Scripted { config } = &mut controller {
                config.integral_leak_per_s = leak_per_s;
            }
            request.controller = controller;
            request
        };

        // leak 3.0 * dt 1.0 = 3 >= 2: rejected naming both fields.
        expect_validation_containing(
            scripted_with_leak(3.0, 1.0),
            &["integral_leak_per_s", "control_dt_s", "leak*dt"],
        );
        // leak 0.5 * dt 5.0 = 2.5 >= 2: the pairing (not either value
        // alone) is what must be rejected.
        expect_validation_containing(
            scripted_with_leak(0.5, 5.0),
            &["integral_leak_per_s", "control_dt_s"],
        );
        // leak 0.5 * dt 1.0 = 0.5 < 2: validates.
        scripted_with_leak(0.5, 1.0)
            .validate()
            .expect("a stable scripted leak/dt pairing validates");
    }

    /// Spanning RCS system: the first `count` thrusters of a 4-thruster
    /// fixture whose torque columns span three axes from count 3 up
    /// (geometry mirrored from the composite allocator tests).
    fn rcs_system(count: usize) -> PropulsionSystem {
        let thruster = |name: &str, position: [f64; 3], direction: [f64; 3]| {
            ThrusterSpec::new(name, position, direction, 10.0, 220.0).expect("thruster builds")
        };
        let all = vec![
            thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            thruster("t2", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            thruster("t3", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            thruster("t4", [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
        ];
        PropulsionSystem::new(
            vec![FuelTank::new("tank", 5.0).expect("tank builds")],
            all.into_iter().take(count).collect(),
            vec![0; count],
        )
        .expect("propulsion builds")
    }

    #[test]
    fn one_or_two_magnetorquers_rejected_at_the_request_boundary() {
        // The suite spec accepts any non-empty magnetorquer set, but
        // prepare() builds an MtqAllocator whenever ANY magnetorquers are
        // declared and three-axis dipole allocation needs at least 3: the
        // request boundary must reject the count, naming the field.
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.magnetorquers = vec![
            MagnetorquerSpec::new("mtq-x", [1.0, 0.0, 0.0], 20.0).expect("mtq builds"),
            MagnetorquerSpec::new("mtq-y", [0.0, 1.0, 0.0], 20.0).expect("mtq builds"),
        ];
        actuators.magnetic_field = Some(dipole_field());
        request.rigid_body.actuators = Some(actuators);
        expect_validation_containing(
            request,
            &["rigid_body.actuators.magnetorquers", "at least 3"],
        );
    }

    #[test]
    fn momentum_manager_rcs_stage_without_an_rcs_suite_rejected() {
        // MTQ authority is satisfied, so the authority OR passes — but an
        // RCS stage with no RCS suite would abort mid-run at the first
        // open desat window (the composite has no RcsAllocator for the
        // staged torque request).
        let mut request = base_request();
        request.rigid_body.actuators = Some(suite_with_mtqs(100.0));
        request.environment.magnetic_field = Some(dipole_field());
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(request, &["momentum_manager.rcs", "actuators.rcs"]);
    }

    #[test]
    fn momentum_manager_rcs_stage_with_fewer_than_three_thrusters_rejected() {
        // An RCS desat stage needs three-axis torque authority: the
        // allocator prepare() builds requires at least 3 thrusters, so
        // the request boundary must reject the count, naming the field.
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(rcs_system(2));
        request.rigid_body.actuators = Some(actuators);
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.0,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(request, &["momentum_manager.rcs", "at least 3"]);
    }

    #[test]
    fn momentum_manager_positive_mtq_gain_without_suite_mtqs_rejected() {
        // RCS authority is satisfied, so the authority OR passes — but a
        // positive MTQ gain with no suite magnetorquers would merge a
        // desat dipole the composite cannot allocate the moment a window
        // opens with an FSW field sample present (the environment field
        // can exist independently, e.g. for a magnetometer).
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(rcs_system(4));
        request.rigid_body.actuators = Some(actuators);
        request.environment.magnetic_field = Some(dipole_field());
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(request, &["k_mtq_per_s", "magnetorquer"]);

        // Zeroing the gain makes it a valid RCS-only pairing.
        let mut rcs_only = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(rcs_system(4));
        rcs_only.rigid_body.actuators = Some(actuators);
        rcs_only.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.0,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        rcs_only
            .validate()
            .expect("an RCS-only momentum manager over a spanning suite validates");
    }

    #[test]
    fn momentum_manager_requires_wheels_and_an_authority() {
        let manager = MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: None,
        };

        // MTQ authority (gain + suite MTQs + environment field): validates.
        let mut wired = base_request();
        wired.rigid_body.actuators = Some(suite_with_mtqs(100.0));
        wired.environment.magnetic_field = Some(dipole_field());
        wired.momentum_manager = Some(manager.clone());
        wired
            .validate()
            .expect("MTQ-authority momentum manager validates");

        // MTQs in the suite but NO environment field: no authority.
        let mut no_env_field = base_request();
        no_env_field.rigid_body.actuators = Some(suite_with_mtqs(100.0));
        no_env_field.momentum_manager = Some(manager.clone());
        expect_validation_containing(no_env_field, &["momentum_manager", "authority"]);

        // Environment field but no MTQs in the suite: no authority.
        let mut no_mtqs = base_request();
        no_mtqs.environment.magnetic_field = Some(dipole_field());
        no_mtqs.momentum_manager = Some(manager);
        expect_validation_containing(no_mtqs, &["momentum_manager", "authority"]);

        // An RCS stage config without an RCS suite: no authority. The MTQ
        // gain is zeroed, so the config itself needs the rcs stage.
        let mut rcs_config_only = base_request();
        rcs_config_only.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.0,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(rcs_config_only, &["momentum_manager", "authority"]);
    }

    #[test]
    fn momentum_manager_without_wheels_rejected() {
        // A CMG-only layout: momentum manager has no wheel momentum to
        // manage.
        let mut request = base_request();
        request.rigid_body.layout =
            RigidBodyLayout::new(false, false, 0, 4).expect("cmg layout builds");
        request.rigid_body.actuators = Some(cmg_suite(4));
        request.wheel_momenta0_nms = Vec::new();
        request.cmg_allocator = Some(CmgSteeringConfig {
            lambda0_n2m2s2: 0.01,
            singularity_measure_scale: 0.5,
        });
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: None,
        });
        expect_validation_containing(request, &["momentum_manager", "wheel"]);
    }

    /// CMG-only actuator suite (pyramid geometry mirrored from
    /// `dynamics/attitude/composition.rs` tests).
    fn cmg_suite(count: usize) -> ActuatorSuiteSpec {
        ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: (0..count)
                .map(|j| {
                    let psi = std::f64::consts::FRAC_PI_2 * j as f64;
                    let beta = 54.73_f64.to_radians();
                    CmgSpec::new(
                        format!("cmg-{j}"),
                        [beta.sin() * psi.cos(), beta.sin() * psi.sin(), beta.cos()],
                        [-psi.sin(), psi.cos(), 0.0],
                        5.0,
                        1.5,
                        None,
                    )
                    .expect("cmg spec builds")
                })
                .collect(),
        }
    }

    #[test]
    fn cmg_allocator_pairing_rules() {
        // cmg_allocator on a wheel-only layout (no gimbal states) rejected.
        let mut wheel_only = base_request();
        wheel_only.cmg_allocator = Some(CmgSteeringConfig {
            lambda0_n2m2s2: 0.01,
            singularity_measure_scale: 0.5,
        });
        expect_validation_containing(wheel_only, &["cmg_allocator", "gimbal"]);

        // A 4-CMG layout with the steering config validates, wheels absent
        // (the wheel primary rule is waived).
        let mut cmg_request = base_request();
        cmg_request.rigid_body.layout =
            RigidBodyLayout::new(false, false, 0, 4).expect("cmg layout builds");
        cmg_request.rigid_body.actuators = Some(cmg_suite(4));
        cmg_request.wheel_momenta0_nms = Vec::new();
        cmg_request.cmg_allocator = Some(CmgSteeringConfig {
            lambda0_n2m2s2: 0.01,
            singularity_measure_scale: 0.5,
        });
        cmg_request
            .validate()
            .expect("a wheel-free CMG request validates");
    }

    #[test]
    fn sun_pointing_timeline_without_environment_sun_rejected() {
        let mut request = base_request();
        request.guidance = ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::SunPointing {
                boresight_b: [1.0, 0.0, 0.0],
                secondary_b: [0.0, 1.0, 0.0],
            },
        }])
        .expect("timeline builds");
        expect_validation_containing(request, &["SunPointing", "environment.sun"]);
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
        expect_validation_containing(over, &["wheel_momenta0_nms[1]", "max_momentum_nms", "rw-1"]);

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
