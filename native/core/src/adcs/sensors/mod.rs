//! Attitude sensor seam (M5): measurement data types, the `AttitudeSensor`
//! trait sampled by the FSW pipeline, the `AocsEnvironment` facade, and the
//! concrete M5 sensor models (gyro, star tracker, magnetometer, sun sensor,
//! orbit knowledge) plus the `SensorSuiteSpec` builder.
//!
//! FROZEN conventions:
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`), single home `math/numerics/quaternion.rs`.
//! - Units: rotational SI (rad, rad/s, tesla); translational km, km/s.
//! - Determinism: sensors draw noise ONLY from the [`SeededRng`] handed
//!   into [`AttitudeSensor::sample`] (`crate::math::rng`), never the
//!   optimization RNG, and never a stream they construct themselves. That
//!   supplied stream is the sensor's OWN per-instance substream,
//!   `SeededRng::substream(master_seed, "adcs.sensors.<name>")`, derived by
//!   the FSW pipeline at assembly (`crate::adcs::pipeline::FswPipeline`).
//!   Per-sensor stream isolation keeps replay bit-identical even when
//!   other sensors are added, removed, reordered, or drop out.

pub mod environment;
pub mod gyro;
pub mod magnetometer;
pub mod orbit;
pub mod star_tracker;
pub mod suite;
pub mod sun;

pub use environment::{
    AnalyticAocsEnvironment, AocsEnvironment, AocsEnvironmentSpec, EclipseSpec,
    NullAocsEnvironment, SunModelSpec, build_aocs_environment,
};
pub use gyro::GyroSensor;
pub use magnetometer::MagnetometerSensor;
pub use orbit::OrbitKnowledgeSensor;
pub use star_tracker::StarTrackerSensor;
pub use suite::{SensorSuiteSpec, build_sensor_suite};
pub use sun::SunSensor;

use super::estimation::AttitudeTruth;
use crate::{
    math::{numerics::quaternion::Quat, rng::SeededRng},
    runtime::errors::LeibnizResult,
};

/// Frozen sensor-kind identifier for telemetry attribution (the exported
/// per-sensor telemetry names its kind with [`SensorKind::as_str`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorKind {
    /// Rate gyro (`MeasurementKind::GyroRate`).
    Gyro,
    /// Star tracker (`MeasurementKind::StarTrackerQuaternion`).
    StarTracker,
    /// Magnetometer (`MeasurementKind::MagnetometerField`).
    Magnetometer,
    /// Sun sensor (`MeasurementKind::SunVector`).
    SunSensor,
    /// Onboard orbit-knowledge channel (`MeasurementKind::OrbitState`).
    Orbit,
}

impl SensorKind {
    /// Frozen snake_case identifier used by every serialization surface
    /// (JSON payloads, Python dicts).
    pub fn as_str(&self) -> &'static str {
        match self {
            SensorKind::Gyro => "gyro",
            SensorKind::StarTracker => "star_tracker",
            SensorKind::Magnetometer => "magnetometer",
            SensorKind::SunSensor => "sun_sensor",
            SensorKind::Orbit => "orbit",
        }
    }
}

/// Kind-tagged measurement payload.
///
/// Downstream code must match exhaustively — no wildcard arms — so every
/// new variant is compile-enforced at each consumer.
#[derive(Debug, Clone, PartialEq)]
pub enum MeasurementKind {
    /// Gyro body-rate measurement, rad/s.
    GyroRate { omega_b_rad_s: [f64; 3] },
    /// Star-tracker body-to-inertial quaternion, scalar-first Hamilton,
    /// with the body-frame attitude-error covariance riding on the
    /// measurement (`r_att_rad2`: row-major 3x3, rad^2).
    StarTrackerQuaternion {
        q_bi: Quat,
        r_att_rad2: [[f64; 3]; 3],
    },
    /// Magnetometer measurement: measured body-frame field `b_b_t` (tesla),
    /// the FSW reference inertial field `b_ref_i_t` (tesla), and the
    /// per-axis noise sigma `sigma_t` (tesla).
    MagnetometerField {
        b_b_t: [f64; 3],
        b_ref_i_t: [f64; 3],
        sigma_t: f64,
    },
    /// Sun-vector measurement: measured unit body sun direction `s_b`, the
    /// reference inertial unit sun direction `s_ref_i`, and the angular
    /// sigma `sigma_rad` (rad).
    SunVector {
        s_b: [f64; 3],
        s_ref_i: [f64; 3],
        sigma_rad: f64,
    },
    /// Orbit-state measurement: inertial position (km) and velocity (km/s).
    OrbitState {
        r_i_km: [f64; 3],
        v_i_km_s: [f64; 3],
    },
}

impl MeasurementKind {
    /// The [`SensorKind`] that produces this measurement variant.
    /// Exhaustive match, no wildcard: a new variant must decide its
    /// telemetry attribution at compile time.
    pub fn sensor_kind(&self) -> SensorKind {
        match self {
            MeasurementKind::GyroRate { .. } => SensorKind::Gyro,
            MeasurementKind::StarTrackerQuaternion { .. } => SensorKind::StarTracker,
            MeasurementKind::MagnetometerField { .. } => SensorKind::Magnetometer,
            MeasurementKind::SunVector { .. } => SensorKind::SunSensor,
            MeasurementKind::OrbitState { .. } => SensorKind::Orbit,
        }
    }

    /// True iff this measurement drives estimator propagation
    /// (`AttitudeEstimator::propagate_to`) rather than the measurement
    /// update path — the frozen tick skeleton propagates BY the gyro and
    /// fuses everything else via `update`. Exhaustive match, no wildcard:
    /// a new variant must decide its routing here at compile time.
    pub fn drives_propagation(&self) -> bool {
        match self {
            MeasurementKind::GyroRate { .. } => true,
            MeasurementKind::StarTrackerQuaternion { .. } => false,
            MeasurementKind::MagnetometerField { .. } => false,
            MeasurementKind::SunVector { .. } => false,
            MeasurementKind::OrbitState { .. } => false,
        }
    }
}

/// Time-tagged sensor measurement.
#[derive(Debug, Clone, PartialEq)]
pub struct Measurement {
    /// Measurement time, seconds.
    pub t_s: f64,
    /// Sensor instance name (telemetry attribution: innovation records and
    /// dropout records name their sensor).
    pub sensor: String,
    /// Measurement payload.
    pub kind: MeasurementKind,
}

/// One sensor dropout: a scheduled sample the sensor did not produce
/// (`AttitudeSensor::sample` returned `None`), logged by the pipeline.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorDropoutRecord {
    /// Scheduled sample time, seconds.
    pub t_s: f64,
    /// Name of the sensor that dropped out.
    pub sensor: String,
}

/// One sensor's raw-measurement outcome for one control tick, recorded by
/// the pipeline at the point the FSW consumed (or missed) the sample: the
/// measurement produced at the sensor's LAST due truth sample of the tick,
/// or `None` when that due sample dropped out — exactly what the estimator
/// experienced at the tick boundary. Emitted only for sensors that were
/// due this tick (divisor-`d` sensors skip off-cadence ticks entirely).
#[derive(Debug, Clone, PartialEq)]
pub struct SensorTickSample {
    /// Sensor instance name.
    pub sensor: String,
    /// Sensor kind (telemetry attribution).
    pub kind: SensorKind,
    /// Measurement payload at the sensor's last due truth sample of the
    /// tick; `None` = that due sample dropped out (dropout / eclipse /
    /// exclusion / rate gate — the frozen per-sensor dropout semantics).
    pub measurement: Option<MeasurementKind>,
}

/// Attitude sensor seam (SENSE -> estimate -> guide -> control -> allocate).
///
/// `sample` returns `Ok(None)` when the sensor produces no sample at this tick
/// (off-cadence or dropout), while environment failures remain errors; the
/// caller logs only physical dropouts. Noise comes
/// exclusively from the supplied [`SeededRng`] substream (frozen
/// determinism convention). Environmental references (sun direction,
/// magnetic field, eclipse state) come exclusively from the supplied
/// [`AocsEnvironment`].
pub trait AttitudeSensor: Send {
    /// Sensor instance name.
    fn name(&self) -> &str;

    /// Sensor kind (telemetry attribution). No default: every sensor —
    /// including test doubles — must declare its kind at compile time.
    fn kind(&self) -> SensorKind;

    /// Nominal sample rate, Hz.
    fn sample_rate_hz(&self) -> f64;

    /// Sample the sensor against truth, drawing noise from `rng` and
    /// environmental references from `env`.
    fn sample(
        &mut self,
        truth: &AttitudeTruth,
        env: &dyn AocsEnvironment,
        rng: &mut SeededRng,
    ) -> LeibnizResult<Option<Measurement>>;

    /// Diagnostic TRUTH channel for NEES telemetry: the sensor's true
    /// (simulated) gyro bias, rad/s. Only the gyro overrides this; every
    /// other sensor keeps the honest `None` default. Never consumed by
    /// FSW logic — telemetry only.
    fn true_gyro_bias_rad_s(&self) -> Option<[f64; 3]> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test-local dropout sensor: never produces a sample and never draws
    /// from the RNG.
    struct NullSensor;

    impl AttitudeSensor for NullSensor {
        fn name(&self) -> &str {
            "null"
        }

        fn kind(&self) -> SensorKind {
            SensorKind::Gyro
        }

        fn sample_rate_hz(&self) -> f64 {
            1.0
        }

        fn sample(
            &mut self,
            _truth: &AttitudeTruth,
            _env: &dyn AocsEnvironment,
            _rng: &mut SeededRng,
        ) -> LeibnizResult<Option<Measurement>> {
            Ok(None)
        }
    }

    #[test]
    fn sensor_trait_is_object_safe() {
        let mut sensor: Box<dyn AttitudeSensor> = Box::new(NullSensor);
        assert_eq!(sensor.name(), "null");
        assert_eq!(sensor.sample_rate_hz().to_bits(), 1.0f64.to_bits());
        assert!(sensor.true_gyro_bias_rad_s().is_none());

        let truth = AttitudeTruth {
            t_s: 0.0,
            q_bi: [1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: Vec::new(),
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        };
        let mut rng = SeededRng::new(7);
        assert!(
            sensor
                .sample(&truth, &NullAocsEnvironment, &mut rng)
                .expect("sampling should succeed")
                .is_none()
        );

        // A dropout must not disturb the deterministic stream: the next
        // uniform draw matches a fresh generator's first draw bit-for-bit,
        // proving sample() made no draws.
        let mut fresh = SeededRng::new(7);
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }
}
