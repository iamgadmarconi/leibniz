//! Attitude sensor seam (M4 contract, M5-ready): measurement data types and
//! the `AttitudeSensor` trait sampled by the FSW pipeline.
//!
//! No sensor models ship in M4; concrete implementations (gyro, star
//! tracker, ...) arrive in M5 behind this frozen seam.
//!
//! FROZEN conventions:
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`), single home `math/numerics/quaternion.rs`.
//! - Units: rotational SI (rad, rad/s); translational km, km/s.
//! - Determinism: sensors draw noise ONLY from the [`SeededRng`] handed
//!   into [`AttitudeSensor::sample`] (`crate::math::rng`), never the
//!   optimization RNG, and never a stream they construct themselves. That
//!   supplied stream is the sensor's OWN per-instance substream,
//!   `SeededRng::substream(master_seed, "adcs.sensors.<name>")`, derived by
//!   the FSW pipeline at assembly (`crate::adcs::pipeline::FswPipeline`).
//!   Per-sensor stream isolation keeps replay bit-identical even when
//!   other sensors are added, removed, reordered, or drop out.

use super::estimation::AttitudeTruth;
use crate::math::{numerics::quaternion::Quat, rng::SeededRng};

/// Kind-tagged measurement payload.
///
/// M5 extends this enum (magnetometer field, sun vector, ...). Downstream
/// code must match exhaustively — no wildcard arms — so every new variant
/// is compile-enforced at each consumer.
#[derive(Debug, Clone, PartialEq)]
pub enum MeasurementKind {
    /// Gyro body-rate measurement, rad/s.
    GyroRate { omega_b_rad_s: [f64; 3] },
    /// Star-tracker body-to-inertial quaternion, scalar-first Hamilton.
    StarTrackerQuaternion { q_bi: Quat },
}

impl MeasurementKind {
    /// True iff this measurement drives estimator propagation
    /// (`AttitudeEstimator::propagate_to`) rather than the measurement
    /// update path — the frozen tick skeleton propagates BY the gyro and
    /// fuses everything else via `update`. Exhaustive match, no wildcard:
    /// a new variant must decide its routing here at compile time.
    pub fn drives_propagation(&self) -> bool {
        match self {
            MeasurementKind::GyroRate { .. } => true,
            MeasurementKind::StarTrackerQuaternion { .. } => false,
        }
    }
}

/// Time-tagged sensor measurement.
#[derive(Debug, Clone, PartialEq)]
pub struct Measurement {
    /// Measurement time, seconds.
    pub t_s: f64,
    /// Measurement payload.
    pub kind: MeasurementKind,
}

/// Attitude sensor seam (SENSE -> estimate -> guide -> control -> allocate).
///
/// `sample` returns `None` when the sensor produces no sample at this tick
/// (off-cadence or dropout); the caller logs dropouts in M5. Noise comes
/// exclusively from the supplied [`SeededRng`] substream (frozen
/// determinism convention).
pub trait AttitudeSensor: Send {
    /// Sensor instance name.
    fn name(&self) -> &str;

    /// Nominal sample rate, Hz.
    fn sample_rate_hz(&self) -> f64;

    /// Sample the sensor against truth, drawing noise from `rng`.
    fn sample(&mut self, truth: &AttitudeTruth, rng: &mut SeededRng) -> Option<Measurement>;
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

        fn sample_rate_hz(&self) -> f64 {
            1.0
        }

        fn sample(&mut self, _truth: &AttitudeTruth, _rng: &mut SeededRng) -> Option<Measurement> {
            None
        }
    }

    #[test]
    fn sensor_trait_is_object_safe() {
        let mut sensor: Box<dyn AttitudeSensor> = Box::new(NullSensor);
        assert_eq!(sensor.name(), "null");
        assert_eq!(sensor.sample_rate_hz().to_bits(), 1.0f64.to_bits());

        let truth = AttitudeTruth {
            t_s: 0.0,
            q_bi: [1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        };
        let mut rng = SeededRng::new(7);
        assert!(sensor.sample(&truth, &mut rng).is_none());

        // A dropout must not disturb the deterministic stream: the next
        // uniform draw matches a fresh generator's first draw bit-for-bit,
        // proving sample() made no draws.
        let mut fresh = SeededRng::new(7);
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }
}
