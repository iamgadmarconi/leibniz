//! Sensor-suite specification and builder (M5, owned by m5-vector-sensors).
//!
//! `SensorSuiteSpec` is the declarative request-side description of every
//! onboard attitude sensor; `build_sensor_suite` lowers it into the boxed
//! `AttitudeSensor` list handed to the FSW pipeline. The empty suite (the
//! `Default`) builds an empty list — the M4-equivalent behavior.
//!
//! FROZEN determinism contracts:
//! - Sensor names are unique across ALL categories (after trimming):
//!   per-sensor RNG substreams derive from names
//!   (`SeededRng::substream(seed, "adcs.sensors.<name>")`), and the fixed
//!   orbit-knowledge name participates.
//! - All gyros share one bitwise-identical `sample_rate_hz`: the pipeline
//!   derives ONE interior sub-grid from the gyro rate.
//! - Build order is frozen — gyros, star trackers, magnetometers, sun
//!   sensors, orbit sensor last (declaration order inside each category):
//!   pipeline routing picks the FIRST gyro measurement per truth sample.

use std::collections::HashSet;

use super::{
    AttitudeSensor,
    gyro::GyroSensor,
    magnetometer::MagnetometerSensor,
    orbit::{ORBIT_KNOWLEDGE_SENSOR_NAME, OrbitKnowledgeSensor},
    star_tracker::StarTrackerSensor,
    sun::SunSensor,
};
use crate::{
    mission::attitude::{
        GyroSpec, MAX_ATTITUDE_SENSOR_CHANNELS, MagnetometerSpec, OrbitKnowledgeSpec,
        StarTrackerSpec, SunSensorSpec,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Declarative sensor-suite specification (hardware specs live in
/// `crate::mission::attitude`, the single spec home).
#[derive(Debug, Clone, Default)]
pub struct SensorSuiteSpec {
    /// Rate gyros.
    pub gyros: Vec<GyroSpec>,
    /// Star trackers.
    pub star_trackers: Vec<StarTrackerSpec>,
    /// Magnetometers.
    pub magnetometers: Vec<MagnetometerSpec>,
    /// Sun sensors.
    pub sun_sensors: Vec<SunSensorSpec>,
    /// Onboard orbit-knowledge channel, if any.
    pub orbit: Option<OrbitKnowledgeSpec>,
}

impl SensorSuiteSpec {
    /// Aggregate number of declared sensor channels across every category.
    pub fn sensor_count(&self) -> LeibnizResult<usize> {
        self.gyros
            .len()
            .checked_add(self.star_trackers.len())
            .and_then(|value| value.checked_add(self.magnetometers.len()))
            .and_then(|value| value.checked_add(self.sun_sensors.len()))
            .and_then(|value| value.checked_add(usize::from(self.orbit.is_some())))
            .ok_or_else(|| LeibnizError::validation("sensor-suite count arithmetic overflowed"))
    }

    /// True iff the suite declares no sensors at all (the M4-equivalent
    /// empty suite).
    pub fn is_empty(&self) -> bool {
        self.gyros.is_empty()
            && self.star_trackers.is_empty()
            && self.magnetometers.is_empty()
            && self.sun_sensors.is_empty()
            && self.orbit.is_none()
    }

    /// Structural validation of the suite specification: every spec
    /// validates, all gyros share one bitwise-identical sample rate, and
    /// sensor names are unique across all categories (trimmed; the fixed
    /// `orbit_knowledge` name participates).
    pub fn validate(&self) -> LeibnizResult<()> {
        let sensor_count = self.sensor_count()?;
        if sensor_count > MAX_ATTITUDE_SENSOR_CHANNELS {
            return Err(LeibnizError::validation(format!(
                "sensor suite has {sensor_count} channels, exceeding ceiling {MAX_ATTITUDE_SENSOR_CHANNELS}"
            )));
        }
        for gyro in &self.gyros {
            gyro.validate()?;
        }
        for star_tracker in &self.star_trackers {
            star_tracker.validate()?;
        }
        for magnetometer in &self.magnetometers {
            magnetometer.validate()?;
        }
        for sun_sensor in &self.sun_sensors {
            sun_sensor.validate()?;
        }
        if let Some(orbit) = &self.orbit {
            orbit.validate()?;
        }

        // One interior sub-grid per tick: every gyro must sample at the
        // SAME rate (bitwise equal — no tolerance, this is a determinism
        // contract, not a numerical one).
        if let Some(first) = self.gyros.first() {
            for gyro in &self.gyros[1..] {
                if gyro.sample_rate_hz().to_bits() != first.sample_rate_hz().to_bits() {
                    return Err(LeibnizError::validation(format!(
                        "sensor suite gyro '{}' sample_rate_hz {} Hz differs from gyro '{}' at \
                         {} Hz; all gyros must share one identical sample rate (the pipeline \
                         derives one interior sub-grid from the gyro rate)",
                        gyro.name(),
                        gyro.sample_rate_hz(),
                        first.name(),
                        first.sample_rate_hz(),
                    )));
                }
            }
        }

        // Cross-category unique names (trimmed): per-sensor RNG substreams
        // derive from names, so a duplicate would alias two noise streams
        // (same style as `mission::spacecraft::has_duplicate_names`, but
        // spanning every category and reporting the offending name).
        let mut all_names: Vec<(&str, &str)> = Vec::new();
        for gyro in &self.gyros {
            all_names.push((gyro.name(), "gyro"));
        }
        for star_tracker in &self.star_trackers {
            all_names.push((star_tracker.name(), "star tracker"));
        }
        for magnetometer in &self.magnetometers {
            all_names.push((magnetometer.name(), "magnetometer"));
        }
        for sun_sensor in &self.sun_sensors {
            all_names.push((sun_sensor.name(), "sun sensor"));
        }
        if self.orbit.is_some() {
            all_names.push((ORBIT_KNOWLEDGE_SENSOR_NAME, "orbit knowledge"));
        }
        let mut seen: HashSet<&str> = HashSet::with_capacity(all_names.len());
        for (name, category) in &all_names {
            let trimmed = name.trim();
            if !seen.insert(trimmed) {
                return Err(LeibnizError::validation(format!(
                    "sensor suite {category} name '{trimmed}' duplicates another sensor's name; \
                     sensor names must be unique across all categories (per-sensor RNG \
                     substreams derive from names)"
                )));
            }
        }

        Ok(())
    }
}

/// Lower a sensor-suite spec into the boxed sensor list for the FSW
/// pipeline. `control_dt_s` is the control tick length in seconds (cadence
/// anchor; the orbit sensor samples every tick at `1.0 / control_dt_s`).
///
/// Build order is FROZEN (a determinism contract): gyros, star trackers,
/// magnetometers, sun sensors, orbit sensor last, declaration order inside
/// each category — the pipeline routes the FIRST gyro measurement per
/// truth sample to estimator propagation.
pub fn build_sensor_suite(
    spec: &SensorSuiteSpec,
    control_dt_s: f64,
) -> LeibnizResult<Vec<Box<dyn AttitudeSensor>>> {
    if !control_dt_s.is_finite() || control_dt_s <= 0.0 {
        return Err(LeibnizError::validation(
            "sensor suite control_dt_s must be a finite positive number",
        ));
    }
    spec.validate()?;

    let mut sensors: Vec<Box<dyn AttitudeSensor>> = Vec::new();
    for gyro in &spec.gyros {
        sensors.push(Box::new(GyroSensor::new(gyro)?));
    }
    for star_tracker in &spec.star_trackers {
        sensors.push(Box::new(StarTrackerSensor::new(star_tracker)?));
    }
    for magnetometer in &spec.magnetometers {
        sensors.push(Box::new(MagnetometerSensor::new(magnetometer)?));
    }
    for sun_sensor in &spec.sun_sensors {
        sensors.push(Box::new(SunSensor::new(sun_sensor)?));
    }
    if let Some(orbit) = &spec.orbit {
        sensors.push(Box::new(OrbitKnowledgeSensor::new(
            orbit,
            1.0 / control_dt_s,
        )?));
    }
    Ok(sensors)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gyro(name: &str, rate_hz: f64) -> GyroSpec {
        GyroSpec::new(name, rate_hz, 1.0e-5, 1.0e-7, 1.0e-4, None).expect("gyro spec")
    }

    #[test]
    fn empty_suite_builds_empty_sensor_list() {
        let spec = SensorSuiteSpec::default();
        assert!(spec.is_empty());
        spec.validate().expect("empty suite validates");
        let sensors = build_sensor_suite(&spec, 1.0).expect("empty suite builds");
        assert!(sensors.is_empty());
    }

    #[test]
    fn rejects_non_positive_control_dt() {
        let spec = SensorSuiteSpec::default();
        assert!(build_sensor_suite(&spec, 0.0).is_err());
        assert!(build_sensor_suite(&spec, -1.0).is_err());
        assert!(build_sensor_suite(&spec, f64::NAN).is_err());
    }

    #[test]
    fn orbit_sensor_samples_every_control_tick() {
        let spec = SensorSuiteSpec {
            orbit: Some(OrbitKnowledgeSpec::Truth),
            ..SensorSuiteSpec::default()
        };
        let sensors = build_sensor_suite(&spec, 0.25).expect("suite builds");
        assert_eq!(sensors.len(), 1);
        assert_eq!(sensors[0].name(), "orbit_knowledge");
        assert_eq!(sensors[0].sample_rate_hz().to_bits(), 4.0f64.to_bits());
    }

    #[test]
    fn duplicate_gyro_names_are_rejected_with_name_in_message() {
        let spec = SensorSuiteSpec {
            gyros: vec![gyro("imu", 50.0), gyro(" imu ", 50.0)],
            ..SensorSuiteSpec::default()
        };
        let message = spec.validate().expect_err("duplicate names").to_string();
        assert!(
            message.contains("imu"),
            "message must name the sensor: {message}"
        );
    }

    #[test]
    fn orbit_knowledge_fixed_name_participates_in_uniqueness() {
        let spec = SensorSuiteSpec {
            gyros: vec![gyro("orbit_knowledge", 50.0)],
            orbit: Some(OrbitKnowledgeSpec::Truth),
            ..SensorSuiteSpec::default()
        };
        let message = spec.validate().expect_err("duplicate names").to_string();
        assert!(
            message.contains("orbit_knowledge"),
            "message must name the sensor: {message}"
        );
    }
}
