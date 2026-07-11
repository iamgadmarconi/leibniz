//! Raw per-sensor measurement telemetry: one channel per configured
//! attitude sensor, recorded by the closed-loop simulation service at the
//! point the FSW consumed (or missed) each sample.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad/s, tesla); translational km,
//! km/s (the orbit channel's frozen escape hatch). Channel layout: one row
//! per control tick AT WHICH THE SENSOR WAS DUE (divisor-`d` sensors carry
//! rows only for their due ticks), NO terminal row — sensor telemetry is
//! FSW-tick cadenced, like the navigation telemetry. `valid[i]` is false
//! when the sensor's due sample dropped out (dropout / eclipse / exclusion
//! / rate gate); an invalid row REPEATS the last valid measurement (the
//! kind's hold seed before any valid sample: identity quaternion for the
//! star tracker, zeros elsewhere) — consumers must gate on `valid`, the
//! measurement arrays never invent fresh readings.
//!
//! BOUNDARY-SAMPLE SEMANTICS (frozen): for sensors sampling FASTER than
//! the control tick (gyro-cadence `EverySubSample` channels), each row's
//! measurement and `valid` flag reflect ONLY the tick-boundary sub-sample
//! — interior sub-sample outcomes are not represented here. The navigation
//! dropout ledger (`NavTelemetry::dropouts`) records EVERY sub-sample
//! dropout, so its per-sensor counts can legitimately exceed (or, when
//! only interior sub-samples drop, disagree with) the number of
//! `valid = false` rows in this channel. Reconcile dropout statistics
//! against the nav ledger, not this mask.

use crate::{
    adcs::sensors::{MeasurementKind, SensorKind, SensorTickSample},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Kind-specific measurement arrays of one sensor channel (rows parallel
/// to the owning [`SensorTelemetry::times_s`]).
#[derive(Debug, Clone, PartialEq)]
pub enum SensorTelemetryData {
    /// Gyro: measured body angular rate, rad/s.
    Gyro {
        /// Measured body rate per row, rad/s.
        omega_meas_b_rad_s: Vec<[f64; 3]>,
    },
    /// Star tracker: measured body-to-inertial quaternion, scalar-first
    /// Hamilton.
    StarTracker {
        /// Measured attitude per row.
        q_meas_bi: Vec<[f64; 4]>,
    },
    /// Magnetometer: measured body-frame magnetic field, tesla.
    Magnetometer {
        /// Measured body field per row, tesla.
        b_meas_b_t: Vec<[f64; 3]>,
    },
    /// Sun sensor: measured unit body sun direction.
    SunSensor {
        /// Measured unit sun direction per row, body frame.
        sun_meas_b: Vec<[f64; 3]>,
    },
    /// Orbit knowledge: measured inertial position (km) and velocity
    /// (km/s) — the frozen translational escape hatch.
    Orbit {
        /// Measured inertial position per row, km.
        r_meas_i_km: Vec<[f64; 3]>,
        /// Measured inertial velocity per row, km/s.
        v_meas_i_km_s: Vec<[f64; 3]>,
    },
}

impl SensorTelemetryData {
    /// Empty data block for `kind`, with the row capacity hint.
    fn empty(kind: SensorKind, capacity: usize) -> Self {
        match kind {
            SensorKind::Gyro => SensorTelemetryData::Gyro {
                omega_meas_b_rad_s: Vec::with_capacity(capacity),
            },
            SensorKind::StarTracker => SensorTelemetryData::StarTracker {
                q_meas_bi: Vec::with_capacity(capacity),
            },
            SensorKind::Magnetometer => SensorTelemetryData::Magnetometer {
                b_meas_b_t: Vec::with_capacity(capacity),
            },
            SensorKind::SunSensor => SensorTelemetryData::SunSensor {
                sun_meas_b: Vec::with_capacity(capacity),
            },
            SensorKind::Orbit => SensorTelemetryData::Orbit {
                r_meas_i_km: Vec::with_capacity(capacity),
                v_meas_i_km_s: Vec::with_capacity(capacity),
            },
        }
    }

    /// Number of recorded rows.
    fn len(&self) -> usize {
        match self {
            SensorTelemetryData::Gyro { omega_meas_b_rad_s } => omega_meas_b_rad_s.len(),
            SensorTelemetryData::StarTracker { q_meas_bi } => q_meas_bi.len(),
            SensorTelemetryData::Magnetometer { b_meas_b_t } => b_meas_b_t.len(),
            SensorTelemetryData::SunSensor { sun_meas_b } => sun_meas_b.len(),
            SensorTelemetryData::Orbit { r_meas_i_km, .. } => r_meas_i_km.len(),
        }
    }

    /// Push one measured row. Rejects a measurement whose variant does not
    /// match this channel's kind (a sensor emitting a foreign kind is a
    /// wiring defect, reported loudly).
    fn push_measurement(&mut self, sensor: &str, kind: &MeasurementKind) -> LeibnizResult<()> {
        match (self, kind) {
            (
                SensorTelemetryData::Gyro { omega_meas_b_rad_s },
                MeasurementKind::GyroRate { omega_b_rad_s },
            ) => {
                omega_meas_b_rad_s.push(*omega_b_rad_s);
                Ok(())
            }
            (
                SensorTelemetryData::StarTracker { q_meas_bi },
                MeasurementKind::StarTrackerQuaternion { q_bi, .. },
            ) => {
                q_meas_bi.push(*q_bi);
                Ok(())
            }
            (
                SensorTelemetryData::Magnetometer { b_meas_b_t },
                MeasurementKind::MagnetometerField { b_b_t, .. },
            ) => {
                b_meas_b_t.push(*b_b_t);
                Ok(())
            }
            (
                SensorTelemetryData::SunSensor { sun_meas_b },
                MeasurementKind::SunVector { s_b, .. },
            ) => {
                sun_meas_b.push(*s_b);
                Ok(())
            }
            (
                SensorTelemetryData::Orbit {
                    r_meas_i_km,
                    v_meas_i_km_s,
                },
                MeasurementKind::OrbitState { r_i_km, v_i_km_s },
            ) => {
                r_meas_i_km.push(*r_i_km);
                v_meas_i_km_s.push(*v_i_km_s);
                Ok(())
            }
            (data, kind) => Err(LeibnizError::validation(format!(
                "sensor telemetry recorder: sensor {sensor:?} declared kind \
                 {:?} but produced a {:?} measurement",
                match data {
                    SensorTelemetryData::Gyro { .. } => SensorKind::Gyro,
                    SensorTelemetryData::StarTracker { .. } => SensorKind::StarTracker,
                    SensorTelemetryData::Magnetometer { .. } => SensorKind::Magnetometer,
                    SensorTelemetryData::SunSensor { .. } => SensorKind::SunSensor,
                    SensorTelemetryData::Orbit { .. } => SensorKind::Orbit,
                },
                kind.sensor_kind(),
            ))),
        }
    }

    /// Push one HELD row for an invalid (dropped-out) tick: the last
    /// recorded row, or the kind's hold seed before any row exists
    /// (identity quaternion for the star tracker — a zero quaternion is
    /// degenerate — zeros elsewhere). The paired `valid = false` flag is
    /// authoritative; held rows never invent fresh readings.
    fn push_held(&mut self) {
        match self {
            SensorTelemetryData::Gyro { omega_meas_b_rad_s } => {
                let held = omega_meas_b_rad_s.last().copied().unwrap_or([0.0; 3]);
                omega_meas_b_rad_s.push(held);
            }
            SensorTelemetryData::StarTracker { q_meas_bi } => {
                let held = q_meas_bi.last().copied().unwrap_or([1.0, 0.0, 0.0, 0.0]);
                q_meas_bi.push(held);
            }
            SensorTelemetryData::Magnetometer { b_meas_b_t } => {
                let held = b_meas_b_t.last().copied().unwrap_or([0.0; 3]);
                b_meas_b_t.push(held);
            }
            SensorTelemetryData::SunSensor { sun_meas_b } => {
                let held = sun_meas_b.last().copied().unwrap_or([0.0; 3]);
                sun_meas_b.push(held);
            }
            SensorTelemetryData::Orbit {
                r_meas_i_km,
                v_meas_i_km_s,
            } => {
                let held_r = r_meas_i_km.last().copied().unwrap_or([0.0; 3]);
                let held_v = v_meas_i_km_s.last().copied().unwrap_or([0.0; 3]);
                r_meas_i_km.push(held_r);
                v_meas_i_km_s.push(held_v);
            }
        }
    }
}

/// Raw measurement telemetry of ONE configured attitude sensor: due-tick
/// times, per-row validity, and the kind-specific measurement arrays.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorTelemetry {
    /// Sensor instance name (the suite-unique id).
    pub id: String,
    /// Sensor kind.
    pub kind: SensorKind,
    /// Control-tick times at which this sensor was DUE, seconds.
    pub times_s: Vec<f64>,
    /// Per-row validity: false = the due sample dropped out and the
    /// measurement row repeats the last valid value (hold seed before the
    /// first valid sample).
    pub valid: Vec<bool>,
    /// Kind-specific measurement arrays, rows parallel to `times_s`.
    pub data: SensorTelemetryData,
}

impl SensorTelemetry {
    /// Structural validation: `valid` and the data rows match `times_s` in
    /// length, and `times_s` is strictly increasing.
    pub fn validate(&self) -> LeibnizResult<()> {
        let rows = self.times_s.len();
        if self.valid.len() != rows {
            return Err(LeibnizError::validation(format!(
                "sensor telemetry {:?}: valid has {} rows, expected the \
                 times_s length {rows}",
                self.id,
                self.valid.len(),
            )));
        }
        if self.data.len() != rows {
            return Err(LeibnizError::validation(format!(
                "sensor telemetry {:?}: data has {} rows, expected the \
                 times_s length {rows}",
                self.id,
                self.data.len(),
            )));
        }
        for pair in self.times_s.windows(2) {
            if pair[1] <= pair[0] {
                return Err(LeibnizError::validation(format!(
                    "sensor telemetry {:?}: times_s must be strictly \
                     increasing, got {} s after {} s",
                    self.id, pair[1], pair[0],
                )));
            }
        }
        Ok(())
    }
}

/// Crate-private raw-sensor telemetry recorder mirroring
/// `NavTelemetryRecorder` (`super::nav_telemetry`): channels are fixed at
/// construction from the assembled pipeline's sensor list (declaration
/// order preserved), the service pushes each tick's [`SensorTickSample`]s,
/// and `finish` validates — the recorder must never emit an invalid view.
pub(crate) struct SensorTelemetryRecorder {
    channels: Vec<SensorTelemetry>,
}

impl SensorTelemetryRecorder {
    /// New recorder over the assembled `(name, kind)` sensor channels, in
    /// declaration order, sized for roughly `tick_capacity` control ticks.
    pub(crate) fn new(channels: Vec<(String, SensorKind)>, tick_capacity: usize) -> Self {
        Self {
            channels: channels
                .into_iter()
                .map(|(id, kind)| SensorTelemetry {
                    id,
                    kind,
                    times_s: Vec::with_capacity(tick_capacity),
                    valid: Vec::with_capacity(tick_capacity),
                    data: SensorTelemetryData::empty(kind, tick_capacity),
                })
                .collect(),
        }
    }

    /// Record one control tick's raw sensor samples at tick time `t_s`.
    /// Samples arrive in declaration order and name only DUE sensors; an
    /// unknown sensor name is a wiring defect and is rejected loudly.
    pub(crate) fn record_tick(
        &mut self,
        t_s: f64,
        samples: &[SensorTickSample],
    ) -> LeibnizResult<()> {
        for sample in samples {
            let channel = self
                .channels
                .iter_mut()
                .find(|channel| channel.id == sample.sensor)
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "sensor telemetry recorder: tick at {t_s} s names \
                         unknown sensor {:?}",
                        sample.sensor,
                    ))
                })?;
            match &sample.measurement {
                Some(kind) => {
                    channel.data.push_measurement(&sample.sensor, kind)?;
                    channel.valid.push(true);
                }
                None => {
                    channel.data.push_held();
                    channel.valid.push(false);
                }
            }
            channel.times_s.push(t_s);
        }
        Ok(())
    }

    /// Finish recording and produce the validated per-sensor telemetry.
    /// Channels that never became due (possible only in zero-tick runs)
    /// are dropped — empty equals absent.
    pub(crate) fn finish(self) -> LeibnizResult<Vec<SensorTelemetry>> {
        let channels: Vec<SensorTelemetry> = self
            .channels
            .into_iter()
            .filter(|channel| !channel.times_s.is_empty())
            .collect();
        for channel in &channels {
            // The recorder must never emit an invalid view.
            channel.validate()?;
        }
        Ok(channels)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gyro_sample(sensor: &str, omega: [f64; 3]) -> SensorTickSample {
        SensorTickSample {
            sensor: sensor.to_string(),
            kind: SensorKind::Gyro,
            measurement: Some(MeasurementKind::GyroRate {
                omega_b_rad_s: omega,
            }),
        }
    }

    fn star_dropout(sensor: &str) -> SensorTickSample {
        SensorTickSample {
            sensor: sensor.to_string(),
            kind: SensorKind::StarTracker,
            measurement: None,
        }
    }

    fn star_sample(sensor: &str, q: [f64; 4]) -> SensorTickSample {
        SensorTickSample {
            sensor: sensor.to_string(),
            kind: SensorKind::StarTracker,
            measurement: Some(MeasurementKind::StarTrackerQuaternion {
                q_bi: q,
                r_att_rad2: [[0.0; 3]; 3],
            }),
        }
    }

    #[test]
    fn records_per_sensor_rows_with_validity_and_hold_semantics() {
        let mut recorder = SensorTelemetryRecorder::new(
            vec![
                ("imu".to_string(), SensorKind::Gyro),
                ("st".to_string(), SensorKind::StarTracker),
            ],
            4,
        );

        // Tick 0: both due; the star tracker drops out BEFORE any valid
        // sample, so its held row is the identity-quaternion seed.
        recorder
            .record_tick(
                0.0,
                &[gyro_sample("imu", [0.1, 0.0, 0.0]), star_dropout("st")],
            )
            .expect("tick 0 records");
        // Tick 1: gyro only (the star tracker is off-cadence).
        recorder
            .record_tick(1.0, &[gyro_sample("imu", [0.2, 0.0, 0.0])])
            .expect("tick 1 records");
        // Tick 2: both due, star tracker valid.
        recorder
            .record_tick(
                2.0,
                &[
                    gyro_sample("imu", [0.3, 0.0, 0.0]),
                    star_sample("st", [0.0, 1.0, 0.0, 0.0]),
                ],
            )
            .expect("tick 2 records");
        // Tick 3: the star tracker drops out AFTER a valid sample — the
        // held row repeats it.
        recorder
            .record_tick(
                3.0,
                &[gyro_sample("imu", [0.4, 0.0, 0.0]), star_dropout("st")],
            )
            .expect("tick 3 records");

        let channels = recorder.finish().expect("finish validates");
        assert_eq!(channels.len(), 2);

        let imu = &channels[0];
        assert_eq!(imu.id, "imu");
        assert_eq!(imu.kind, SensorKind::Gyro);
        assert_eq!(imu.times_s, vec![0.0, 1.0, 2.0, 3.0]);
        assert_eq!(imu.valid, vec![true; 4]);
        let SensorTelemetryData::Gyro { omega_meas_b_rad_s } = &imu.data else {
            panic!("gyro channel must carry gyro data");
        };
        assert_eq!(omega_meas_b_rad_s[2], [0.3, 0.0, 0.0]);

        let st = &channels[1];
        assert_eq!(st.id, "st");
        assert_eq!(st.kind, SensorKind::StarTracker);
        assert_eq!(
            st.times_s,
            vec![0.0, 2.0, 3.0],
            "off-cadence ticks carry no row",
        );
        assert_eq!(st.valid, vec![false, true, false]);
        let SensorTelemetryData::StarTracker { q_meas_bi } = &st.data else {
            panic!("star channel must carry star data");
        };
        assert_eq!(
            q_meas_bi[0],
            [1.0, 0.0, 0.0, 0.0],
            "pre-first-valid hold seed is the identity quaternion",
        );
        assert_eq!(q_meas_bi[1], [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(
            q_meas_bi[2],
            [0.0, 1.0, 0.0, 0.0],
            "an invalid row repeats the last valid measurement",
        );
    }

    #[test]
    fn unknown_sensor_names_and_kind_mismatches_are_rejected() {
        let mut recorder =
            SensorTelemetryRecorder::new(vec![("imu".to_string(), SensorKind::Gyro)], 1);
        assert!(
            recorder
                .record_tick(0.0, &[gyro_sample("ghost", [0.0; 3])])
                .is_err(),
            "an unknown sensor name must be rejected",
        );
        assert!(
            recorder
                .record_tick(0.0, &[star_sample("imu", [1.0, 0.0, 0.0, 0.0])])
                .is_err(),
            "a measurement of a foreign kind must be rejected",
        );
    }

    #[test]
    fn never_due_channels_are_dropped_and_views_validate() {
        let mut recorder = SensorTelemetryRecorder::new(
            vec![
                ("imu".to_string(), SensorKind::Gyro),
                ("st".to_string(), SensorKind::StarTracker),
            ],
            1,
        );
        recorder
            .record_tick(0.0, &[gyro_sample("imu", [0.1, 0.0, 0.0])])
            .expect("tick records");
        let channels = recorder.finish().expect("finish validates");
        assert_eq!(channels.len(), 1, "the never-due channel is dropped");
        assert_eq!(channels[0].id, "imu");
        channels[0].validate().expect("emitted channel validates");
    }

    #[test]
    fn validate_rejects_length_mismatch_and_unsorted_times() {
        let mut telemetry = SensorTelemetry {
            id: "imu".to_string(),
            kind: SensorKind::Gyro,
            times_s: vec![0.0, 1.0],
            valid: vec![true],
            data: SensorTelemetryData::Gyro {
                omega_meas_b_rad_s: vec![[0.0; 3]; 2],
            },
        };
        assert!(telemetry.validate().is_err(), "short valid rejected");
        telemetry.valid.push(true);
        telemetry.validate().expect("consistent lengths validate");

        telemetry.times_s = vec![1.0, 1.0];
        assert!(
            telemetry.validate().is_err(),
            "non-increasing times rejected",
        );
    }
}
