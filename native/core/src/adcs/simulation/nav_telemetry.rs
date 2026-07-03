//! Navigation telemetry (M5, owned by m5-closed-loop): per-tick estimator
//! diagnostics recorded by the closed-loop simulation service.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad, rad/s). Channel layout: one
//! row per control tick, NO terminal row — the terminal telemetry sample
//! has no FSW tick behind it, so there is no navigation state to record.
//! Optional channels follow the empty-equals-absent convention (frozen M0
//! telemetry idiom): the covariance-family channels (`bias_est_rad_s`,
//! `cov_diag`, `attitude_err_rad`, `nees`) are empty when the estimator
//! carries no covariance (e.g. `PerfectNav`) and full (one row per tick)
//! when it does (e.g. the M5 MEKF) — never mixed.

use crate::{
    adcs::{estimation::EstimatorUpdateRecord, sensors::SensorDropoutRecord},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Navigation telemetry SoA: one row per control tick (no terminal row);
/// covariance-family channels are empty-equals-absent.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NavTelemetry {
    /// Control tick times, seconds.
    pub times_s: Vec<f64>,
    /// Estimated body-to-inertial quaternion per tick, scalar-first
    /// Hamilton.
    pub q_est_bi: Vec<[f64; 4]>,
    /// Estimated body angular rate per tick, rad/s.
    pub omega_est_b_rad_s: Vec<[f64; 3]>,
    /// Estimated gyro bias per tick, rad/s (empty = estimator carries no
    /// bias state).
    pub bias_est_rad_s: Vec<[f64; 3]>,
    /// Error-state covariance diagonal per tick, attitude xyz then
    /// gyro-bias xyz (rad^2, rad^2/s^2 blocks; empty = no covariance).
    pub cov_diag: Vec<[f64; 6]>,
    /// True attitude error (rotation vector truth vs estimate) per tick,
    /// rad (empty = not recorded).
    pub attitude_err_rad: Vec<[f64; 3]>,
    /// Normalized estimation error squared per tick (empty = no
    /// covariance to normalize against).
    pub nees: Vec<f64>,
    /// Estimator per-update diagnostics, chronological.
    pub update_records: Vec<EstimatorUpdateRecord>,
    /// Sensor dropouts, chronological.
    pub dropouts: Vec<SensorDropoutRecord>,
}

impl NavTelemetry {
    /// Structural validation of the navigation telemetry: the full
    /// channels (`q_est_bi`, `omega_est_b_rad_s`) match `times_s` in
    /// length; the covariance-family channels (`bias_est_rad_s`,
    /// `cov_diag`, `attitude_err_rad`, `nees`) are ALL empty or ALL
    /// times-length (the frozen empty-equals-absent convention); the
    /// update and dropout records are chronological (non-decreasing
    /// `t_s`).
    pub fn validate(&self) -> LeibnizResult<()> {
        let samples = self.times_s.len();
        let full_channels = [
            ("q_est_bi", self.q_est_bi.len()),
            ("omega_est_b_rad_s", self.omega_est_b_rad_s.len()),
        ];
        for (name, len) in full_channels {
            if len != samples {
                return Err(LeibnizError::validation(format!(
                    "nav telemetry: {name} has {len} rows, expected the \
                     times_s length {samples}",
                )));
            }
        }

        let covariance_family = [
            ("bias_est_rad_s", self.bias_est_rad_s.len()),
            ("cov_diag", self.cov_diag.len()),
            ("attitude_err_rad", self.attitude_err_rad.len()),
            ("nees", self.nees.len()),
        ];
        for (name, len) in covariance_family {
            if len != 0 && len != samples {
                return Err(LeibnizError::validation(format!(
                    "nav telemetry: covariance-family channel {name} has \
                     {len} rows; it must be empty (absent) or match the \
                     times_s length {samples}",
                )));
            }
        }
        let family_all_empty = covariance_family.iter().all(|(_, len)| *len == 0);
        let family_all_full = covariance_family.iter().all(|(_, len)| *len == samples);
        if !family_all_empty && !family_all_full {
            return Err(LeibnizError::validation(format!(
                "nav telemetry: covariance-family channels must be all \
                 empty or all times-length (bias_est_rad_s {}, cov_diag {}, \
                 attitude_err_rad {}, nees {}, times_s {samples})",
                self.bias_est_rad_s.len(),
                self.cov_diag.len(),
                self.attitude_err_rad.len(),
                self.nees.len(),
            )));
        }

        for pair in self.update_records.windows(2) {
            if pair[1].t_s < pair[0].t_s {
                return Err(LeibnizError::validation(format!(
                    "nav telemetry: update_records must be chronological \
                     (non-decreasing t_s), got {} s after {} s",
                    pair[1].t_s, pair[0].t_s,
                )));
            }
        }
        for pair in self.dropouts.windows(2) {
            if pair[1].t_s < pair[0].t_s {
                return Err(LeibnizError::validation(format!(
                    "nav telemetry: dropouts must be chronological \
                     (non-decreasing t_s), got {} s after {} s",
                    pair[1].t_s, pair[0].t_s,
                )));
            }
        }
        Ok(())
    }
}

/// One tick's covariance-family row (recorded only for estimators that
/// carry a covariance; `PerfectNav` ticks record `None`).
pub(crate) struct NavCovarianceRow {
    /// Estimated gyro bias, rad/s (zeros when the estimator carries no
    /// bias state alongside its covariance).
    pub(crate) bias_est_rad_s: [f64; 3],
    /// Error-state covariance diagonal, attitude xyz then gyro-bias xyz.
    pub(crate) cov_diag: [f64; 6],
    /// True attitude error (rotation vector, estimate vs truth), rad.
    pub(crate) attitude_err_rad: [f64; 3],
    /// 6-dof normalized estimation error squared.
    pub(crate) nees: f64,
}

/// Crate-private navigation telemetry recorder mirroring
/// `AocsTelemetryRecorder` (`super::telemetry`): the service pushes one row
/// per control tick (NO terminal row) and `finish` validates — the
/// recorder must never emit an invalid view. The covariance-family
/// channels are all-or-nothing: the first tick fixes the mode and a mixed
/// row is rejected at record time.
pub(crate) struct NavTelemetryRecorder {
    times_s: Vec<f64>,
    q_est_bi: Vec<[f64; 4]>,
    omega_est_b_rad_s: Vec<[f64; 3]>,
    bias_est_rad_s: Vec<[f64; 3]>,
    cov_diag: Vec<[f64; 6]>,
    attitude_err_rad: Vec<[f64; 3]>,
    nees: Vec<f64>,
    update_records: Vec<EstimatorUpdateRecord>,
    dropouts: Vec<SensorDropoutRecord>,
}

impl NavTelemetryRecorder {
    /// New recorder sized for roughly `tick_capacity` control ticks.
    pub(crate) fn new(tick_capacity: usize) -> Self {
        Self {
            times_s: Vec::with_capacity(tick_capacity),
            q_est_bi: Vec::with_capacity(tick_capacity),
            omega_est_b_rad_s: Vec::with_capacity(tick_capacity),
            bias_est_rad_s: Vec::new(),
            cov_diag: Vec::new(),
            attitude_err_rad: Vec::new(),
            nees: Vec::new(),
            update_records: Vec::new(),
            dropouts: Vec::new(),
        }
    }

    /// Record one control tick's navigation state. `covariance` carries
    /// the covariance-family row for estimators that report one; `None`
    /// keeps those channels empty (the frozen empty-equals-absent
    /// convention). Mixing `Some` and `None` across ticks is rejected.
    pub(crate) fn record_tick(
        &mut self,
        t_s: f64,
        q_est_bi: [f64; 4],
        omega_est_b_rad_s: [f64; 3],
        covariance: Option<NavCovarianceRow>,
    ) -> LeibnizResult<()> {
        let recorded = self.times_s.len();
        match covariance {
            Some(row) => {
                if self.nees.len() != recorded {
                    return Err(LeibnizError::validation(format!(
                        "nav telemetry recorder: tick at {t_s} s supplies a \
                         covariance row but earlier ticks recorded none — \
                         covariance-family channels must be all empty or \
                         all full (empty-equals-absent)",
                    )));
                }
                self.bias_est_rad_s.push(row.bias_est_rad_s);
                self.cov_diag.push(row.cov_diag);
                self.attitude_err_rad.push(row.attitude_err_rad);
                self.nees.push(row.nees);
            }
            None => {
                if !self.nees.is_empty() {
                    return Err(LeibnizError::validation(format!(
                        "nav telemetry recorder: tick at {t_s} s supplies no \
                         covariance row but earlier ticks recorded one — \
                         covariance-family channels must be all empty or \
                         all full (empty-equals-absent)",
                    )));
                }
            }
        }
        self.times_s.push(t_s);
        self.q_est_bi.push(q_est_bi);
        self.omega_est_b_rad_s.push(omega_est_b_rad_s);
        Ok(())
    }

    /// Append one tick's estimator update records and sensor dropouts
    /// (both already chronological within the tick; ticks arrive in
    /// order, so the accumulated vectors stay chronological).
    pub(crate) fn record_events(
        &mut self,
        mut update_records: Vec<EstimatorUpdateRecord>,
        mut dropouts: Vec<SensorDropoutRecord>,
    ) {
        self.update_records.append(&mut update_records);
        self.dropouts.append(&mut dropouts);
    }

    /// Finish recording and produce the validated navigation telemetry.
    pub(crate) fn finish(self) -> LeibnizResult<NavTelemetry> {
        let view = NavTelemetry {
            times_s: self.times_s,
            q_est_bi: self.q_est_bi,
            omega_est_b_rad_s: self.omega_est_b_rad_s,
            bias_est_rad_s: self.bias_est_rad_s,
            cov_diag: self.cov_diag,
            attitude_err_rad: self.attitude_err_rad,
            nees: self.nees,
            update_records: self.update_records,
            dropouts: self.dropouts,
        };
        // The recorder must never emit an invalid view.
        view.validate()?;
        Ok(view)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn covariance_row(tick: usize) -> NavCovarianceRow {
        let base = (tick + 1) as f64;
        NavCovarianceRow {
            bias_est_rad_s: [1.0e-5 * base, -2.0e-5 * base, 3.0e-5 * base],
            cov_diag: [1.0e-6 * base; 6],
            attitude_err_rad: [1.0e-3 * base, -2.0e-3 * base, 0.5e-3 * base],
            nees: 6.0 + 0.1 * base,
        }
    }

    fn update_record(t_s: f64) -> EstimatorUpdateRecord {
        EstimatorUpdateRecord {
            t_s,
            sensor: "star".to_string(),
            innovation: vec![1.0e-4, -2.0e-4, 3.0e-4],
            s_diag: vec![1.0e-8; 3],
            nis: 2.5,
            accepted: true,
        }
    }

    fn dropout(t_s: f64) -> SensorDropoutRecord {
        SensorDropoutRecord {
            t_s,
            sensor: "star".to_string(),
        }
    }

    #[test]
    fn recorder_emits_validated_view_with_full_covariance_channels() {
        let ticks = 3;
        let mut recorder = NavTelemetryRecorder::new(ticks);
        for tick in 0..ticks {
            let t_s = tick as f64;
            recorder
                .record_tick(
                    t_s,
                    [1.0, 0.0, 0.0, 0.0],
                    [0.01 * t_s, 0.0, 0.0],
                    Some(covariance_row(tick)),
                )
                .expect("tick records");
            recorder.record_events(vec![update_record(t_s)], vec![dropout(t_s)]);
        }
        let view = recorder.finish().expect("finish yields a validated view");
        view.validate().expect("emitted view validates");
        assert_eq!(view.times_s.len(), ticks);
        assert_eq!(view.q_est_bi.len(), ticks);
        assert_eq!(view.omega_est_b_rad_s.len(), ticks);
        assert_eq!(view.bias_est_rad_s.len(), ticks);
        assert_eq!(view.cov_diag.len(), ticks);
        assert_eq!(view.attitude_err_rad.len(), ticks);
        assert_eq!(view.nees.len(), ticks);
        assert_eq!(view.update_records.len(), ticks);
        assert_eq!(view.dropouts.len(), ticks);
        // Bit-exact passthrough of a spot-checked row.
        assert_eq!(view.nees[1].to_bits(), covariance_row(1).nees.to_bits());
    }

    #[test]
    fn recorder_without_covariance_keeps_family_channels_empty() {
        let mut recorder = NavTelemetryRecorder::new(2);
        for tick in 0..2 {
            recorder
                .record_tick(tick as f64, [1.0, 0.0, 0.0, 0.0], [0.0; 3], None)
                .expect("tick records");
        }
        let view = recorder.finish().expect("finish yields a validated view");
        assert_eq!(view.times_s.len(), 2);
        assert!(view.bias_est_rad_s.is_empty(), "empty equals absent");
        assert!(view.cov_diag.is_empty());
        assert!(view.attitude_err_rad.is_empty());
        assert!(view.nees.is_empty());
    }

    #[test]
    fn mixed_covariance_rows_rejected_in_both_directions() {
        let mut some_then_none = NavTelemetryRecorder::new(2);
        some_then_none
            .record_tick(
                0.0,
                [1.0, 0.0, 0.0, 0.0],
                [0.0; 3],
                Some(covariance_row(0)),
            )
            .expect("first row records");
        let err = some_then_none
            .record_tick(1.0, [1.0, 0.0, 0.0, 0.0], [0.0; 3], None)
            .expect_err("mixed rows must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));

        let mut none_then_some = NavTelemetryRecorder::new(2);
        none_then_some
            .record_tick(0.0, [1.0, 0.0, 0.0, 0.0], [0.0; 3], None)
            .expect("first row records");
        let err = none_then_some
            .record_tick(
                1.0,
                [1.0, 0.0, 0.0, 0.0],
                [0.0; 3],
                Some(covariance_row(1)),
            )
            .expect_err("mixed rows must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
    }

    #[test]
    fn validate_rejects_malformed_views() {
        // Full-channel length mismatch.
        let mut view = NavTelemetry {
            times_s: vec![0.0, 1.0],
            q_est_bi: vec![[1.0, 0.0, 0.0, 0.0]],
            omega_est_b_rad_s: vec![[0.0; 3]; 2],
            ..NavTelemetry::default()
        };
        assert!(matches!(view.validate(), Err(LeibnizError::Validation(_))));
        view.q_est_bi.push([1.0, 0.0, 0.0, 0.0]);
        view.validate().expect("length-consistent view validates");

        // Partial covariance family (nees present, others absent).
        let mut partial = view.clone();
        partial.nees = vec![6.0, 6.0];
        assert!(matches!(
            partial.validate(),
            Err(LeibnizError::Validation(_))
        ));

        // Covariance family with a wrong length.
        let mut short = view.clone();
        short.bias_est_rad_s = vec![[0.0; 3]];
        short.cov_diag = vec![[0.0; 6]];
        short.attitude_err_rad = vec![[0.0; 3]];
        short.nees = vec![6.0];
        assert!(matches!(short.validate(), Err(LeibnizError::Validation(_))));

        // Unsorted update records.
        let mut unsorted_updates = view.clone();
        unsorted_updates.update_records = vec![update_record(1.0), update_record(0.5)];
        assert!(matches!(
            unsorted_updates.validate(),
            Err(LeibnizError::Validation(_))
        ));

        // Unsorted dropouts.
        let mut unsorted_dropouts = view;
        unsorted_dropouts.dropouts = vec![dropout(2.0), dropout(1.0)];
        assert!(matches!(
            unsorted_dropouts.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn empty_default_view_validates() {
        NavTelemetry::default()
            .validate()
            .expect("empty view validates");
    }
}
