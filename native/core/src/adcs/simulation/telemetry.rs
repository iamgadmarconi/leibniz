//! Crate-private telemetry recorder (M4/M6): accumulates per-tick truth and
//! FSW outputs into the frozen `AdcsTelemetryView` SoA contract.
//!
//! Wheel channels are sample-major flat (`sample * wheel_count + wheel`,
//! the frozen M0 layout); the recorded wheel torque is the CLAMPED
//! allocated per-wheel command. Desaturation events (M6) are collected in
//! tick order — the momentum manager runs one hysteresis window at a time
//! and emits a record only when a window CLOSES, so records arrive
//! chronological by `start_time_s` with `start_time_s < end_time_s` by
//! construction (a window closing at tick `k` has `end_time_s = t_k`,
//! which `AdcsTelemetryView::validate` accepts). `finish` validates the
//! assembled view — the recorder must never emit an invalid view.

use crate::{
    adcs::{guidance::AttitudeReference, pipeline::FswTickOutput},
    analysis::adcs::{AdcsTelemetryView, DesatEventRecord, ModeTransitionRecord},
    math::numerics::quaternion::Quat,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Telemetry recorder. Internal representation is owned by the
/// adcs-simulation package.
pub(crate) struct AocsTelemetryRecorder {
    wheel_count: usize,
    /// Whether the run's actuator suite carries magnetorquers (construction
    /// truth from the prepared run, NOT inferred from tick evidence): the
    /// commanded-dipole channel is present exactly when this is true, even
    /// for a zero-tick run whose terminal row is recorded via
    /// [`AocsTelemetryRecorder::record_terminal_without_ticks`].
    has_mtq: bool,
    times_s: Vec<f64>,
    q_true_bi: Vec<[f64; 4]>,
    q_ref_bi: Vec<[f64; 4]>,
    omega_true_b_rad_s: Vec<[f64; 3]>,
    omega_ref_b_rad_s: Vec<[f64; 3]>,
    torque_cmd_b_nm: Vec<[f64; 3]>,
    torque_achieved_b_nm: Vec<[f64; 3]>,
    /// Commanded total body dipole per sample, A*m^2. Present exactly when
    /// the actuator suite carries magnetorquers (`has_mtq`, construction
    /// truth). Each tick's suite-shaped `commands.mtq_dipoles_a_m2` channel
    /// is cross-checked against that truth — the composite allocator emits
    /// it non-empty iff magnetorquers are configured, so a mismatch is a
    /// wiring defect and is rejected.
    mtq_dipole_cmd_b_a_m2: Vec<[f64; 3]>,
    wheel_momentum_nms: Vec<f64>,
    wheel_torque_nm: Vec<f64>,
    mode_transitions: Vec<ModeTransitionRecord>,
    desat_events: Vec<DesatEventRecord>,
}

impl AocsTelemetryRecorder {
    /// New recorder sized for `wheel_count` wheels and roughly
    /// `sample_capacity` samples. `has_mtq` is the actuator-suite truth
    /// (magnetorquers configured or not) that fixes the commanded-dipole
    /// channel's presence mode for the whole run.
    pub(crate) fn new(wheel_count: usize, has_mtq: bool, sample_capacity: usize) -> Self {
        Self {
            wheel_count,
            has_mtq,
            times_s: Vec::with_capacity(sample_capacity),
            q_true_bi: Vec::with_capacity(sample_capacity),
            q_ref_bi: Vec::with_capacity(sample_capacity),
            omega_true_b_rad_s: Vec::with_capacity(sample_capacity),
            omega_ref_b_rad_s: Vec::with_capacity(sample_capacity),
            torque_cmd_b_nm: Vec::with_capacity(sample_capacity),
            torque_achieved_b_nm: Vec::with_capacity(sample_capacity),
            mtq_dipole_cmd_b_a_m2: if has_mtq {
                Vec::with_capacity(sample_capacity)
            } else {
                Vec::new()
            },
            wheel_momentum_nms: Vec::with_capacity(sample_capacity * wheel_count),
            wheel_torque_nm: Vec::with_capacity(sample_capacity * wheel_count),
            mode_transitions: Vec::new(),
            desat_events: Vec::new(),
        }
    }

    /// Length guard naming the offending channel.
    fn require_wheel_len(&self, name: &str, actual: usize) -> LeibnizResult<()> {
        if actual != self.wheel_count {
            return Err(LeibnizError::validation(format!(
                "aocs telemetry recorder: {name} has length {actual}, expected \
                 the wheel count {}",
                self.wheel_count,
            )));
        }
        Ok(())
    }

    /// Record the truth and FSW output of one control tick.
    pub(crate) fn record_tick(
        &mut self,
        t_s: f64,
        q_true: Quat,
        omega_true: [f64; 3],
        wheel_momenta: &[f64],
        tick: &FswTickOutput,
    ) -> LeibnizResult<()> {
        self.require_wheel_len("wheel_momenta", wheel_momenta.len())?;
        self.require_wheel_len(
            "allocation.commands.wheel_torques_nm",
            tick.allocation.commands.wheel_torques_nm.len(),
        )?;

        // Commanded-dipole channel: present exactly when the actuator suite
        // carries magnetorquers (construction truth, `self.has_mtq`). The
        // composite allocator emits a non-empty suite-shaped
        // `mtq_dipoles_a_m2` iff magnetorquers are configured, so each tick
        // is cross-checked against the construction truth — a mismatch is a
        // wiring defect and is rejected loudly (empty-equals-absent,
        // all-or-none, matching the nav recorder's covariance-family
        // discipline).
        if tick.allocation.commands.mtq_dipoles_a_m2.is_empty() {
            if self.has_mtq {
                return Err(LeibnizError::validation(format!(
                    "aocs telemetry recorder: tick at {t_s} s carries no MTQ \
                     command channel but the actuator suite declares \
                     magnetorquers — the commanded-dipole channel must be \
                     all empty or all full (empty-equals-absent)",
                )));
            }
        } else {
            if !self.has_mtq {
                return Err(LeibnizError::validation(format!(
                    "aocs telemetry recorder: tick at {t_s} s carries an MTQ \
                     command channel but the actuator suite declares no \
                     magnetorquers — the commanded-dipole channel must be \
                     all empty or all full (empty-equals-absent)",
                )));
            }
            self.mtq_dipole_cmd_b_a_m2.push(tick.mtq_dipole_cmd_b_a_m2);
        }

        self.times_s.push(t_s);
        self.q_true_bi.push(q_true);
        self.q_ref_bi.push(tick.reference.q_ri);
        self.omega_true_b_rad_s.push(omega_true);
        self.omega_ref_b_rad_s
            .push(tick.reference.omega_ref_b_rad_s);
        self.torque_cmd_b_nm.push(tick.torque_cmd_b_nm);
        self.torque_achieved_b_nm
            .push(tick.allocation.torque_achieved_b_nm);
        // Sample-major flat wheel channels (frozen M0 layout); the wheel
        // torque is the CLAMPED allocated per-wheel command.
        self.wheel_momentum_nms.extend_from_slice(wheel_momenta);
        self.wheel_torque_nm
            .extend_from_slice(&tick.allocation.commands.wheel_torques_nm);
        // Tick outputs arrive in tick order, so transitions are
        // chronological by construction.
        if let Some(record) = &tick.mode_transition {
            self.mode_transitions.push(record.clone());
        }
        // Desaturation events completed this tick, in tick order. One
        // hysteresis window is open at a time, so start times are
        // chronological across ticks by construction (see the module docs).
        self.desat_events.extend(tick.desat_events.iter().cloned());
        Ok(())
    }

    /// Record the terminal truth sample after the final segment.
    ///
    /// The COMMAND channels repeat the previous tick's values — commands
    /// are ZOH-held, so the terminal sample carries the still-active hold —
    /// while the REFERENCE channels come from `reference`, the active
    /// guidance mode evaluated AT the terminal time. Repeating the previous
    /// tick's reference instead would pair fresh truth with a one-tick-stale
    /// reference and corrupt downstream pointing metrics for
    /// rotating-reference modes (a spurious `n*dt` error sample).
    pub(crate) fn record_terminal(
        &mut self,
        t_s: f64,
        q_true: Quat,
        omega_true: [f64; 3],
        wheel_momenta: &[f64],
        reference: &AttitudeReference,
    ) -> LeibnizResult<()> {
        let recorded = self.times_s.len();
        if recorded == 0 {
            return Err(LeibnizError::validation(
                "aocs telemetry recorder: record_terminal requires at least one \
                 recorded tick to repeat the held command channels",
            ));
        }
        self.require_wheel_len("wheel_momenta", wheel_momenta.len())?;

        let q_ref = reference.q_ri;
        let omega_ref = reference.omega_ref_b_rad_s;
        let torque_cmd = self.torque_cmd_b_nm[recorded - 1];
        let torque_achieved = self.torque_achieved_b_nm[recorded - 1];
        // The commanded dipole is a command channel: the terminal sample
        // repeats the still-active ZOH hold (absent stays absent).
        if self.has_mtq {
            let held = self.mtq_dipole_cmd_b_a_m2[recorded - 1];
            self.mtq_dipole_cmd_b_a_m2.push(held);
        }
        let last_row = (recorded - 1) * self.wheel_count;
        for wheel in 0..self.wheel_count {
            let held = self.wheel_torque_nm[last_row + wheel];
            self.wheel_torque_nm.push(held);
        }

        self.times_s.push(t_s);
        self.q_true_bi.push(q_true);
        self.q_ref_bi.push(q_ref);
        self.omega_true_b_rad_s.push(omega_true);
        self.omega_ref_b_rad_s.push(omega_ref);
        self.torque_cmd_b_nm.push(torque_cmd);
        self.torque_achieved_b_nm.push(torque_achieved);
        self.wheel_momentum_nms.extend_from_slice(wheel_momenta);
        Ok(())
    }

    /// Record the terminal truth sample when NO control tick ever ran (a
    /// terminal outcome latched at the start epoch — e.g. an RPO
    /// Terminate-policy safety condition or capture criterion already
    /// satisfied at `t_0` — before the first FSW tick).
    ///
    /// Unlike [`AocsTelemetryRecorder::record_terminal`] there is no held
    /// ZOH command to repeat: the FSW never commanded, so the command
    /// channels are zero. The commanded-dipole channel follows the
    /// construction-time actuator-suite truth (`has_mtq`): a magnetorquer-
    /// equipped run records a zero dipole row so the channel's presence
    /// never depends on WHEN the run terminated. Rejected once any tick has
    /// been recorded — a ticked run must repeat its live hold via
    /// `record_terminal`.
    pub(crate) fn record_terminal_without_ticks(
        &mut self,
        t_s: f64,
        q_true: Quat,
        omega_true: [f64; 3],
        wheel_momenta: &[f64],
        reference: &AttitudeReference,
    ) -> LeibnizResult<()> {
        if !self.times_s.is_empty() {
            return Err(LeibnizError::validation(
                "aocs telemetry recorder: record_terminal_without_ticks is \
                 only for a run whose FSW never ticked; use record_terminal \
                 to repeat the held command channels",
            ));
        }
        self.require_wheel_len("wheel_momenta", wheel_momenta.len())?;

        self.times_s.push(t_s);
        self.q_true_bi.push(q_true);
        self.q_ref_bi.push(reference.q_ri);
        self.omega_true_b_rad_s.push(omega_true);
        self.omega_ref_b_rad_s.push(reference.omega_ref_b_rad_s);
        self.torque_cmd_b_nm.push([0.0; 3]);
        self.torque_achieved_b_nm.push([0.0; 3]);
        if self.has_mtq {
            // No FSW tick ever commanded, but the suite carries MTQs: the
            // channel is PRESENT (zero row), matching the frozen contract
            // that presence tracks the actuator suite, not tick evidence.
            self.mtq_dipole_cmd_b_a_m2.push([0.0; 3]);
        }
        self.wheel_momentum_nms.extend_from_slice(wheel_momenta);
        self.wheel_torque_nm.resize(self.wheel_count, 0.0);
        Ok(())
    }

    /// Finish recording and produce the validated telemetry view.
    pub(crate) fn finish(self) -> LeibnizResult<AdcsTelemetryView> {
        let view = AdcsTelemetryView {
            times_s: self.times_s,
            q_true_bi: self.q_true_bi,
            q_ref_bi: self.q_ref_bi,
            omega_true_b_rad_s: self.omega_true_b_rad_s,
            omega_ref_b_rad_s: self.omega_ref_b_rad_s,
            torque_cmd_b_nm: self.torque_cmd_b_nm,
            torque_achieved_b_nm: self.torque_achieved_b_nm,
            mtq_dipole_cmd_b_a_m2: self.mtq_dipole_cmd_b_a_m2,
            wheel_count: self.wheel_count,
            wheel_momentum_nms: self.wheel_momentum_nms,
            wheel_torque_nm: self.wheel_torque_nm,
            mode_transitions: self.mode_transitions,
            desat_events: self.desat_events,
        };
        // The recorder must never emit an invalid view.
        view.validate()?;
        Ok(view)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            allocation::AllocationResult, estimation::NavigationState, guidance::AttitudeReference,
        },
        dynamics::attitude::commands::ActuatorCommands,
        math::numerics::quaternion::QUAT_IDENTITY,
    };

    const WHEEL_COUNT: usize = 2;

    /// Distinguishable per-tick / per-wheel stimulus values.
    fn tick_output(k: usize) -> FswTickOutput {
        let base = (k + 1) as f64;
        FswTickOutput {
            nav: NavigationState {
                t_s: k as f64,
                q_bi: QUAT_IDENTITY,
                omega_b_rad_s: [0.001 * base, -0.002 * base, 0.003 * base],
                gyro_bias_rad_s: None,
                covariance: None,
            },
            reference: AttitudeReference {
                q_ri: QUAT_IDENTITY,
                omega_ref_b_rad_s: [0.01 * base, 0.0, 0.0],
                alpha_ref_b_rad_s2: [0.0; 3],
            },
            active_mode: "inertial_hold",
            torque_cmd_b_nm: [0.1 * base, -0.2 * base, 0.3 * base],
            mtq_dipole_cmd_b_a_m2: [0.0; 3],
            allocation: AllocationResult {
                commands: ActuatorCommands {
                    wheel_torques_nm: (0..WHEEL_COUNT)
                        .map(|w| 0.05 * base + 0.001 * w as f64)
                        .collect(),
                    mtq_dipoles_a_m2: Vec::new(),
                    rcs_throttles: Vec::new(),
                    cmg_gimbal_rates_rad_s: Vec::new(),
                },
                torque_achieved_b_nm: [-0.1 * base, 0.2 * base, -0.3 * base],
                saturated: false,
                singularity_measure: 1.0,
            },
            mode_transition: None,
            dropouts: Vec::new(),
            sensor_samples: Vec::new(),
            update_records: Vec::new(),
            desat_events: Vec::new(),
            desat_active: false,
        }
    }

    fn momenta(k: usize) -> Vec<f64> {
        (0..WHEEL_COUNT)
            .map(|w| 0.5 * (k as f64) + 0.25 * w as f64)
            .collect()
    }

    /// Terminal reference: the active mode evaluated at the terminal time
    /// (distinguishable from every tick's reference via omega_ref).
    fn terminal_reference(tick_count: usize) -> AttitudeReference {
        tick_output(tick_count).reference
    }

    /// Record `tick_count` ticks plus the terminal sample and finish.
    fn recorded_view(tick_count: usize) -> AdcsTelemetryView {
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, false, tick_count + 1);
        for k in 0..tick_count {
            recorder
                .record_tick(
                    k as f64,
                    QUAT_IDENTITY,
                    [0.0; 3],
                    &momenta(k),
                    &tick_output(k),
                )
                .expect("tick records");
        }
        recorder
            .record_terminal(
                tick_count as f64,
                QUAT_IDENTITY,
                [0.0; 3],
                &momenta(tick_count),
                &terminal_reference(tick_count),
            )
            .expect("terminal records");
        recorder.finish().expect("finish yields a validated view")
    }

    #[test]
    fn finish_yields_validated_view_with_tick_plus_one_samples() {
        let tick_count = 3;
        let view = recorded_view(tick_count);
        view.validate().expect("emitted view validates");
        assert_eq!(view.len(), tick_count + 1, "sample count is ticks + 1");
        assert_eq!(view.wheel_count, WHEEL_COUNT);
        assert!(view.desat_events.is_empty());
    }

    #[test]
    fn wheel_accessors_reproduce_recorded_per_wheel_values() {
        let tick_count = 3;
        let view = recorded_view(tick_count);
        for k in 0..tick_count {
            let expected_momenta = momenta(k);
            let expected_torques = tick_output(k).allocation.commands.wheel_torques_nm;
            for w in 0..WHEEL_COUNT {
                assert_eq!(
                    view.wheel_momentum_at(k, w).to_bits(),
                    expected_momenta[w].to_bits(),
                    "momentum sample {k} wheel {w}",
                );
                assert_eq!(
                    view.wheel_torque_at(k, w).to_bits(),
                    expected_torques[w].to_bits(),
                    "torque sample {k} wheel {w}",
                );
            }
        }
    }

    #[test]
    fn terminal_sample_records_fresh_reference_and_repeats_command_channels() {
        let tick_count = 3;
        let view = recorded_view(tick_count);
        let last = tick_output(tick_count - 1);
        let fresh = terminal_reference(tick_count);
        let terminal = tick_count;

        // The reference channels carry the SUPPLIED terminal reference (the
        // active mode at t_final), never a repeat of the last tick.
        assert_eq!(view.q_ref_bi[terminal], fresh.q_ri);
        assert_eq!(view.omega_ref_b_rad_s[terminal], fresh.omega_ref_b_rad_s);
        assert_ne!(
            view.omega_ref_b_rad_s[terminal], last.reference.omega_ref_b_rad_s,
            "terminal reference must not be the previous tick's repeat",
        );
        // The command channels repeat the previous tick (still-active ZOH).
        assert_eq!(view.torque_cmd_b_nm[terminal], last.torque_cmd_b_nm);
        assert_eq!(
            view.torque_achieved_b_nm[terminal],
            last.allocation.torque_achieved_b_nm
        );
        for w in 0..WHEEL_COUNT {
            assert_eq!(
                view.wheel_torque_at(terminal, w).to_bits(),
                last.allocation.commands.wheel_torques_nm[w].to_bits(),
                "terminal wheel torque repeats the ZOH hold (wheel {w})",
            );
            // The terminal momentum is the fresh truth sample, not a repeat.
            assert_eq!(
                view.wheel_momentum_at(terminal, w).to_bits(),
                momenta(tick_count)[w].to_bits(),
            );
        }
    }

    #[test]
    fn desat_events_are_collected_in_tick_order_into_a_valid_view() {
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, false, 5);
        for k in 0..4_usize {
            let mut tick = tick_output(k);
            // Ticks 1 and 3 each close one desaturation window (one window
            // open at a time, so start times are chronological).
            if k == 1 {
                tick.desat_events.push(DesatEventRecord {
                    start_time_s: 0.0,
                    end_time_s: 1.0,
                    delta_momentum_nms: 2.5,
                });
            }
            if k == 3 {
                tick.desat_events.push(DesatEventRecord {
                    start_time_s: 2.0,
                    end_time_s: 3.0,
                    delta_momentum_nms: 1.25,
                });
            }
            recorder
                .record_tick(k as f64, QUAT_IDENTITY, [0.0; 3], &momenta(k), &tick)
                .expect("tick records");
        }
        recorder
            .record_terminal(
                4.0,
                QUAT_IDENTITY,
                [0.0; 3],
                &momenta(4),
                &terminal_reference(4),
            )
            .expect("terminal records");
        let view = recorder.finish().expect("finish validates the view");
        assert_eq!(view.desat_events.len(), 2, "both closed windows surface");
        assert_eq!(view.desat_events[0].start_time_s, 0.0);
        assert_eq!(view.desat_events[0].end_time_s, 1.0);
        assert_eq!(view.desat_events[0].delta_momentum_nms, 2.5);
        assert_eq!(view.desat_events[1].start_time_s, 2.0);
        assert_eq!(view.desat_events[1].end_time_s, 3.0);
        assert_eq!(view.desat_events[1].delta_momentum_nms, 1.25);
    }

    /// Tick output whose allocator chain carries an MTQ stage: suite-shaped
    /// per-device dipole commands plus a distinguishable commanded total.
    fn mtq_tick_output(k: usize) -> FswTickOutput {
        let base = (k + 1) as f64;
        let mut tick = tick_output(k);
        tick.mtq_dipole_cmd_b_a_m2 = [1.5 * base, -2.5 * base, 3.5 * base];
        tick.allocation.commands.mtq_dipoles_a_m2 = vec![0.0; 3];
        tick
    }

    #[test]
    fn mtq_runs_record_the_commanded_dipole_channel_and_terminal_hold() {
        let tick_count = 2;
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, true, tick_count + 1);
        for k in 0..tick_count {
            recorder
                .record_tick(
                    k as f64,
                    QUAT_IDENTITY,
                    [0.0; 3],
                    &momenta(k),
                    &mtq_tick_output(k),
                )
                .expect("tick records");
        }
        recorder
            .record_terminal(
                tick_count as f64,
                QUAT_IDENTITY,
                [0.0; 3],
                &momenta(tick_count),
                &terminal_reference(tick_count),
            )
            .expect("terminal records");
        let view = recorder.finish().expect("finish validates the view");
        assert_eq!(
            view.mtq_dipole_cmd_b_a_m2.len(),
            tick_count + 1,
            "the dipole channel is times-length including the terminal row",
        );
        for k in 0..tick_count {
            assert_eq!(
                view.mtq_dipole_cmd_b_a_m2[k],
                mtq_tick_output(k).mtq_dipole_cmd_b_a_m2,
            );
        }
        // The terminal sample repeats the previous tick's ZOH-held command.
        assert_eq!(
            view.mtq_dipole_cmd_b_a_m2[tick_count],
            mtq_tick_output(tick_count - 1).mtq_dipole_cmd_b_a_m2,
        );
    }

    #[test]
    fn runs_without_mtq_keep_the_dipole_channel_absent() {
        let view = recorded_view(3);
        assert!(
            view.mtq_dipole_cmd_b_a_m2.is_empty(),
            "no MTQ stage: the commanded-dipole channel is empty (absent)",
        );
    }

    #[test]
    fn dipole_channel_suite_mismatch_is_rejected_in_both_directions() {
        // The suite truth (has_mtq) is fixed at construction; a tick whose
        // allocator evidence disagrees is a wiring defect either way.
        let mut with_mtq = AocsTelemetryRecorder::new(WHEEL_COUNT, true, 3);
        with_mtq
            .record_tick(
                0.0,
                QUAT_IDENTITY,
                [0.0; 3],
                &momenta(0),
                &mtq_tick_output(0),
            )
            .expect("first tick records");
        assert!(
            with_mtq
                .record_tick(1.0, QUAT_IDENTITY, [0.0; 3], &momenta(1), &tick_output(1))
                .is_err(),
            "a tick without the MTQ channel on an MTQ suite must be rejected",
        );

        let mut without_mtq = AocsTelemetryRecorder::new(WHEEL_COUNT, false, 3);
        without_mtq
            .record_tick(0.0, QUAT_IDENTITY, [0.0; 3], &momenta(0), &tick_output(0))
            .expect("first tick records");
        assert!(
            without_mtq
                .record_tick(
                    1.0,
                    QUAT_IDENTITY,
                    [0.0; 3],
                    &momenta(1),
                    &mtq_tick_output(1)
                )
                .is_err(),
            "a tick with an MTQ channel on a no-MTQ suite must be rejected",
        );
    }

    #[test]
    fn recorder_rejects_malformed_inputs() {
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, false, 4);

        // Terminal before any tick: nothing to repeat.
        assert!(
            recorder
                .record_terminal(
                    0.0,
                    QUAT_IDENTITY,
                    [0.0; 3],
                    &momenta(0),
                    &terminal_reference(0),
                )
                .is_err(),
            "terminal without ticks must be rejected",
        );

        // Wheel momenta length mismatch.
        assert!(
            recorder
                .record_tick(0.0, QUAT_IDENTITY, [0.0; 3], &[0.0], &tick_output(0))
                .is_err(),
            "short momenta must be rejected",
        );

        // Command wheel torque length mismatch.
        let mut bad_tick = tick_output(0);
        bad_tick.allocation.commands.wheel_torques_nm = vec![0.0];
        assert!(
            recorder
                .record_tick(0.0, QUAT_IDENTITY, [0.0; 3], &momenta(0), &bad_tick)
                .is_err(),
            "short command vector must be rejected",
        );
    }

    #[test]
    fn zero_tick_terminal_records_zero_command_channels() {
        // A terminal outcome latched at the start epoch (K4): the FSW never
        // ticked, so the single terminal row carries zero command channels
        // and the supplied reference.
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, false, 1);
        let reference = terminal_reference(0);
        recorder
            .record_terminal_without_ticks(0.0, QUAT_IDENTITY, [0.0; 3], &momenta(0), &reference)
            .expect("zero-tick terminal records");
        let view = recorder.finish().expect("finish validates the view");
        assert_eq!(view.len(), 1);
        assert_eq!(view.q_ref_bi[0], reference.q_ri);
        assert_eq!(view.omega_ref_b_rad_s[0], reference.omega_ref_b_rad_s);
        assert_eq!(view.torque_cmd_b_nm[0], [0.0; 3]);
        assert_eq!(view.torque_achieved_b_nm[0], [0.0; 3]);
        for w in 0..WHEEL_COUNT {
            assert_eq!(view.wheel_torque_at(0, w), 0.0, "no command was issued");
            assert_eq!(
                view.wheel_momentum_at(0, w).to_bits(),
                momenta(0)[w].to_bits(),
                "the terminal momentum is the fresh truth sample",
            );
        }
        assert!(
            view.mtq_dipole_cmd_b_a_m2.is_empty(),
            "no MTQ suite: the commanded-dipole channel stays absent",
        );
    }

    #[test]
    fn zero_tick_terminal_keeps_the_dipole_channel_present_for_mtq_suites() {
        // Presence tracks the actuator suite, not tick evidence: a run that
        // latches its terminal outcome at tick 0 on an MTQ-equipped chaser
        // still exports a (zero) commanded-dipole row, so consumers never
        // see the same spacecraft flicker between has-MTQ and no-MTQ
        // depending on when the run terminated.
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, true, 1);
        recorder
            .record_terminal_without_ticks(
                0.0,
                QUAT_IDENTITY,
                [0.0; 3],
                &momenta(0),
                &terminal_reference(0),
            )
            .expect("zero-tick terminal records");
        let view = recorder.finish().expect("finish validates the view");
        assert_eq!(view.len(), 1);
        assert_eq!(
            view.mtq_dipole_cmd_b_a_m2,
            vec![[0.0; 3]],
            "the channel is PRESENT (times-length) with a zero command row",
        );
    }

    #[test]
    fn zero_tick_terminal_is_rejected_once_a_tick_was_recorded() {
        let mut recorder = AocsTelemetryRecorder::new(WHEEL_COUNT, false, 2);
        recorder
            .record_tick(0.0, QUAT_IDENTITY, [0.0; 3], &momenta(0), &tick_output(0))
            .expect("tick records");
        assert!(
            recorder
                .record_terminal_without_ticks(
                    1.0,
                    QUAT_IDENTITY,
                    [0.0; 3],
                    &momenta(1),
                    &terminal_reference(1),
                )
                .is_err(),
            "a ticked run must repeat its live hold via record_terminal",
        );
    }
}
