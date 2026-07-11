//! Actuator command seam (ADCS milestone M3): the truth<->FSW contract.
//!
//! [`ActuatorCommands`] is THE single command struct (per-device `Vec`s)
//! shared by dynamics and future FSW layers; no parallel command types are
//! permitted.
//!
//! FROZEN ZOH convention (right-continuous): command `k` is held on the
//! half-open interval from tick `k` (inclusive) to tick `k + 1` (exclusive);
//! `None` before the first tick means zero actuation; the last command is
//! held indefinitely. Integration segments split at tick times so adaptive
//! integrators never step across a command discontinuity.
//!
//! Units are SI rotational throughout: wheel torques N*m, magnetorquer
//! dipoles A*m^2, RCS throttles dimensionless in [0, 1]. Quaternions, where
//! they appear downstream, follow the frozen scalar-first Hamilton
//! [qw, qx, qy, qz] body-to-inertial convention homed in
//! `math/numerics/quaternion.rs`.
//!
//! Exact segment semantics (per-segment hold): the propagation service
//! splits integration segments at tick times AND resolves the active
//! command ONCE per segment via [`ZohCommandSchedule::begin_segment_hold`]
//! / [`ZohCommandSchedule::end_segment_hold`], so every integrator stage
//! evaluation inside a segment — including the final stages a Runge-Kutta
//! scheme places exactly at the segment's right endpoint (DOP853 has
//! stages at c = 1) — sees the segment's own command. Without the hold, a
//! raw right-continuous lookup at a segment end `t == tick_{k+1}` returns
//! command `k + 1` and leaves an error-control-bounded wheel-momentum
//! artifact per interior boundary (measured during M3: about 1e-7 N*m*s
//! with DOP853, not reducible via rtol/atol/max_step), silently violating
//! the exact ZOH bookkeeping `h(t_k) = sum_j u_j * dt_j`.

use std::sync::atomic::{AtomicU64, Ordering};

use crate::runtime::{
    errors::{LeibnizError, LeibnizResult},
    validation::{require_all_finite, require_strictly_increasing},
};

/// Maximum tick count accepted by [`ZohCommandSchedule::new`].
///
/// Mirrors the propagation request's `MAX_T_EVAL_POINTS` guard: every tick
/// becomes one integration segment in the propagation service, so an
/// uncapped schedule would let segment count (and with it dense-output
/// memory and runtime) grow without bound.
pub const MAX_ZOH_COMMAND_TICKS: usize = 250_000;

/// Per-device actuator command set (the frozen truth<->FSW seam).
///
/// One entry per device, in the device order declared by the actuator suite:
/// `wheel_torques_nm` are commanded reaction-wheel motor torques (N*m),
/// `mtq_dipoles_a_m2` are commanded magnetorquer dipoles (A*m^2),
/// `cmg_gimbal_rates_rad_s` are commanded CMG gimbal rates (rad/s), and
/// `rcs_throttles` are dimensionless thruster throttles in [0, 1].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ActuatorCommands {
    /// Commanded reaction-wheel motor torques, N*m, one per wheel.
    pub wheel_torques_nm: Vec<f64>,
    /// Commanded magnetorquer dipoles, A*m^2, one per magnetorquer.
    pub mtq_dipoles_a_m2: Vec<f64>,
    /// Commanded CMG gimbal rates, rad/s, one per CMG (ZOH-held like the
    /// other channels).
    pub cmg_gimbal_rates_rad_s: Vec<f64>,
    /// Commanded RCS thruster throttles, dimensionless in [0, 1].
    pub rcs_throttles: Vec<f64>,
}

impl ActuatorCommands {
    /// All-zero commands sized for the given device counts.
    pub fn zeros(wheel_count: usize, mtq_count: usize, cmg_count: usize, rcs_count: usize) -> Self {
        Self {
            wheel_torques_nm: vec![0.0; wheel_count],
            mtq_dipoles_a_m2: vec![0.0; mtq_count],
            cmg_gimbal_rates_rad_s: vec![0.0; cmg_count],
            rcs_throttles: vec![0.0; rcs_count],
        }
    }

    /// Structural validation: every entry finite; RCS throttles within
    /// [0.0, 1.0] inclusive. Errors name the offending field and index.
    pub fn validate(&self) -> LeibnizResult<()> {
        for (index, value) in self.wheel_torques_nm.iter().enumerate() {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "actuator commands: wheel_torques_nm[{index}] must be finite (got {value})"
                )));
            }
        }
        for (index, value) in self.mtq_dipoles_a_m2.iter().enumerate() {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "actuator commands: mtq_dipoles_a_m2[{index}] must be finite (got {value})"
                )));
            }
        }
        for (index, value) in self.cmg_gimbal_rates_rad_s.iter().enumerate() {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "actuator commands: cmg_gimbal_rates_rad_s[{index}] must be \
                     finite (got {value})"
                )));
            }
        }
        for (index, value) in self.rcs_throttles.iter().enumerate() {
            if !value.is_finite() || !(0.0..=1.0).contains(value) {
                return Err(LeibnizError::validation(format!(
                    "actuator commands: rcs_throttles[{index}] must be finite and \
                     within [0.0, 1.0] (got {value})"
                )));
            }
        }
        Ok(())
    }
}

/// Source of ZOH-held actuator commands consumed by the rigid-body dynamics.
///
/// Frozen right-continuous ZOH semantics: `commands_at(t)` returns the
/// command active at time `t` — command `k` on `[tick_k, tick_{k+1})`,
/// `None` before the first tick (zero actuation), and the last command held
/// indefinitely after the final tick. `discontinuity_times` exposes the tick
/// times so the propagation service can split integration segments at every
/// command discontinuity.
pub trait ActuatorCommandSource: Send + Sync {
    /// Command set active at time `t` (seconds, propagation time base);
    /// `None` means zero actuation (before the first tick).
    fn commands_at(&self, t: f64) -> Option<&ActuatorCommands>;

    /// Strictly increasing tick times (s) at which commands change; the
    /// propagation service splits integration segments at these times.
    fn discontinuity_times(&self) -> &[f64];
}

/// Replayable zero-order-hold command schedule: command `k` is held on the
/// half-open interval `[tick_times_s[k], tick_times_s[k + 1])`; the last
/// command is held indefinitely (frozen right-continuous ZOH convention).
#[derive(Debug)]
pub struct ZohCommandSchedule {
    tick_times_s: Vec<f64>,
    commands: Vec<ActuatorCommands>,
    /// Per-segment hold: f64 bits of the active integration segment's start
    /// time, `f64::NAN` bits when inactive. Set by the propagation service
    /// around each segment it splits at command discontinuities so
    /// `commands_at` resolves the segment's OWN command at every stage
    /// time, including the closed right endpoint. Interior-mutable because
    /// the schedule is shared behind an `Arc` between the service and the
    /// rigid-body dynamics.
    segment_hold_start_bits: AtomicU64,
}

impl Clone for ZohCommandSchedule {
    /// Clones the tick times and commands; the transient per-segment hold
    /// is deliberately NOT inherited (a clone starts with no active
    /// segment).
    fn clone(&self) -> Self {
        Self {
            tick_times_s: self.tick_times_s.clone(),
            commands: self.commands.clone(),
            segment_hold_start_bits: AtomicU64::new(f64::NAN.to_bits()),
        }
    }
}

impl ZohCommandSchedule {
    /// Build a validated schedule from parallel tick-time / command vectors.
    ///
    /// Validation: both vectors must have the same non-zero length; every
    /// tick time must be finite and strictly increasing; every command must
    /// pass [`ActuatorCommands::validate`]; and device counts must be
    /// uniform across ticks (every command has the same `wheel_torques_nm`,
    /// `mtq_dipoles_a_m2`, and `rcs_throttles` lengths as the first).
    pub fn new(tick_times_s: Vec<f64>, commands: Vec<ActuatorCommands>) -> LeibnizResult<Self> {
        if tick_times_s.is_empty() || commands.is_empty() {
            return Err(LeibnizError::validation(
                "zoh schedule: tick_times_s and commands must be non-empty",
            ));
        }
        if tick_times_s.len() != commands.len() {
            return Err(LeibnizError::validation(format!(
                "zoh schedule: tick_times_s length {} does not match commands length {}",
                tick_times_s.len(),
                commands.len()
            )));
        }
        if tick_times_s.len() > MAX_ZOH_COMMAND_TICKS {
            return Err(LeibnizError::validation(format!(
                "zoh schedule: tick count {} exceeds the supported limit of \
                 {MAX_ZOH_COMMAND_TICKS} (every tick becomes an integration \
                 segment in the propagation service)",
                tick_times_s.len()
            )));
        }
        require_all_finite(&tick_times_s, "zoh schedule tick_times_s")?;
        require_strictly_increasing(&tick_times_s, "zoh schedule tick_times_s")?;

        let wheel_count = commands[0].wheel_torques_nm.len();
        let mtq_count = commands[0].mtq_dipoles_a_m2.len();
        let cmg_count = commands[0].cmg_gimbal_rates_rad_s.len();
        let rcs_count = commands[0].rcs_throttles.len();
        for (tick_index, command) in commands.iter().enumerate() {
            command.validate().map_err(|err| match err {
                LeibnizError::Validation(msg) => {
                    LeibnizError::validation(format!("zoh schedule tick {tick_index}: {msg}"))
                }
                other => other,
            })?;
            require_uniform_count(
                tick_index,
                "wheel_torques_nm",
                command.wheel_torques_nm.len(),
                wheel_count,
            )?;
            require_uniform_count(
                tick_index,
                "mtq_dipoles_a_m2",
                command.mtq_dipoles_a_m2.len(),
                mtq_count,
            )?;
            require_uniform_count(
                tick_index,
                "cmg_gimbal_rates_rad_s",
                command.cmg_gimbal_rates_rad_s.len(),
                cmg_count,
            )?;
            require_uniform_count(
                tick_index,
                "rcs_throttles",
                command.rcs_throttles.len(),
                rcs_count,
            )?;
        }

        Ok(Self {
            tick_times_s,
            commands,
            segment_hold_start_bits: AtomicU64::new(f64::NAN.to_bits()),
        })
    }

    /// Begin the per-segment ZOH hold: until [`Self::end_segment_hold`] is
    /// called, `commands_at` resolves every lookup at `segment_start_s`
    /// instead of the queried stage time.
    ///
    /// The propagation service brackets each integration segment it splits
    /// at command discontinuities with this pair, so the segment's command
    /// is resolved once and held over the CLOSED segment — the exact ZOH
    /// solution. Without the hold, the raw right-continuous lookup would
    /// hand the NEXT command to integrator stages evaluated exactly at the
    /// segment's right endpoint (see the module docs).
    pub(crate) fn begin_segment_hold(&self, segment_start_s: f64) {
        debug_assert!(
            segment_start_s.is_finite(),
            "segment hold start must be finite (got {segment_start_s})"
        );
        self.segment_hold_start_bits
            .store(segment_start_s.to_bits(), Ordering::Release);
    }

    /// End the per-segment hold: `commands_at` reverts to the frozen
    /// right-continuous lookup at the queried time.
    pub(crate) fn end_segment_hold(&self) {
        self.segment_hold_start_bits
            .store(f64::NAN.to_bits(), Ordering::Release);
    }

    /// Strictly increasing tick times (s).
    pub fn tick_times_s(&self) -> &[f64] {
        &self.tick_times_s
    }

    /// Copy of this schedule with absolute-axis tick times shifted by
    /// `-shift_s`. Relative-axis ticks (O(mission span)) pass through — see
    /// [`crate::dynamics::propagation::time_axis::is_absolute_axis_time`].
    ///
    /// Part of the FROZEN input time-axis normalization
    /// (`dynamics/propagation/time_axis.rs`): every request with a non-zero
    /// epoch anchor selectively rebases absolute schedule ticks,
    /// independently of whether `t_eval` arrived on the absolute or relative
    /// axis. `span_s` is the epoch-relative grid span, used to REJECT ticks
    /// that are ambiguous under the magnitude heuristic (see
    /// [`crate::dynamics::propagation::time_axis::is_ambiguous_axis_time`])
    /// instead of silently misclassifying them. A selective shift preserves
    /// finiteness for realistic inputs, but a MIX of rebased and
    /// pass-through ticks could still break strict ordering (the ZOH
    /// `active()`/lookup logic requires monotonic ticks), so the result is
    /// re-validated with [`require_strictly_increasing`] before it is
    /// returned. Like `clone`, the transient per-segment hold is
    /// deliberately NOT inherited.
    pub(crate) fn rebased_by_s(&self, shift_s: f64, span_s: f64) -> LeibnizResult<Self> {
        use crate::dynamics::propagation::time_axis::rebase_time_checked;
        // A schedule whose first tick is exactly the runtime origin declares
        // its axis collectively: all strictly increasing ticks are relative.
        // Classifying later ticks independently would corrupt an ordinary
        // `[0, epoch]` schedule by rebasing its last tick onto zero.
        if self.tick_times_s.first() == Some(&0.0) {
            return Ok(self.clone());
        }
        let tick_times_s: Vec<f64> = self
            .tick_times_s
            .iter()
            .map(|tick_time_s| {
                rebase_time_checked(*tick_time_s, shift_s, span_s, "zoh schedule tick")
            })
            .collect::<LeibnizResult<_>>()?;
        require_strictly_increasing(&tick_times_s, "zoh schedule tick_times_s")?;
        Ok(Self {
            tick_times_s,
            commands: self.commands.clone(),
            segment_hold_start_bits: AtomicU64::new(f64::NAN.to_bits()),
        })
    }

    /// Commands, one per tick time (same order).
    pub fn commands(&self) -> &[ActuatorCommands] {
        &self.commands
    }

    /// Reaction-wheel count shared by every command in the schedule.
    pub fn wheel_count(&self) -> usize {
        self.commands
            .first()
            .map_or(0, |command| command.wheel_torques_nm.len())
    }

    /// Magnetorquer count shared by every command in the schedule.
    pub fn mtq_count(&self) -> usize {
        self.commands
            .first()
            .map_or(0, |command| command.mtq_dipoles_a_m2.len())
    }

    /// CMG count shared by every command in the schedule.
    pub fn cmg_count(&self) -> usize {
        self.commands
            .first()
            .map_or(0, |command| command.cmg_gimbal_rates_rad_s.len())
    }

    /// RCS thruster count shared by every command in the schedule.
    pub fn rcs_count(&self) -> usize {
        self.commands
            .first()
            .map_or(0, |command| command.rcs_throttles.len())
    }
}

/// Uniform-device-count guard naming the offending tick index and field.
fn require_uniform_count(
    tick_index: usize,
    field: &str,
    actual: usize,
    expected: usize,
) -> LeibnizResult<()> {
    if actual != expected {
        return Err(LeibnizError::validation(format!(
            "zoh schedule tick {tick_index}: {field} has length {actual}, \
             expected uniform length {expected} across all ticks"
        )));
    }
    Ok(())
}

impl ActuatorCommandSource for ZohCommandSchedule {
    /// Frozen right-continuous ZOH lookup (no allocation, binary search):
    /// command `k` is held on `[tick_times_s[k], tick_times_s[k + 1])`;
    /// `None` for `t` strictly before the first tick; the last command is
    /// held indefinitely at and after the last tick.
    ///
    /// While a per-segment hold is active
    /// ([`Self::begin_segment_hold`]), the lookup is resolved at the held
    /// segment start time instead of `t`, so every stage evaluation inside
    /// a split integration segment sees the segment's own command.
    fn commands_at(&self, t: f64) -> Option<&ActuatorCommands> {
        let hold = f64::from_bits(self.segment_hold_start_bits.load(Ordering::Acquire));
        let t_lookup = if hold.is_nan() { t } else { hold };
        let idx = self.tick_times_s.partition_point(|&tick| tick <= t_lookup);
        if idx == 0 {
            None
        } else {
            Some(&self.commands[idx - 1])
        }
    }

    fn discontinuity_times(&self) -> &[f64] {
        &self.tick_times_s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One-device command with distinguishable per-field values.
    fn cmd(wheel_nm: f64, mtq_a_m2: f64, rcs_throttle: f64) -> ActuatorCommands {
        ActuatorCommands {
            wheel_torques_nm: vec![wheel_nm],
            mtq_dipoles_a_m2: vec![mtq_a_m2],
            rcs_throttles: vec![rcs_throttle],
            cmg_gimbal_rates_rad_s: Vec::new(),
        }
    }

    /// Assert `result` is a `LeibnizError::Validation` whose message
    /// contains every needle.
    fn expect_validation_containing(result: LeibnizResult<ZohCommandSchedule>, needles: &[&str]) {
        let err = result.expect_err("expected a validation error");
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
    fn zoh_lookup_is_right_continuous_and_holds_last_command() {
        let c0 = cmd(0.1, -10.0, 0.0);
        let c1 = cmd(-0.2, 20.0, 0.5);
        let c2 = cmd(0.3, -30.0, 1.0);
        let schedule = ZohCommandSchedule::new(
            vec![0.0, 10.0, 25.0],
            vec![c0.clone(), c1.clone(), c2.clone()],
        )
        .expect("valid schedule");

        // Strictly before the first tick: no actuation.
        assert_eq!(schedule.commands_at(-1e-9), None);
        // Right-continuous at the first tick (inclusive).
        assert_eq!(schedule.commands_at(0.0), Some(&c0));
        // Held up to (but excluding) the next tick.
        assert_eq!(schedule.commands_at(9.999_999_999), Some(&c0));
        // Right-continuous at an interior tick boundary: NEXT command.
        assert_eq!(schedule.commands_at(10.0), Some(&c1));
        assert_eq!(schedule.commands_at(24.999), Some(&c1));
        // Last command held indefinitely at and after the last tick.
        assert_eq!(schedule.commands_at(25.0), Some(&c2));
        assert_eq!(schedule.commands_at(1e9), Some(&c2));
        // Discontinuity times are exactly the tick times.
        assert_eq!(schedule.discontinuity_times(), &[0.0, 10.0, 25.0]);
        assert_eq!(schedule.tick_times_s(), &[0.0, 10.0, 25.0]);
        assert_eq!(schedule.commands(), &[c0, c1, c2]);
    }

    #[test]
    fn segment_hold_resolves_lookups_at_the_segment_start() {
        let c0 = cmd(0.1, -10.0, 0.0);
        let c1 = cmd(-0.2, 20.0, 0.5);
        let c2 = cmd(0.3, -30.0, 1.0);
        let schedule = ZohCommandSchedule::new(
            vec![0.0, 10.0, 25.0],
            vec![c0.clone(), c1.clone(), c2.clone()],
        )
        .expect("valid schedule");

        // Hold the segment [10, 25]: every lookup — including one exactly
        // at the segment's closed right endpoint, where the raw
        // right-continuous lookup would return the NEXT command — resolves
        // at the segment start.
        schedule.begin_segment_hold(10.0);
        assert_eq!(schedule.commands_at(10.0), Some(&c1));
        assert_eq!(schedule.commands_at(17.5), Some(&c1));
        assert_eq!(schedule.commands_at(25.0), Some(&c1), "closed endpoint");
        assert_eq!(schedule.commands_at(1e9), Some(&c1));

        // A segment starting before the first tick holds zero actuation
        // (None) through its closed end at the first tick.
        schedule.begin_segment_hold(-5.0);
        assert_eq!(schedule.commands_at(-5.0), None);
        assert_eq!(schedule.commands_at(0.0), None, "closed endpoint");

        // Ending the hold restores the frozen right-continuous lookup.
        schedule.end_segment_hold();
        assert_eq!(schedule.commands_at(25.0), Some(&c2));
        assert_eq!(schedule.commands_at(10.0), Some(&c1));
        assert_eq!(schedule.commands_at(-1e-9), None);

        // Clones never inherit a transient hold.
        schedule.begin_segment_hold(0.0);
        let cloned = schedule.clone();
        assert_eq!(cloned.commands_at(25.0), Some(&c2));
        assert_eq!(schedule.commands_at(25.0), Some(&c0), "original holds");
        schedule.end_segment_hold();
    }

    #[test]
    fn zoh_construction_rejects_oversized_tick_count() {
        let count = MAX_ZOH_COMMAND_TICKS + 1;
        let tick_times: Vec<f64> = (0..count).map(|k| k as f64).collect();
        let commands = vec![cmd(0.0, 0.0, 0.0); count];
        expect_validation_containing(
            ZohCommandSchedule::new(tick_times, commands),
            &["tick count", "supported limit"],
        );

        // Exactly at the cap is accepted (the guard is exclusive).
        let tick_times: Vec<f64> = (0..MAX_ZOH_COMMAND_TICKS).map(|k| k as f64).collect();
        let commands = vec![cmd(0.0, 0.0, 0.0); MAX_ZOH_COMMAND_TICKS];
        ZohCommandSchedule::new(tick_times, commands)
            .expect("a schedule at the tick cap must build");
    }

    #[test]
    fn zoh_binary_search_matches_linear_scan_reference() {
        // 50 fixed non-uniform tick times: cumulative sums of a fixed
        // positive step pattern, starting before zero.
        const STEP_PATTERN: [f64; 7] = [0.5, 1.25, 3.0, 0.125, 2.75, 0.875, 1.5];
        let mut tick_times = Vec::with_capacity(50);
        let mut t = -4.0;
        for step in STEP_PATTERN.iter().cycle().take(50) {
            tick_times.push(t);
            t += step;
        }
        let commands: Vec<ActuatorCommands> = (0..50)
            .map(|k| {
                cmd(
                    0.25 * k as f64 - 3.0,
                    -2.0 * k as f64,
                    f64::from(k % 5) / 4.0,
                )
            })
            .collect();
        let schedule =
            ZohCommandSchedule::new(tick_times.clone(), commands.clone()).expect("valid schedule");

        // Straightforward linear-scan reference for the same right-continuous
        // ZOH lookup semantics.
        let linear_scan = |t: f64| -> Option<&ActuatorCommands> {
            let mut held = None;
            for (k, &tick) in tick_times.iter().enumerate() {
                if tick <= t {
                    held = Some(&commands[k]);
                } else {
                    break;
                }
            }
            held
        };

        // 500 fixed probe times spanning before / inside / after the ticks.
        let first = tick_times[0];
        let last = *tick_times.last().expect("non-empty ticks");
        let start = first - 7.5;
        let end = last + 12.5;
        for i in 0..500 {
            let probe = start + f64::from(i) * (end - start) / 499.0;
            assert_eq!(
                schedule.commands_at(probe),
                linear_scan(probe),
                "binary search disagrees with linear scan at probe t={probe}"
            );
        }
        // Also probe exactly at every tick time (boundary right-continuity).
        for &tick in &tick_times {
            assert_eq!(
                schedule.commands_at(tick),
                linear_scan(tick),
                "binary search disagrees with linear scan at tick t={tick}"
            );
        }
    }

    #[test]
    fn zoh_construction_rejects_malformed_schedules() {
        // Empty vectors.
        expect_validation_containing(ZohCommandSchedule::new(vec![], vec![]), &["non-empty"]);
        // Length mismatch between times and commands.
        expect_validation_containing(
            ZohCommandSchedule::new(vec![0.0, 1.0], vec![cmd(0.0, 0.0, 0.0)]),
            &["tick_times_s length 2", "commands length 1"],
        );
        // Non-increasing tick times: equal.
        expect_validation_containing(
            ZohCommandSchedule::new(
                vec![0.0, 1.0, 1.0],
                vec![cmd(0.0, 0.0, 0.0), cmd(0.1, 0.0, 0.0), cmd(0.2, 0.0, 0.0)],
            ),
            &["tick_times_s", "strictly increasing"],
        );
        // Non-increasing tick times: decreasing.
        expect_validation_containing(
            ZohCommandSchedule::new(
                vec![0.0, 2.0, 1.0],
                vec![cmd(0.0, 0.0, 0.0), cmd(0.1, 0.0, 0.0), cmd(0.2, 0.0, 0.0)],
            ),
            &["tick_times_s", "strictly increasing"],
        );
        // NaN tick time.
        expect_validation_containing(
            ZohCommandSchedule::new(
                vec![0.0, f64::NAN, 2.0],
                vec![cmd(0.0, 0.0, 0.0), cmd(0.1, 0.0, 0.0), cmd(0.2, 0.0, 0.0)],
            ),
            &["tick_times_s", "finite"],
        );
        // Infinite tick time.
        expect_validation_containing(
            ZohCommandSchedule::new(
                vec![0.0, f64::INFINITY, 2.0],
                vec![cmd(0.0, 0.0, 0.0), cmd(0.1, 0.0, 0.0), cmd(0.2, 0.0, 0.0)],
            ),
            &["tick_times_s", "finite"],
        );
        // NaN wheel torque inside a command (names field and tick).
        expect_validation_containing(
            ZohCommandSchedule::new(
                vec![0.0, 1.0],
                vec![cmd(0.0, 0.0, 0.0), cmd(f64::NAN, 0.0, 0.0)],
            ),
            &["tick 1", "wheel_torques_nm"],
        );
        // RCS throttle above the closed range [0, 1].
        expect_validation_containing(
            ZohCommandSchedule::new(vec![0.0], vec![cmd(0.0, 0.0, 1.5)]),
            &["rcs_throttles"],
        );
        // RCS throttle below the closed range [0, 1].
        expect_validation_containing(
            ZohCommandSchedule::new(vec![0.0], vec![cmd(0.0, 0.0, -0.1)]),
            &["rcs_throttles"],
        );
        // Ragged device counts across ticks: wheel vec length 2 then 1.
        let two_wheels = ActuatorCommands {
            wheel_torques_nm: vec![0.1, 0.2],
            mtq_dipoles_a_m2: vec![0.0],
            rcs_throttles: vec![0.0],
            cmg_gimbal_rates_rad_s: Vec::new(),
        };
        expect_validation_containing(
            ZohCommandSchedule::new(vec![0.0, 1.0], vec![two_wheels, cmd(0.3, 0.0, 0.0)]),
            &["tick 1", "wheel_torques_nm", "uniform"],
        );
    }

    #[test]
    fn actuator_commands_zeros_and_validate_cover_ranges() {
        let zeros = ActuatorCommands::zeros(2, 3, 4, 1);
        assert_eq!(zeros.wheel_torques_nm.len(), 2);
        assert_eq!(zeros.mtq_dipoles_a_m2.len(), 3);
        assert_eq!(zeros.cmg_gimbal_rates_rad_s.len(), 4);
        assert_eq!(zeros.rcs_throttles.len(), 1);
        zeros.validate().expect("all-zero commands are valid");

        // Throttle bounds are inclusive; signed torques and dipoles legal.
        let edge = ActuatorCommands {
            wheel_torques_nm: vec![-5.25, 0.0],
            mtq_dipoles_a_m2: vec![-120.0],
            rcs_throttles: vec![0.0, 1.0],
            cmg_gimbal_rates_rad_s: Vec::new(),
        };
        edge.validate()
            .expect("inclusive throttle bounds and signed commands are valid");
    }

    /// Mixed selective-rebase classification must not silently produce a
    /// non-monotonic schedule: with `shift = 8e8` and a small epoch-relative
    /// span, tick `2.4e8` is classified relative (`|2.4e8 - 8e8| > |2.4e8|`,
    /// passes through unchanged) while tick `4.8e8` is classified absolute
    /// (`|4.8e8 - 8e8| < |4.8e8|`, rebases to `-3.2e8`), which would invert
    /// the tick order. `rebased_by_s` must error instead of returning the
    /// corrupted schedule.
    #[test]
    fn rebase_erroring_on_broken_ordering_instead_of_corrupting_the_schedule() {
        let schedule = ZohCommandSchedule::new(
            vec![2.4e8, 4.8e8],
            vec![cmd(0.1, 0.0, 0.0), cmd(0.2, 0.0, 0.0)],
        )
        .expect("valid schedule");

        let shift_s = 8.0e8;
        let span_s = 1_000.0;
        // Confirm the arithmetic against the heuristic before asserting.
        assert!(
            (2.4e8_f64 - shift_s).abs() > 2.4e8_f64,
            "tick 0 stays relative"
        );
        assert!((4.8e8_f64 - shift_s).abs() < 4.8e8_f64, "tick 1 rebases");

        let err = schedule
            .rebased_by_s(shift_s, span_s)
            .expect_err("mixed classification must not silently invert tick order");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let msg = err.to_string();
        assert!(msg.contains("strictly increasing"), "message was: {msg}");
    }

    #[test]
    fn zoh_device_count_accessors_report_first_command_shape() {
        let command = ActuatorCommands {
            wheel_torques_nm: vec![0.1, -0.2],
            mtq_dipoles_a_m2: vec![1.0, 2.0, -3.0],
            rcs_throttles: vec![0.75],
            cmg_gimbal_rates_rad_s: Vec::new(),
        };
        let schedule = ZohCommandSchedule::new(vec![0.0], vec![command]).expect("valid schedule");
        assert_eq!(schedule.wheel_count(), 2);
        assert_eq!(schedule.mtq_count(), 3);
        assert_eq!(schedule.cmg_count(), 0);
        assert_eq!(schedule.rcs_count(), 1);
    }
}
