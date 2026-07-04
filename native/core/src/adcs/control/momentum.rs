//! Wheel momentum manager (M6): monitors stored wheel momentum and stages
//! MTQ (and optionally RCS) desaturation between the CONTROL and ALLOCATE
//! pipeline stages.
//!
//! SI units: momentum N*m*s, staging gains 1/s, field tesla, dipole A*m^2.
//! The desaturation event record type is REUSED from
//! `crate::analysis::adcs::DesatEventRecord` (single home) — never
//! redefined here.
//!
//! FROZEN stage law (called once per tick, between CONTROL and ALLOCATE):
//! from the body-frame stored wheel momentum `h_b = sum_i s_i h_i` the
//! manager runs a hysteresis window — open at `|h_b| >= h_trigger_nms`,
//! close at `|h_b| <= h_target_nms` — and, while a window is open, stages
//! (i) the MTQ cross-product unload dipole
//! `m = k_mtq_per_s * cross(h_b, B_b) / dot(B_b, B_b)` and (ii) the RCS
//! unload torque request `-k_per_s * h_b`.

use super::ControllerOutput;
use crate::{
    analysis::adcs::DesatEventRecord,
    math::numerics::math::{add3, cross3, dot3, norm3, scale3},
    mission::attitude::ReactionWheelSpec,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_positive_finite,
    },
};

/// Minimum body-field magnitude, tesla, below which the MTQ desaturation
/// dipole is skipped (the cross-product law divides by `dot(B, B)`; a
/// degenerate field sample must not command an unbounded dipole). The
/// hysteresis window stays open — only the dipole for this tick is
/// withheld.
const MIN_DESAT_FIELD_T: f64 = 1.0e-9;

/// RCS desaturation stage configuration (scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct RcsDesatConfig {
    /// Momentum-to-torque staging gain routed to the RCS allocator, 1/s.
    pub k_per_s: f64,
}

/// Momentum manager configuration (scaffold-frozen shape).
#[derive(Debug, Clone, PartialEq)]
pub struct MomentumManagerConfig {
    /// Total stored wheel momentum (RSS, N*m*s) that triggers a
    /// desaturation stage; strictly positive.
    pub h_trigger_nms: f64,
    /// Target total momentum (N*m*s) at which the stage ends; at least 0
    /// and strictly below `h_trigger_nms`.
    pub h_target_nms: f64,
    /// MTQ momentum-unload staging gain, 1/s; at least 0 (0 disables the
    /// MTQ stage).
    pub k_mtq_per_s: f64,
    /// Optional RCS desaturation stage.
    pub rcs: Option<RcsDesatConfig>,
}

impl MomentumManagerConfig {
    /// Structural validation: trigger strictly positive finite; target at
    /// least 0, finite, and strictly below the trigger; MTQ gain finite and
    /// at least 0; an RCS gain (when present) strictly positive finite; and
    /// at least one desaturation authority (`k_mtq_per_s > 0` or an RCS
    /// stage).
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.h_trigger_nms, "momentum manager h_trigger_nms")?;
        if !self.h_target_nms.is_finite()
            || self.h_target_nms < 0.0
            || self.h_target_nms >= self.h_trigger_nms
        {
            return Err(LeibnizError::validation(format!(
                "momentum manager: h_target_nms must be finite, >= 0, and \
                 strictly below h_trigger_nms {} (got {})",
                self.h_trigger_nms, self.h_target_nms,
            )));
        }
        if !self.k_mtq_per_s.is_finite() || self.k_mtq_per_s < 0.0 {
            return Err(LeibnizError::validation(format!(
                "momentum manager: k_mtq_per_s must be finite and >= 0 \
                 (0 disables the MTQ stage), got {}",
                self.k_mtq_per_s,
            )));
        }
        if let Some(rcs) = &self.rcs {
            require_positive_finite(rcs.k_per_s, "momentum manager rcs k_per_s")?;
        }
        if self.k_mtq_per_s == 0.0 && self.rcs.is_none() {
            return Err(LeibnizError::validation(
                "momentum manager: at least one desaturation authority is \
                 required (k_mtq_per_s > 0 or an rcs stage)",
            ));
        }
        Ok(())
    }
}

/// Output of one momentum-manager stage call (pkg-internal seam consumed by
/// the FSW pipeline between CONTROL and ALLOCATE).
#[derive(Debug, Clone)]
pub(crate) struct MomentumStageOutput {
    /// The primary controller output MERGED with the staged desaturation
    /// dipole: `BodyTorque` plus a dipole becomes `Both`; `Dipole` plus a
    /// dipole sums componentwise; `Both` sums the dipole part. When no
    /// dipole is staged this tick the primary output passes through
    /// UNCHANGED (bit-identical).
    pub output: ControllerOutput,
    /// RCS desaturation torque request, N*m body frame (`-k_per_s * h_b`),
    /// or `None` when no RCS stage is configured or no window is open.
    pub rcs_torque_b_nm: Option<[f64; 3]>,
    /// Desaturation events COMPLETED this tick (the window closed here).
    pub desat_events: Vec<DesatEventRecord>,
    /// True while a hysteresis window is open this tick (after processing
    /// this tick's open/close transitions).
    pub desat_active: bool,
}

/// One open desaturation hysteresis window.
#[derive(Debug, Clone, Copy)]
struct DesatWindow {
    /// Tick time at which the window opened, seconds.
    start_time_s: f64,
    /// `|h_b|` at the opening tick, N*m*s.
    start_h_nms: f64,
}

/// Stateful wheel momentum manager: hysteresis-windowed MTQ / RCS
/// desaturation staging. Internal representation — and the
/// `stage()`/`reset()` seam consumed by the FSW pipeline — is owned by the
/// m6-momentum-allocation package.
#[derive(Debug)]
pub struct MomentumManager {
    /// Unit wheel spin axes in the body frame, one per wheel (declaration
    /// order — must match the truth wheel-momentum ordering).
    spin_axes_b: Vec<[f64; 3]>,
    config: MomentumManagerConfig,
    /// Open hysteresis window, if any.
    window: Option<DesatWindow>,
}

impl MomentumManager {
    /// New momentum manager over the declared wheel set with a validated
    /// configuration.
    pub fn new(wheels: &[ReactionWheelSpec], config: MomentumManagerConfig) -> LeibnizResult<Self> {
        config.validate()?;
        if wheels.is_empty() {
            return Err(LeibnizError::validation(
                "momentum manager: at least one reaction wheel is required \
                 (a manager over an empty wheel set can never trigger)",
            ));
        }
        Ok(Self {
            spin_axes_b: wheels.iter().map(ReactionWheelSpec::spin_axis_b).collect(),
            config,
            window: None,
        })
    }

    /// Clear any open hysteresis window WITHOUT emitting an event record.
    /// Called by `FswPipeline::initialize` so a reused pipeline carries no
    /// desaturation state across a restart. (Symmetrically, a window still
    /// open at run end emits no record — only a window that CLOSES emits.)
    pub(crate) fn reset(&mut self) {
        self.window = None;
    }

    /// Run the FROZEN momentum stage for one tick (between CONTROL and
    /// ALLOCATE).
    ///
    /// From the truth wheel momenta the body-frame stored momentum is
    /// `h_b = sum_i s_i h_i` (N*m*s). Hysteresis: with no window open and
    /// `|h_b| >= h_trigger_nms` a window opens at this tick; a window open
    /// with `|h_b| <= h_target_nms` closes at this tick, emitting ONE
    /// [`DesatEventRecord`] (`start_time_s` = opening tick time,
    /// `end_time_s` = this tick time, `delta_momentum_nms` = opening
    /// `|h_b|` minus current `|h_b|`) and staging nothing. While a window
    /// remains open:
    ///
    /// - MTQ (when `k_mtq_per_s > 0` and the field sample is present with
    ///   `|B| >` [`MIN_DESAT_FIELD_T`]): desat dipole
    ///   `m = k_mtq_per_s * cross(h_b, B_b) / dot(B_b, B_b)`. Units:
    ///   `(1/s) * (N*m*s) * T / T^2 = N*m/T = A*m^2` exactly — a named
    ///   NO-conversion point. This realizes the component of
    ///   `-k_mtq_per_s * h_b` orthogonal to `B` (the parallel component is
    ///   magnetically unrealizable).
    /// - RCS (when the `rcs` config is present):
    ///   `rcs_torque_b_nm = -k_per_s * h_b`.
    ///
    /// `_dt_s` is part of the frozen stage signature (reserved for the v2
    /// pulse-train semantics); the v1 laws are rate laws and do not consume
    /// it.
    pub(crate) fn stage(
        &mut self,
        t_s: f64,
        _dt_s: f64,
        primary: &ControllerOutput,
        wheel_momenta_nms: &[f64],
        b_field_b_t: Option<[f64; 3]>,
    ) -> LeibnizResult<MomentumStageOutput> {
        let n = self.spin_axes_b.len();
        if wheel_momenta_nms.len() != n {
            return Err(LeibnizError::validation(format!(
                "momentum manager: wheel_momenta_nms length {} does not \
                 match the wheel count {n}",
                wheel_momenta_nms.len(),
            )));
        }

        // Body-frame stored wheel momentum h_b = sum_i s_i h_i (N*m*s).
        let mut h_b = [0.0_f64; 3];
        for (axis, &h_i) in self.spin_axes_b.iter().zip(wheel_momenta_nms) {
            h_b = add3(h_b, scale3(*axis, h_i));
        }
        let h_mag = norm3(h_b);

        // Hysteresis transitions: open on |h| >= trigger, close on
        // |h| <= target. A window that just opened cannot close in the same
        // tick (trigger > target by construction).
        let mut desat_events = Vec::new();
        if self.window.is_none() && h_mag >= self.config.h_trigger_nms {
            self.window = Some(DesatWindow {
                start_time_s: t_s,
                start_h_nms: h_mag,
            });
        } else if let Some(window) = self.window
            && h_mag <= self.config.h_target_nms
        {
            desat_events.push(DesatEventRecord {
                start_time_s: window.start_time_s,
                end_time_s: t_s,
                delta_momentum_nms: window.start_h_nms - h_mag,
            });
            self.window = None;
        }

        // Staging: only while a window is (still) open. On the closing
        // tick — and below the trigger — the primary output passes through
        // bit-identically and nothing is staged.
        let desat_active = self.window.is_some();
        let mut output = primary.clone();
        let mut rcs_torque_b_nm = None;
        if desat_active {
            if self.config.k_mtq_per_s > 0.0
                && let Some(b_b) = b_field_b_t
                && norm3(b_b) > MIN_DESAT_FIELD_T
            {
                // Named NO-conversion point (see the method docs): the
                // cross-product law lands in A*m^2 exactly.
                let dipole_a_m2 =
                    scale3(cross3(h_b, b_b), self.config.k_mtq_per_s / dot3(b_b, b_b));
                output = merge_desat_dipole(primary, dipole_a_m2);
            }
            if let Some(rcs) = &self.config.rcs {
                rcs_torque_b_nm = Some(scale3(h_b, -rcs.k_per_s));
            }
        }

        Ok(MomentumStageOutput {
            output,
            rcs_torque_b_nm,
            desat_events,
            desat_active,
        })
    }
}

/// Merge the staged desaturation dipole into the primary controller output.
/// Exhaustive match — no wildcard arm: a new `ControllerOutput` variant
/// must decide its merge story at compile time.
fn merge_desat_dipole(primary: &ControllerOutput, desat_dipole_a_m2: [f64; 3]) -> ControllerOutput {
    match primary {
        ControllerOutput::BodyTorque { torque_b_nm } => ControllerOutput::Both {
            torque_b_nm: *torque_b_nm,
            dipole_a_m2: desat_dipole_a_m2,
        },
        ControllerOutput::Dipole { dipole_a_m2 } => ControllerOutput::Dipole {
            dipole_a_m2: add3(*dipole_a_m2, desat_dipole_a_m2),
        },
        ControllerOutput::Both {
            torque_b_nm,
            dipole_a_m2,
        } => ControllerOutput::Both {
            torque_b_nm: *torque_b_nm,
            dipole_a_m2: add3(*dipole_a_m2, desat_dipole_a_m2),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config(trigger: f64, target: f64, k_mtq: f64, rcs_k: Option<f64>) -> MomentumManagerConfig {
        MomentumManagerConfig {
            h_trigger_nms: trigger,
            h_target_nms: target,
            k_mtq_per_s: k_mtq,
            rcs: rcs_k.map(|k_per_s| RcsDesatConfig { k_per_s }),
        }
    }

    /// Three wheels on the body axes e1, e2, e3.
    fn orthogonal_triad() -> Vec<ReactionWheelSpec> {
        [
            ("rw-x", [1.0, 0.0, 0.0]),
            ("rw-y", [0.0, 1.0, 0.0]),
            ("rw-z", [0.0, 0.0, 1.0]),
        ]
        .iter()
        .map(|(name, axis)| {
            ReactionWheelSpec::new(*name, *axis, 0.2, 50.0, 0.05).expect("wheel spec builds")
        })
        .collect()
    }

    fn body_torque(tau: [f64; 3]) -> ControllerOutput {
        ControllerOutput::BodyTorque { torque_b_nm: tau }
    }

    #[test]
    fn momentum_manager_config_validation_covers_the_frozen_rules() {
        config(1.0, 0.2, 0.05, None)
            .validate()
            .expect("MTQ-only config validates");
        config(1.0, 0.0, 0.0, Some(0.1))
            .validate()
            .expect("RCS-only config validates");

        // Trigger must be strictly positive finite.
        assert!(config(0.0, 0.0, 0.05, None).validate().is_err());
        assert!(config(f64::NAN, 0.0, 0.05, None).validate().is_err());
        // Target must be >= 0 and strictly below the trigger.
        assert!(config(1.0, 1.0, 0.05, None).validate().is_err());
        assert!(config(1.0, -0.1, 0.05, None).validate().is_err());
        // MTQ gain must be finite and >= 0.
        assert!(config(1.0, 0.2, -0.05, None).validate().is_err());
        assert!(config(1.0, 0.2, f64::NAN, None).validate().is_err());
        // A present RCS gain must be strictly positive finite.
        assert!(config(1.0, 0.2, 0.05, Some(0.0)).validate().is_err());
        // At least one authority: k_mtq > 0 or rcs Some.
        assert!(matches!(
            config(1.0, 0.2, 0.0, None).validate(),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn empty_wheel_set_rejected() {
        let err = MomentumManager::new(&[], config(1.0, 0.2, 0.05, None))
            .expect_err("empty wheel set must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
    }

    #[test]
    fn mtq_cross_product_dipole_matches_the_hand_value() {
        // h = [4, 0, 0] N*m*s, B_b = [0, 3e-5, 0] T, k_mtq = 0.002 /s:
        // m = 0.002 * cross([4,0,0], [0,3e-5,0]) / 9e-10
        //   = 0.002 * [0, 0, 1.2e-4] / 9e-10 = [0, 0, 266.666...] A*m^2.
        let mut manager = MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.002, None))
            .expect("manager builds");
        let staged = manager
            .stage(
                0.0,
                1.0,
                &body_torque([0.01, 0.02, 0.03]),
                &[4.0, 0.0, 0.0],
                Some([0.0, 3.0e-5, 0.0]),
            )
            .expect("stage runs");
        assert!(staged.desat_active, "|h| = 4 >= trigger 3 opens a window");

        let expected = scale3(cross3([4.0, 0.0, 0.0], [0.0, 3.0e-5, 0.0]), 0.002 / 9.0e-10);
        let hand = [0.0, 0.0, 0.002 * 4.0 * 3.0e-5 / 9.0e-10];
        let ControllerOutput::Both {
            torque_b_nm,
            dipole_a_m2,
        } = staged.output
        else {
            panic!("BodyTorque plus a desat dipole must merge into Both");
        };
        assert_eq!(torque_b_nm, [0.01, 0.02, 0.03], "torque passes through");
        for axis in 0..3 {
            assert!(
                (dipole_a_m2[axis] - expected[axis]).abs() <= 1e-15 * expected[axis].abs().max(1.0),
                "dipole[{axis}] = {} must match {}",
                dipole_a_m2[axis],
                expected[axis],
            );
            assert!(
                (dipole_a_m2[axis] - hand[axis]).abs() <= 1e-12 * hand[axis].abs().max(1.0),
                "dipole[{axis}] = {} must match the hand value {}",
                dipole_a_m2[axis],
                hand[axis],
            );
        }
        // The dipole realizes the unload component orthogonal to B; the
        // hand value is ~266.667 A*m^2 on +z.
        assert!((dipole_a_m2[2] - 266.666_666_666_666_66).abs() <= 1e-9);
    }

    #[test]
    fn hysteresis_window_opens_closes_and_reopens_with_one_record() {
        // Trigger 3, target 1; |h| sequence 2.9, 3.1, 2.0, 0.9, 3.5 on the
        // x wheel alone.
        let mut manager = MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.002, None))
            .expect("manager builds");
        let b = Some([0.0, 3.0e-5, 0.0]);
        let cmd = body_torque([0.0; 3]);

        let s0 = manager
            .stage(0.0, 1.0, &cmd, &[2.9, 0.0, 0.0], b)
            .expect("t0");
        assert!(!s0.desat_active, "2.9 below trigger 3: no window");
        assert!(s0.desat_events.is_empty());

        let s1 = manager
            .stage(1.0, 1.0, &cmd, &[3.1, 0.0, 0.0], b)
            .expect("t1");
        assert!(s1.desat_active, "3.1 at/above trigger 3: window opens");
        assert!(s1.desat_events.is_empty());
        assert!(
            matches!(s1.output, ControllerOutput::Both { .. }),
            "an open window with a field stages a dipole",
        );

        let s2 = manager
            .stage(2.0, 1.0, &cmd, &[2.0, 0.0, 0.0], b)
            .expect("t2");
        assert!(s2.desat_active, "2.0 above target 1: window stays open");
        assert!(s2.desat_events.is_empty());
        assert!(
            matches!(s2.output, ControllerOutput::Both { .. }),
            "the open window keeps commanding",
        );

        let s3 = manager
            .stage(3.0, 1.0, &cmd, &[0.9, 0.0, 0.0], b)
            .expect("t3");
        assert!(!s3.desat_active, "0.9 at/below target 1: window closes");
        assert_eq!(s3.desat_events.len(), 1, "exactly ONE record on close");
        let record = &s3.desat_events[0];
        assert_eq!(record.start_time_s, 1.0, "opened at the t=1 tick");
        assert_eq!(record.end_time_s, 3.0, "closed at the t=3 tick");
        assert!(
            (record.delta_momentum_nms - (3.1 - 0.9)).abs() <= 1e-12,
            "delta = |h_open| - |h_close| = 2.2, got {}",
            record.delta_momentum_nms,
        );
        assert!(
            matches!(s3.output, ControllerOutput::BodyTorque { .. }),
            "the closing tick stages nothing",
        );

        let s4 = manager
            .stage(4.0, 1.0, &cmd, &[3.5, 0.0, 0.0], b)
            .expect("t4");
        assert!(s4.desat_active, "3.5 reopens a second window");
        assert!(s4.desat_events.is_empty());
    }

    #[test]
    fn below_trigger_the_primary_output_passes_through_bit_identically() {
        let mut manager =
            MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.002, Some(0.01)))
                .expect("manager builds");
        let primary = ControllerOutput::Both {
            torque_b_nm: [0.1 + 0.2, -0.3, 1.0 / 3.0],
            dipole_a_m2: [2.0 / 7.0, -1.0e-13, 5.5],
        };
        let staged = manager
            .stage(
                0.0,
                1.0,
                &primary,
                &[0.5, -0.25, 0.125],
                Some([0.0, 3.0e-5, 0.0]),
            )
            .expect("stage runs");
        assert!(!staged.desat_active);
        assert!(staged.rcs_torque_b_nm.is_none());
        assert!(staged.desat_events.is_empty());
        let ControllerOutput::Both {
            torque_b_nm,
            dipole_a_m2,
        } = staged.output
        else {
            panic!("passthrough must preserve the variant");
        };
        let ControllerOutput::Both {
            torque_b_nm: torque_in,
            dipole_a_m2: dipole_in,
        } = primary
        else {
            unreachable!();
        };
        for axis in 0..3 {
            assert_eq!(torque_b_nm[axis].to_bits(), torque_in[axis].to_bits());
            assert_eq!(dipole_a_m2[axis].to_bits(), dipole_in[axis].to_bits());
        }
    }

    #[test]
    fn rcs_request_is_minus_k_times_h_componentwise() {
        let mut manager =
            MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.0, Some(0.02)))
                .expect("manager builds");
        let h = [4.0, -2.0, 1.0];
        let staged = manager
            .stage(0.0, 1.0, &body_torque([0.0; 3]), &h, None)
            .expect("stage runs");
        assert!(staged.desat_active, "|h| > trigger opens a window");
        let request = staged.rcs_torque_b_nm.expect("RCS stage configured");
        for axis in 0..3 {
            let expected = -0.02 * h[axis];
            assert_eq!(
                request[axis].to_bits(),
                expected.to_bits(),
                "rcs request[{axis}] must equal -k_per_s * h_b[{axis}]",
            );
        }
        // k_mtq = 0: no dipole merged even with a window open.
        assert!(matches!(staged.output, ControllerOutput::BodyTorque { .. }));
    }

    #[test]
    fn degenerate_field_skips_the_dipole_but_keeps_the_window() {
        let mut manager = MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.002, None))
            .expect("manager builds");
        let staged = manager
            .stage(
                0.0,
                1.0,
                &body_torque([0.0; 3]),
                &[4.0, 0.0, 0.0],
                Some([0.0, 1.0e-10, 0.0]), // |B| below the 1e-9 T floor.
            )
            .expect("stage runs");
        assert!(staged.desat_active, "the window opens and stays open");
        assert!(
            matches!(staged.output, ControllerOutput::BodyTorque { .. }),
            "no dipole is staged from a degenerate field sample",
        );

        // Same for a missing field sample.
        let staged = manager
            .stage(1.0, 1.0, &body_torque([0.0; 3]), &[4.0, 0.0, 0.0], None)
            .expect("stage runs");
        assert!(staged.desat_active);
        assert!(matches!(staged.output, ControllerOutput::BodyTorque { .. }));
    }

    #[test]
    fn reset_clears_the_window_without_an_event() {
        let mut manager = MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.002, None))
            .expect("manager builds");
        let b = Some([0.0, 3.0e-5, 0.0]);
        let opened = manager
            .stage(0.0, 1.0, &body_torque([0.0; 3]), &[4.0, 0.0, 0.0], b)
            .expect("stage runs");
        assert!(opened.desat_active);

        manager.reset();

        // Below-target momenta after the reset: were the window still open
        // this would close it and emit a record — it must not.
        let staged = manager
            .stage(1.0, 1.0, &body_torque([0.0; 3]), &[0.5, 0.0, 0.0], b)
            .expect("stage runs");
        assert!(!staged.desat_active, "reset cleared the window");
        assert!(
            staged.desat_events.is_empty(),
            "reset emits no event record",
        );
    }

    #[test]
    fn mismatched_momentum_length_rejected() {
        let mut manager = MomentumManager::new(&orthogonal_triad(), config(3.0, 1.0, 0.002, None))
            .expect("manager builds");
        let err = manager
            .stage(0.0, 1.0, &body_torque([0.0; 3]), &[0.0, 0.0], None)
            .expect_err("2-entry momentum slice must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
    }
}
