//! RPO phase sequencer (M9): declarative phases (translational + attitude
//! guidance + exit rules) driven per tick with an abort policy (owned by
//! the rpo-sequencer-nav-burns package; shapes frozen by the M9 scaffold).
//!
//! FROZEN conventions: target LVLH frame from `LocalOrbitalBasis::rsw`,
//! relative order `[x, y, z, vx, vy, vz]` in km and km/s; times seconds.
//!
//! FROZEN step semantics (see [`RpoSequencer::step`]): the delta-v-budget
//! abort check runs FIRST, then the active phase's exit rules with OR
//! semantics (first satisfied rule by index wins), then the phase
//! timeout. Budget and timeout share one abort routing: transition to the
//! declared abort phase when one exists and the breach happens outside
//! it; terminate (aborted) otherwise. The budget trigger is ONE-SHOT:
//! once it has routed into the abort phase, the (monotone) delta-v total
//! staying above the budget does not re-trigger — the abort/retreat
//! phase is the budget response and is allowed to spend delta-v. The
//! hold-box dwell timer resets on ANY non-contained step (frozen).

use super::{guidance::TranslationalGuidanceConfig, relative::RelativeState};
use crate::{
    adcs::guidance::GuidanceModeConfig,
    math::numerics::math::{is_finite_vec3, norm3},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_finite, require_optional_positive_finite, require_positive_finite},
    },
};

/// Maximum number of declarative phases in one RPO sequence.
pub const MAX_RPO_PHASES: usize = 256;
/// Maximum number of exit rules attached to one RPO phase.
pub const MAX_RPO_EXIT_RULES_PER_PHASE: usize = 256;
/// Maximum UTF-8 byte length of an RPO phase name.
pub const MAX_RPO_PHASE_NAME_BYTES: usize = 128;

/// Exit rule of an RPO phase: the phase exits when a rule is satisfied.
#[derive(Debug, Clone, PartialEq)]
pub enum RpoExitRule {
    /// Exit when the target range drops strictly below `range_km`.
    RangeBelow {
        /// Range threshold, km.
        range_km: f64,
    },
    /// Exit when the target range rises strictly above `range_km`.
    RangeAbove {
        /// Range threshold, km.
        range_km: f64,
    },
    /// Exit after `duration_s` seconds inside the phase.
    ElapsedInPhase {
        /// In-phase dwell, seconds.
        duration_s: f64,
    },
    /// Exit after dwelling `hold_s` seconds continuously inside an LVLH
    /// box below a relative-speed ceiling (the hold-box arrival criterion).
    ///
    /// The sequencer keeps a SINGLE hold-dwell timer, so a phase declares
    /// at most one `HoldBox` rule; [`RpoPhaseSpec::validate`] rejects
    /// phases with multiple `HoldBox` rules (they would share — and
    /// corrupt — the dwell timer).
    HoldBox {
        /// Box center in target LVLH, km.
        center_lvlh_km: [f64; 3],
        /// Box half extents in target LVLH, km (each positive).
        half_extents_km: [f64; 3],
        /// Relative-speed ceiling inside the box, km/s.
        max_speed_km_s: f64,
        /// Required continuous dwell inside the box, seconds.
        hold_s: f64,
    },
}

impl RpoExitRule {
    /// Structural validation: finite values; positive ranges, durations,
    /// speeds, dwell times, and half extents.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            RpoExitRule::RangeBelow { range_km } => {
                require_positive_finite(*range_km, "exit rule RangeBelow range_km")
            }
            RpoExitRule::RangeAbove { range_km } => {
                require_positive_finite(*range_km, "exit rule RangeAbove range_km")
            }
            RpoExitRule::ElapsedInPhase { duration_s } => {
                require_positive_finite(*duration_s, "exit rule ElapsedInPhase duration_s")
            }
            RpoExitRule::HoldBox {
                center_lvlh_km,
                half_extents_km,
                max_speed_km_s,
                hold_s,
            } => {
                if !is_finite_vec3(*center_lvlh_km) {
                    return Err(LeibnizError::validation(format!(
                        "exit rule HoldBox center_lvlh_km must be finite, got {center_lvlh_km:?}"
                    )));
                }
                for (axis, half) in ["x", "y", "z"].iter().zip(half_extents_km) {
                    require_positive_finite(
                        *half,
                        &format!("exit rule HoldBox half_extents_km[{axis}]"),
                    )?;
                }
                require_positive_finite(*max_speed_km_s, "exit rule HoldBox max_speed_km_s")?;
                require_positive_finite(*hold_s, "exit rule HoldBox hold_s")
            }
        }
    }
}

/// One declarative RPO phase: translational guidance, attitude guidance,
/// and the exit rules that terminate it.
#[derive(Debug, Clone)]
pub struct RpoPhaseSpec {
    /// Human-readable phase name (non-empty after trimming).
    pub name: String,
    /// Translational guidance configuration active during the phase.
    pub translational: TranslationalGuidanceConfig,
    /// Attitude guidance mode active during the phase.
    pub attitude: GuidanceModeConfig,
    /// Exit rules; the phase exits when ANY rule is satisfied (OR
    /// semantics, first satisfied index wins). Empty means the phase never
    /// exits on its own (timeout/abort ends the run).
    pub exit: Vec<RpoExitRule>,
    /// Optional phase timeout, seconds (positive finite when `Some`).
    /// When the in-phase elapsed time exceeds it without any exit rule
    /// firing, the abort routing applies with [`ExitReason::PhaseTimeout`].
    pub max_duration_s: Option<f64>,
}

impl RpoPhaseSpec {
    /// Structural validation of the phase specification: non-empty name,
    /// valid translational and attitude configurations, every exit rule
    /// valid, at most one `HoldBox` rule (the sequencer keeps a single
    /// hold-dwell timer), positive-finite timeout when present.
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation(
                "RPO phase name must be non-empty after trimming",
            ));
        }
        if self.name.len() > MAX_RPO_PHASE_NAME_BYTES {
            return Err(LeibnizError::validation(format!(
                "RPO phase name is {} bytes, exceeding the supported limit of {MAX_RPO_PHASE_NAME_BYTES}",
                self.name.len()
            )));
        }
        if self.exit.len() > MAX_RPO_EXIT_RULES_PER_PHASE {
            return Err(LeibnizError::validation(format!(
                "RPO phase '{}' declares {} exit rules, exceeding the supported limit of {MAX_RPO_EXIT_RULES_PER_PHASE}",
                self.name,
                self.exit.len()
            )));
        }
        self.translational.validate()?;
        self.attitude.validate()?;
        for (index, rule) in self.exit.iter().enumerate() {
            rule.validate().map_err(|e| {
                LeibnizError::validation(format!(
                    "RPO phase '{}' exit rule {index}: {e}",
                    self.name
                ))
            })?;
        }
        let hold_box_count = self
            .exit
            .iter()
            .filter(|rule| matches!(rule, RpoExitRule::HoldBox { .. }))
            .count();
        if hold_box_count > 1 {
            return Err(LeibnizError::validation(format!(
                "RPO phase '{}' declares {hold_box_count} HoldBox exit rules, \
                 but the sequencer keeps a SINGLE hold-dwell timer — multiple \
                 HoldBox rules in one phase would share (and corrupt) it; \
                 declare at most one HoldBox rule per phase",
                self.name,
            )));
        }
        require_optional_positive_finite(
            self.max_duration_s,
            &format!("RPO phase '{}' max_duration_s", self.name),
        )
    }
}

/// Run-level abort policy monitored by the sequencer every tick.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RpoAbortPolicy {
    /// Hard cap on the total commanded delta-v, km/s (positive finite);
    /// exceeding it triggers the abort routing. `None` disables the check.
    pub dv_budget_km_s: Option<f64>,
    /// Index of the phase entered on an abort trigger. `None` means abort
    /// triggers terminate the run instead; range checking against the
    /// phase list is done by [`RpoSequencer::new`].
    pub abort_phase_index: Option<usize>,
}

impl RpoAbortPolicy {
    /// Structural validation: positive-finite budget when present. The
    /// abort-phase index range is checked by the sequencer constructor.
    pub fn validate(&self) -> LeibnizResult<()> {
        require_optional_positive_finite(self.dv_budget_km_s, "abort policy dv_budget_km_s")
    }
}

/// Why a phase exited (recorded on the transition).
#[derive(Debug, Clone, PartialEq)]
pub enum ExitReason {
    /// The exit rule at `rule_index` (into [`RpoPhaseSpec::exit`]) fired.
    RuleSatisfied {
        /// Index of the satisfied rule within the phase's exit list.
        rule_index: usize,
    },
    /// The phase exceeded its `max_duration_s` without an exit rule firing.
    PhaseTimeout,
    /// The cumulative commanded delta-v exceeded the abort-policy budget.
    DvBudgetExceeded,
    /// An Abort-policy safety condition violation forced the abort routing
    /// (M10, via [`RpoSequencer::force_abort`]).
    SafetyViolation {
        /// Frozen safety condition id (`koz[i]` / `corridor[i]` /
        /// `closing_rate[i]` / `passive_abort`).
        condition_id: String,
    },
}

/// One phase transition recorded by the sequencer.
///
/// Terminal-record convention (frozen): when the LAST phase's exit rule
/// fires (sequence success), the sequencer emits a record whose
/// `to_phase` equals `from_phase` — the sequence completed, no phase was
/// entered.
#[derive(Debug, Clone, PartialEq)]
pub struct PhaseTransitionRecord {
    /// Transition time, seconds.
    pub t_s: f64,
    /// Name of the phase exited.
    pub from_phase: String,
    /// Name of the phase entered (equal to `from_phase` on the terminal
    /// completion record).
    pub to_phase: String,
    /// Why the phase exited.
    pub reason: ExitReason,
}

/// Result of one sequencer step.
#[derive(Debug, Clone, PartialEq)]
pub struct SequencerStep {
    /// Index of the phase active AFTER this tick.
    pub phase_index: usize,
    /// True when this tick entered a different phase.
    pub phase_changed: bool,
    /// Transition that occurred at this tick boundary, if any (also `Some`
    /// on the terminal completion record, with `phase_changed` false).
    pub transition: Option<PhaseTransitionRecord>,
    /// True when the final phase has exited (the sequence is complete).
    pub complete: bool,
    /// True when the abort policy terminated the run this tick (or a
    /// previous tick; the aborted state is latched).
    pub aborted: bool,
    /// The trigger that terminated the run when `aborted` latched THIS
    /// tick ([`ExitReason::DvBudgetExceeded`] or
    /// [`ExitReason::PhaseTimeout`]); `None` on non-aborting steps and on
    /// the latched repeats after the aborting tick.
    pub abort_trigger: Option<ExitReason>,
}

/// Tick-driven RPO phase sequencer. Internal representation is owned by
/// the rpo-sequencer-nav-burns package.
///
/// Deterministic pure logic: no RNG, no interior mutability beyond the
/// explicit `&mut self` step state.
pub struct RpoSequencer {
    /// Declared phases, in order (non-empty).
    phases: Vec<RpoPhaseSpec>,
    /// Run-level abort policy.
    abort: RpoAbortPolicy,
    /// Index of the currently active phase.
    active: usize,
    /// Time the active phase was entered, seconds.
    phase_entry_t_s: f64,
    /// Time the chaser last ENTERED continuous hold-box containment;
    /// `None` while not contained (single shared dwell timer, frozen).
    hold_entry_t_s: Option<f64>,
    /// One-shot latch for the delta-v-budget trigger: set when the budget
    /// breach routes into the abort phase, so the monotone delta-v total
    /// staying above the budget does not re-trigger inside the abort
    /// response (which may itself spend delta-v on the retreat).
    budget_abort_fired: bool,
    /// Latched abort state: once the abort policy terminates the run,
    /// every further step reports `aborted` without re-evaluating rules.
    aborted: bool,
}

impl RpoSequencer {
    /// New sequencer over the declared phases and abort policy.
    ///
    /// Rejects an empty phase list, any invalid phase or abort policy, and
    /// an `abort_phase_index` not strictly below `phases.len()`.
    ///
    /// The sequencer starts as if `initialize(0.0)` was called; call
    /// [`RpoSequencer::initialize`] with the run start time before
    /// stepping.
    pub fn new(phases: Vec<RpoPhaseSpec>, abort: RpoAbortPolicy) -> LeibnizResult<Self> {
        if phases.is_empty() {
            return Err(LeibnizError::validation(
                "RPO sequencer requires at least one phase",
            ));
        }
        if phases.len() > MAX_RPO_PHASES {
            return Err(LeibnizError::validation(format!(
                "RPO sequencer declares {} phases, exceeding the supported limit of {MAX_RPO_PHASES}",
                phases.len()
            )));
        }
        for phase in &phases {
            phase.validate()?;
        }
        abort.validate()?;
        if let Some(index) = abort.abort_phase_index
            && index >= phases.len()
        {
            return Err(LeibnizError::validation(format!(
                "abort_phase_index {index} is out of range for {} phases",
                phases.len()
            )));
        }
        Ok(Self {
            phases,
            abort,
            active: 0,
            phase_entry_t_s: 0.0,
            hold_entry_t_s: None,
            budget_abort_fired: false,
            aborted: false,
        })
    }

    /// The declared phases, in order.
    pub fn phases(&self) -> &[RpoPhaseSpec] {
        &self.phases
    }

    /// The currently active phase.
    pub fn active_phase(&self) -> &RpoPhaseSpec {
        &self.phases[self.active]
    }

    /// Reset the sequencer to phase 0 at the run start time, clearing the
    /// hold-box dwell timer and the latched abort state; a reused
    /// sequencer carries no state across a restart.
    pub fn initialize(&mut self, t_start_s: f64) -> LeibnizResult<()> {
        require_finite(t_start_s, "sequencer start time t_start_s")?;
        self.active = 0;
        self.phase_entry_t_s = t_start_s;
        self.hold_entry_t_s = None;
        self.budget_abort_fired = false;
        self.aborted = false;
        Ok(())
    }

    /// Abort routing shared by the budget and timeout triggers (frozen):
    /// a breach OUTSIDE the declared abort phase transitions into it
    /// (recording `reason`); a breach INSIDE the abort phase — or with no
    /// abort phase declared — terminates the run (`aborted`).
    fn route_abort(&mut self, t_s: f64, in_abort_phase: bool, reason: ExitReason) -> SequencerStep {
        if !in_abort_phase && let Some(index) = self.abort.abort_phase_index {
            let from_phase = self.phases[self.active].name.clone();
            let to_phase = self.phases[index].name.clone();
            self.active = index;
            self.phase_entry_t_s = t_s;
            self.hold_entry_t_s = None;
            return SequencerStep {
                phase_index: self.active,
                phase_changed: true,
                transition: Some(PhaseTransitionRecord {
                    t_s,
                    from_phase,
                    to_phase,
                    reason,
                }),
                complete: false,
                aborted: false,
                abort_trigger: None,
            };
        }
        self.aborted = true;
        SequencerStep {
            phase_index: self.active,
            phase_changed: false,
            transition: None,
            complete: false,
            aborted: true,
            abort_trigger: Some(reason),
        }
    }

    /// Force the abort routing from an Abort-policy safety violation
    /// (M10). This is the SERVICE-SIDE ENTRY for safety Abort policies:
    /// the run loop calls it INSTEAD of [`RpoSequencer::step`] on the tick
    /// that consumes a forced abort (a boundary/in-segment condition
    /// violation or a passive-abort prediction), recording the transition
    /// with [`ExitReason::SafetyViolation`].
    ///
    /// Routing (frozen, shared with budget/timeout): a violation OUTSIDE
    /// the declared abort phase transitions into it; a violation INSIDE
    /// the abort phase — a safety breach detected while ALREADY in the
    /// abort phase — or with no abort phase declared terminates the run
    /// (`aborted`). After an abort has latched, further calls report the
    /// latched idempotent step without re-routing (mirrors
    /// [`RpoSequencer::step`]).
    pub fn force_abort(&mut self, t_s: f64, condition_id: String) -> LeibnizResult<SequencerStep> {
        require_finite(t_s, "sequencer force_abort time t_s")?;
        if self.aborted {
            return Ok(SequencerStep {
                phase_index: self.active,
                phase_changed: false,
                transition: None,
                complete: false,
                aborted: true,
                abort_trigger: None,
            });
        }
        let in_abort_phase = self.abort.abort_phase_index == Some(self.active);
        Ok(self.route_abort(
            t_s,
            in_abort_phase,
            ExitReason::SafetyViolation { condition_id },
        ))
    }

    /// Advance the sequencer one control tick.
    ///
    /// FROZEN semantics, in order:
    ///
    /// 1. Delta-v-budget abort check FIRST: when `total_dv_km_s` is
    ///    strictly above the budget, the abort routing applies with
    ///    [`ExitReason::DvBudgetExceeded`] (budget enforcement is polled
    ///    here, one tick after the breaching burn executed). The trigger
    ///    is ONE-SHOT: after it has routed into the abort phase, the
    ///    monotone total staying above the budget does NOT re-trigger —
    ///    the abort phase is the budget response and may spend delta-v
    ///    (a retreat burn) without instantly terminating the run. A
    ///    breach first detected INSIDE the abort phase (or with no abort
    ///    phase declared) still terminates.
    /// 2. Exit rules of the ACTIVE phase, OR semantics — the first
    ///    satisfied rule by index order wins. `RangeBelow`/`RangeAbove`
    ///    compare strictly; `ElapsedInPhase` fires at or above its dwell;
    ///    `HoldBox` fires after continuous containment for `hold_s` — the
    ///    dwell timer starts on the first contained step and RESETS on any
    ///    non-contained step (position outside the box OR speed above the
    ///    ceiling; frozen).
    /// 3. Phase timeout: when no rule fired and the in-phase elapsed time
    ///    strictly exceeds `max_duration_s`, the abort routing applies
    ///    with [`ExitReason::PhaseTimeout`].
    /// 4. On a rule firing: exiting the LAST phase completes the sequence
    ///    (`complete`, phase index unchanged, terminal record with
    ///    `to_phase` equal to `from_phase`); otherwise the sequencer
    ///    advances to the next phase (entry time reset, hold timer
    ///    cleared, full transition record).
    ///
    /// After an abort has latched, every further step reports `aborted`
    /// without re-evaluating rules (idempotent terminal state).
    pub fn step(
        &mut self,
        t_s: f64,
        rel: &RelativeState,
        total_dv_km_s: f64,
    ) -> LeibnizResult<SequencerStep> {
        require_finite(t_s, "sequencer step time t_s")?;
        require_finite(total_dv_km_s, "sequencer total_dv_km_s")?;

        if self.aborted {
            return Ok(SequencerStep {
                phase_index: self.active,
                phase_changed: false,
                transition: None,
                complete: false,
                aborted: true,
                abort_trigger: None,
            });
        }

        let in_abort_phase = self.abort.abort_phase_index == Some(self.active);

        // (1) Budget abort check FIRST (frozen), one-shot: once the breach
        // has routed into the abort phase, the monotone total staying above
        // the budget must not re-trigger (the abort response itself spends
        // delta-v on the retreat).
        if !self.budget_abort_fired
            && let Some(budget) = self.abort.dv_budget_km_s
            && total_dv_km_s > budget
        {
            self.budget_abort_fired = true;
            return Ok(self.route_abort(t_s, in_abort_phase, ExitReason::DvBudgetExceeded));
        }

        // (2) Exit-rule evaluation, OR semantics, first index wins.
        let elapsed_s = t_s - self.phase_entry_t_s;
        let mut hold_entry_t_s = self.hold_entry_t_s;
        let mut fired: Option<usize> = None;
        for (rule_index, rule) in self.phases[self.active].exit.iter().enumerate() {
            let satisfied = match rule {
                RpoExitRule::RangeBelow { range_km } => rel.range_km < *range_km,
                RpoExitRule::RangeAbove { range_km } => rel.range_km > *range_km,
                RpoExitRule::ElapsedInPhase { duration_s } => elapsed_s >= *duration_s,
                RpoExitRule::HoldBox {
                    center_lvlh_km,
                    half_extents_km,
                    max_speed_km_s,
                    hold_s,
                } => {
                    let inside_box = (0..3).all(|axis| {
                        (rel.position_lvlh_km[axis] - center_lvlh_km[axis]).abs()
                            <= half_extents_km[axis]
                    });
                    let slow_enough = norm3(rel.velocity_lvlh_km_s) <= *max_speed_km_s;
                    if inside_box && slow_enough {
                        // First contained step records the entry time.
                        let entry = *hold_entry_t_s.get_or_insert(t_s);
                        t_s - entry >= *hold_s
                    } else {
                        // Any non-contained step resets the timer (frozen).
                        hold_entry_t_s = None;
                        false
                    }
                }
            };
            if satisfied {
                fired = Some(rule_index);
                break;
            }
        }
        self.hold_entry_t_s = hold_entry_t_s;

        if let Some(rule_index) = fired {
            let reason = ExitReason::RuleSatisfied { rule_index };
            let from_phase = self.phases[self.active].name.clone();
            if self.active + 1 == self.phases.len() {
                // Terminal-record convention (frozen): the last phase
                // exited, so the sequence is complete; the record carries
                // to_phase equal to from_phase and the firing reason.
                return Ok(SequencerStep {
                    phase_index: self.active,
                    phase_changed: false,
                    transition: Some(PhaseTransitionRecord {
                        t_s,
                        from_phase: from_phase.clone(),
                        to_phase: from_phase,
                        reason,
                    }),
                    complete: true,
                    aborted: false,
                    abort_trigger: None,
                });
            }
            self.active += 1;
            self.phase_entry_t_s = t_s;
            self.hold_entry_t_s = None;
            let to_phase = self.phases[self.active].name.clone();
            return Ok(SequencerStep {
                phase_index: self.active,
                phase_changed: true,
                transition: Some(PhaseTransitionRecord {
                    t_s,
                    from_phase,
                    to_phase,
                    reason,
                }),
                complete: false,
                aborted: false,
                abort_trigger: None,
            });
        }

        // (3) Phase timeout: same abort routing as the budget breach.
        if let Some(max_duration_s) = self.phases[self.active].max_duration_s
            && elapsed_s > max_duration_s
        {
            return Ok(self.route_abort(t_s, in_abort_phase, ExitReason::PhaseTimeout));
        }

        Ok(SequencerStep {
            phase_index: self.active,
            phase_changed: false,
            transition: None,
            complete: false,
            aborted: false,
            abort_trigger: None,
        })
    }
}

#[cfg(test)]
mod resource_tests {
    use super::*;

    fn phase(name: String, exit: Vec<RpoExitRule>) -> RpoPhaseSpec {
        RpoPhaseSpec {
            name,
            translational: TranslationalGuidanceConfig::Coast,
            attitude: GuidanceModeConfig::LvlhHold,
            exit,
            max_duration_s: None,
        }
    }

    #[test]
    fn rpo_phase_and_exit_caps_accept_exact_and_reject_plus_one() {
        let phases = (0..MAX_RPO_PHASES)
            .map(|index| phase(format!("phase-{index}"), Vec::new()))
            .collect::<Vec<_>>();
        RpoSequencer::new(phases.clone(), RpoAbortPolicy::default())
            .expect("the exact RPO phase ceiling should validate");
        let mut too_many_phases = phases;
        too_many_phases.push(phase("phase-over".to_string(), Vec::new()));
        assert!(RpoSequencer::new(too_many_phases, RpoAbortPolicy::default()).is_err());

        let exits = (0..MAX_RPO_EXIT_RULES_PER_PHASE)
            .map(|index| RpoExitRule::ElapsedInPhase {
                duration_s: index as f64 + 1.0,
            })
            .collect::<Vec<_>>();
        phase("bounded".to_string(), exits.clone())
            .validate()
            .expect("the exact exit-rule ceiling should validate");
        let mut too_many_exits = exits;
        too_many_exits.push(RpoExitRule::ElapsedInPhase { duration_s: 1.0 });
        assert!(
            phase("overflow".to_string(), too_many_exits)
                .validate()
                .is_err()
        );
    }

    #[test]
    fn rpo_phase_name_is_byte_bounded() {
        phase("x".repeat(MAX_RPO_PHASE_NAME_BYTES), Vec::new())
            .validate()
            .expect("the exact phase-name byte ceiling should validate");
        assert!(
            phase("x".repeat(MAX_RPO_PHASE_NAME_BYTES + 1), Vec::new())
                .validate()
                .is_err()
        );
    }
}
