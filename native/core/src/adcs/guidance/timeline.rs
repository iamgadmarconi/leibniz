//! Guidance mode timeline and mode manager (M4).
//!
//! `ModeTransitionRecord` is REUSED from `crate::analysis::adcs` (single
//! home); it is never redefined here.

use super::{
    AttitudeGuidance, AttitudeReference, GuidanceContext,
    modes::{GuidanceModeConfig, GuidanceModeRegistry},
    slew::{EigenaxisSlew, SLEW_SKIP_ANGLE_RAD, SlewConfig},
};
use crate::{
    analysis::adcs::ModeTransitionRecord,
    math::numerics::quaternion::{quat_angle, quat_error},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_finite, require_strictly_increasing},
    },
};

/// Maximum number of declarative guidance entries compiled for one ADCS
/// component.
pub const MAX_ADCS_GUIDANCE_ENTRIES: usize = 256;

/// One timeline entry: a guidance mode active from `start_s` onward.
#[derive(Debug, Clone)]
pub struct ModeTimelineEntry {
    /// Activation time of this entry, seconds.
    pub start_s: f64,
    /// Guidance mode configuration active from `start_s`.
    pub mode: GuidanceModeConfig,
}

/// Validated, chronologically ordered guidance mode timeline.
#[derive(Debug, Clone)]
pub struct ModeTimeline {
    entries: Vec<ModeTimelineEntry>,
}

impl ModeTimeline {
    /// New validated timeline from chronologically ordered entries.
    ///
    /// Requires a non-empty entry list, finite and strictly increasing
    /// start times, and every mode configuration to validate.
    pub fn new(entries: Vec<ModeTimelineEntry>) -> LeibnizResult<Self> {
        if entries.is_empty() {
            return Err(LeibnizError::validation(
                "mode timeline requires at least one entry",
            ));
        }
        if entries.len() > MAX_ADCS_GUIDANCE_ENTRIES {
            return Err(LeibnizError::validation(format!(
                "mode timeline declares {} entries, exceeding the supported limit of {MAX_ADCS_GUIDANCE_ENTRIES}",
                entries.len()
            )));
        }
        for entry in &entries {
            require_finite(entry.start_s, "mode timeline entry start_s")?;
            entry.mode.validate()?;
        }
        let starts: Vec<f64> = entries.iter().map(|entry| entry.start_s).collect();
        require_strictly_increasing(&starts, "mode timeline start times")?;
        Ok(Self { entries })
    }

    /// The validated timeline entries.
    pub fn entries(&self) -> &[ModeTimelineEntry] {
        &self.entries
    }

    /// Aggregate variable-size quaternion-profile points retained by this
    /// timeline.
    pub fn profile_point_count(&self) -> LeibnizResult<usize> {
        self.entries.iter().try_fold(0usize, |total, entry| {
            total
                .checked_add(entry.mode.profile_point_count())
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "mode timeline profile-point count arithmetic overflow",
                    )
                })
        })
    }

    /// Activation time of the first entry, seconds.
    pub fn first_start_s(&self) -> f64 {
        self.entries[0].start_s
    }

    /// Index of the entry active at time `t`, if any.
    ///
    /// FROZEN right-continuous semantics matching the ZOH convention in
    /// `dynamics/attitude/commands.rs`: entry `k` is active on the
    /// half-open interval `[start_k, start_{k+1})`; the last entry is
    /// active indefinitely; `None` strictly before the first start
    /// (request validation guarantees the first start is at or before the
    /// simulation start).
    pub fn active_index_at(&self, t: f64) -> Option<usize> {
        self.entries.iter().rposition(|entry| entry.start_s <= t)
    }
}

/// Stateful mode manager: resolves the active guidance mode per tick and
/// reports mode transitions. Internal representation is owned by the
/// adcs-guidance package.
pub struct ModeManager {
    /// Entry activation times, seconds (mirrors the validated timeline).
    starts_s: Vec<f64>,
    /// One prebuilt guidance mode per timeline entry.
    modes: Vec<Box<dyn AttitudeGuidance>>,
    /// Index of the mode active at the last resolved tick, if any.
    active_index: Option<usize>,
    /// Eigenaxis slew shaping configuration, applied on mode transitions;
    /// `None` preserves the M5 (unshaped) transition behavior bit-exactly.
    slew: Option<SlewConfig>,
    /// In-progress eigenaxis slew and the timeline index of its TARGET
    /// mode. While active, [`ModeManager::resolve`] and
    /// [`ModeManager::active_reference`] return the slew profile reference;
    /// [`ModeManager::active_mode_id`] reports the target mode's id (the
    /// slew is an internal wrapper, not a mode).
    active_slew: Option<(EigenaxisSlew, usize)>,
}

impl ModeManager {
    /// New mode manager over a validated timeline; prebuilds one guidance
    /// mode per entry via [`GuidanceModeRegistry`].
    ///
    /// `slew` is the optional eigenaxis slew shaping configuration (M6):
    /// `Some(config)` wraps every mode transition in a planned eigenaxis
    /// slew; `None` preserves the M5 (unshaped) behavior bit-exactly.
    pub fn new(timeline: &ModeTimeline, slew: Option<SlewConfig>) -> LeibnizResult<Self> {
        if let Some(config) = &slew {
            config.validate()?;
        }
        let mut modes = Vec::with_capacity(timeline.entries().len());
        for entry in timeline.entries() {
            modes.push(GuidanceModeRegistry::build(&entry.mode)?);
        }
        let starts_s = timeline
            .entries()
            .iter()
            .map(|entry| entry.start_s)
            .collect();
        Ok(Self {
            starts_s,
            modes,
            active_index: None,
            slew,
            active_slew: None,
        })
    }

    /// Resolve the attitude reference for this tick, reporting a transition
    /// record when the active mode changed.
    ///
    /// On a mode change the outgoing mode is also evaluated at this same
    /// context so the record carries both reference quaternions; the first
    /// activation emits no record (and NEVER slews).
    ///
    /// With a slew configuration present, a mode change whose attitude step
    /// exceeds the skip threshold plans an eigenaxis slew at `ctx.t_s` and
    /// emits the transition record ONCE at slew start (record semantics
    /// match M5; downstream agility metrics rely on it). While the slew is
    /// active, this method returns the slew profile reference; when
    /// `ctx.t_s` reaches or passes the slew end time the slew is dropped
    /// and the target mode takes over. FROZEN v1 decision: the slew targets
    /// the incoming reference AS CAPTURED AT SLEW START — a rotating
    /// incoming reference (e.g. LVLH) accumulates a small residual during
    /// the slew that feedback absorbs after handoff. A slew OVERTAKEN
    /// mid-flight by a newer timeline entry hands its profile attitude at
    /// this tick to the replacement transition as `q_from_bi`, so the
    /// commanded reference stays continuous (and a replacement slew stays
    /// rate/accel shaped) across the retarget. With `slew` `None`
    /// this method is bit-identical to the M5 behavior.
    pub fn resolve(
        &mut self,
        ctx: &GuidanceContext<'_>,
    ) -> LeibnizResult<(AttitudeReference, Option<ModeTransitionRecord>)> {
        let active = self.active_index_for(ctx.t_s).ok_or_else(|| {
            LeibnizError::validation(format!(
                "guidance timeline has no active mode at t = {} s: time precedes the first \
                 timeline start at {} s",
                ctx.t_s, self.starts_s[0]
            ))
        })?;

        // Continue an in-progress slew: while active it owns the reference
        // (the record was already emitted at slew start). A slew whose end
        // time has passed is dropped, falling through to the plain mode
        // path. A slew OVERTAKEN mid-flight by a newer timeline entry is
        // also dropped, but its profile attitude at this tick — the
        // reference the loop actually commanded — is captured first, so
        // the replacement transition (and any replacement slew) departs
        // from the commanded reference instead of jumping discontinuously
        // to the overtaken target's attitude.
        let mut overtaken_q_from_bi = None;
        if let Some((slew, target)) = &self.active_slew {
            if ctx.t_s < slew.end_time_s() {
                if *target == active {
                    let reference = slew.reference_at(ctx.t_s)?;
                    self.active_index = Some(active);
                    return Ok((reference, None));
                }
                overtaken_q_from_bi = Some(slew.reference_at(ctx.t_s)?.q_ri);
            }
            self.active_slew = None;
        }

        let mut reference = self.modes[active].reference(ctx)?;
        let record = match self.active_index {
            Some(previous) if previous != active => {
                let outgoing = &self.modes[previous];
                // Mid-slew retarget: the outgoing reference the loop
                // actually held was the slew profile attitude, not the
                // outgoing mode's instantaneous reference.
                let q_from_bi = match overtaken_q_from_bi {
                    Some(q_from_bi) => q_from_bi,
                    None => outgoing.reference(ctx)?.q_ri,
                };
                Some(ModeTransitionRecord {
                    time_s: ctx.t_s,
                    from_mode: outgoing.mode_id().to_string(),
                    to_mode: self.modes[active].mode_id().to_string(),
                    q_from_bi,
                    q_to_bi: reference.q_ri,
                })
            }
            _ => None,
        };
        self.active_index = Some(active);

        // Plan a slew on this transition when configured; a near-zero
        // attitude step (angle at most the skip threshold) skips the slew
        // entirely and behaves exactly like the M5 transition path.
        if let (Some(config), Some(rec)) = (&self.slew, record.as_ref()) {
            let step_rad = quat_angle(quat_error(rec.q_from_bi, rec.q_to_bi));
            if step_rad > SLEW_SKIP_ANGLE_RAD {
                let slew = EigenaxisSlew::plan(rec.q_from_bi, rec.q_to_bi, ctx.t_s, config)?;
                reference = slew.reference_at(ctx.t_s)?;
                self.active_slew = Some((slew, active));
            }
        }

        Ok((reference, record))
    }

    /// Identifier of the currently active mode, if any tick has resolved.
    ///
    /// While a slew is in progress this reports the TARGET mode's id: the
    /// slew is an internal wrapper, not a mode.
    pub fn active_mode_id(&self) -> Option<&'static str> {
        self.active_index.map(|index| self.modes[index].mode_id())
    }

    /// Forget the active mode and any in-progress slew, returning to the
    /// pre-first-tick state: the next [`ModeManager::resolve`] is a first
    /// activation (which never slews) and emits no transition record.
    /// Called by `FswPipeline::initialize` so a reused pipeline never
    /// reports a spurious transition out of a stale mode.
    pub fn reset(&mut self) {
        self.active_index = None;
        self.active_slew = None;
    }

    /// Evaluate the CURRENTLY ACTIVE mode's reference at `ctx` without
    /// resolving the timeline: no state change, no transition record.
    ///
    /// Used for the terminal telemetry sample, where the truth at the final
    /// segment boundary must be paired with the active mode's reference at
    /// that same time (guidance modes are pure functions of the context).
    /// While a slew is in progress (and `ctx.t_s` precedes its end time)
    /// the slew profile reference is returned instead, matching
    /// [`ModeManager::resolve`]. Fails with a validation error if no tick
    /// has resolved yet.
    pub fn active_reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let active = self.active_index.ok_or_else(|| {
            LeibnizError::validation(
                "guidance mode manager: active_reference requires a resolved \
                 tick (no guidance mode is active yet)",
            )
        })?;
        if let Some((slew, _)) = &self.active_slew
            && ctx.t_s < slew.end_time_s()
        {
            return slew.reference_at(ctx.t_s);
        }
        self.modes[active].reference(ctx)
    }

    /// Index of the entry active at `t_s` under the frozen right-continuous
    /// semantics of [`ModeTimeline::active_index_at`].
    fn active_index_for(&self, t_s: f64) -> Option<usize> {
        self.starts_s.iter().rposition(|start| *start <= t_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{estimation::NavigationState, guidance::modes::LvlhHold},
        math::numerics::quaternion::QUAT_IDENTITY,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn nav_stub() -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn circular_ctx(nav: &NavigationState, t_s: f64) -> GuidanceContext<'_> {
        let radius_km = 7000.0;
        GuidanceContext {
            t_s,
            nav,
            orbit_r_i_km: [radius_km, 0.0, 0.0],
            orbit_v_i_km_s: [0.0, (MU_EARTH_KM3_S2 / radius_km).sqrt(), 0.0],
            sun_direction_i: None,
            target: None,
        }
    }

    fn entry(start_s: f64, mode: GuidanceModeConfig) -> ModeTimelineEntry {
        ModeTimelineEntry { start_s, mode }
    }

    fn two_entry_timeline() -> ModeTimeline {
        ModeTimeline::new(vec![
            entry(
                0.0,
                GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            ),
            entry(100.0, GuidanceModeConfig::LvlhHold),
        ])
        .expect("valid two-entry timeline")
    }

    #[test]
    fn timeline_validation_rejections() {
        assert!(matches!(
            ModeTimeline::new(Vec::new()),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            ModeTimeline::new(vec![
                entry(0.0, GuidanceModeConfig::LvlhHold),
                entry(0.0, GuidanceModeConfig::LvlhHold),
            ]),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            ModeTimeline::new(vec![
                entry(100.0, GuidanceModeConfig::LvlhHold),
                entry(0.0, GuidanceModeConfig::LvlhHold),
            ]),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            ModeTimeline::new(vec![entry(f64::NAN, GuidanceModeConfig::LvlhHold)]),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            ModeTimeline::new(vec![entry(
                0.0,
                GuidanceModeConfig::InertialHold {
                    q_ri: [1.01, 0.0, 0.0, 0.0],
                },
            )]),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn timeline_lookup_is_right_continuous() {
        let timeline = two_entry_timeline();
        assert_eq!(timeline.first_start_s(), 0.0);
        assert_eq!(timeline.entries().len(), 2);
        assert_eq!(timeline.active_index_at(-1e-9), None);
        assert_eq!(timeline.active_index_at(0.0), Some(0));
        assert_eq!(timeline.active_index_at(99.999999), Some(0));
        assert_eq!(timeline.active_index_at(100.0), Some(1));
        assert_eq!(timeline.active_index_at(1e9), Some(1));
    }

    #[test]
    fn mode_manager_emits_one_transition_with_reference_quaternions() {
        let timeline = two_entry_timeline();
        let mut manager = ModeManager::new(&timeline, None).expect("manager builds");
        let nav = nav_stub();

        assert_eq!(manager.active_mode_id(), None);

        let (reference, record) = manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        assert!(record.is_none(), "first activation emits no record");
        assert_eq!(manager.active_mode_id(), Some("inertial_hold"));
        assert_eq!(reference.q_ri, QUAT_IDENTITY);

        let (_, record) = manager
            .resolve(&circular_ctx(&nav, 50.0))
            .expect("resolve at t = 50");
        assert!(record.is_none(), "no transition within the same mode");
        assert_eq!(manager.active_mode_id(), Some("inertial_hold"));

        let transition_ctx = circular_ctx(&nav, 100.0);
        let expected_lvlh = LvlhHold::new()
            .reference(&transition_ctx)
            .expect("LVLH reference at t = 100");
        let (reference, record) = manager
            .resolve(&transition_ctx)
            .expect("resolve at t = 100");
        let record = record.expect("transition record at t = 100");
        assert_eq!(record.time_s, 100.0);
        assert_eq!(record.from_mode, "inertial_hold");
        assert_eq!(record.to_mode, "lvlh_hold");
        for (i, (&actual, &expected)) in record
            .q_from_bi
            .iter()
            .zip(QUAT_IDENTITY.iter())
            .enumerate()
        {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "q_from_bi[{i}] must match identity within 1e-12"
            );
        }
        for (i, (&actual, &expected)) in record
            .q_to_bi
            .iter()
            .zip(expected_lvlh.q_ri.iter())
            .enumerate()
        {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "q_to_bi[{i}] must match the LVLH reference within 1e-12"
            );
        }
        for (&actual, &expected) in reference.q_ri.iter().zip(expected_lvlh.q_ri.iter()) {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "returned reference must be the LVLH reference"
            );
        }
        assert_eq!(manager.active_mode_id(), Some("lvlh_hold"));

        let (_, record) = manager
            .resolve(&circular_ctx(&nav, 150.0))
            .expect("resolve at t = 150");
        assert!(record.is_none(), "no repeat record after the transition");

        assert!(matches!(
            manager.resolve(&circular_ctx(&nav, -1.0)),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn reset_forgets_active_mode_so_next_resolve_is_first_activation() {
        let timeline = two_entry_timeline();
        let mut manager = ModeManager::new(&timeline, None).expect("manager builds");
        let nav = nav_stub();

        manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        manager
            .resolve(&circular_ctx(&nav, 100.0))
            .expect("resolve at t = 100");
        assert_eq!(manager.active_mode_id(), Some("lvlh_hold"));

        manager.reset();
        assert_eq!(manager.active_mode_id(), None, "reset forgets the mode");
        let (_, record) = manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve after reset");
        assert!(
            record.is_none(),
            "resolve after reset is a first activation, not a transition \
             out of the stale mode",
        );
        assert_eq!(manager.active_mode_id(), Some("inertial_hold"));
    }

    #[test]
    fn active_reference_evaluates_without_state_change() {
        let timeline = two_entry_timeline();
        let mut manager = ModeManager::new(&timeline, None).expect("manager builds");
        let nav = nav_stub();

        // No tick resolved yet: nothing to evaluate.
        assert!(matches!(
            manager.active_reference(&circular_ctx(&nav, 0.0)),
            Err(LeibnizError::Validation(_))
        ));

        manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        // Evaluate the ACTIVE mode (inertial hold) at a time where the
        // timeline says LVLH — active_reference must not re-resolve.
        let reference = manager
            .active_reference(&circular_ctx(&nav, 150.0))
            .expect("active reference");
        assert_eq!(reference.q_ri, QUAT_IDENTITY, "still the inertial hold");
        assert_eq!(manager.active_mode_id(), Some("inertial_hold"));

        // And a subsequent resolve behaves as if active_reference never
        // happened: the transition fires normally.
        let (_, record) = manager
            .resolve(&circular_ctx(&nav, 150.0))
            .expect("resolve at t = 150");
        assert!(record.is_some(), "transition still fires on resolve");
    }

    // -------------------------------------------------------------------
    // (g), (i) ModeManager eigenaxis slew wrapping
    // -------------------------------------------------------------------

    use crate::math::numerics::quaternion::{quat_angle, quat_error, quat_from_axis_angle};

    /// Two inertial holds: identity, then 60 deg about +y activating at
    /// t = 100 s.
    fn two_hold_timeline() -> (ModeTimeline, [f64; 4]) {
        let q_target =
            quat_from_axis_angle([0.0, 1.0, 0.0], 60.0_f64.to_radians()).expect("valid axis-angle");
        let timeline = ModeTimeline::new(vec![
            entry(
                0.0,
                GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            ),
            entry(100.0, GuidanceModeConfig::InertialHold { q_ri: q_target }),
        ])
        .expect("valid two-hold timeline");
        (timeline, q_target)
    }

    fn slew_config() -> SlewConfig {
        SlewConfig {
            max_rate_rad_s: 0.02,
            max_accel_rad_s2: 0.001,
        }
    }

    #[test]
    fn mode_manager_wraps_transition_in_eigenaxis_slew() {
        let (timeline, q_target) = two_hold_timeline();
        let mut manager = ModeManager::new(&timeline, Some(slew_config())).expect("manager builds");
        let nav = nav_stub();

        let (reference, record) = manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        assert!(record.is_none(), "first activation never slews");
        assert_eq!(reference.q_ri, QUAT_IDENTITY);

        // Transition tick: exactly ONE record, ids/quaternions as captured.
        let (reference, record) = manager
            .resolve(&circular_ctx(&nav, 100.0))
            .expect("resolve at t = 100");
        let record = record.expect("transition record at slew start");
        assert_eq!(record.time_s, 100.0);
        assert_eq!(record.from_mode, "inertial_hold");
        assert_eq!(record.to_mode, "inertial_hold");
        for k in 0..4 {
            assert!(
                (record.q_from_bi[k] - QUAT_IDENTITY[k]).abs() <= 1e-12,
                "q_from_bi[{k}] must be the outgoing hold"
            );
            assert!(
                (record.q_to_bi[k] - q_target[k]).abs() <= 1e-12,
                "q_to_bi[{k}] must be the incoming hold"
            );
        }
        // The slew starts at the outgoing attitude with zero rate.
        assert!(
            quat_angle(quat_error(reference.q_ri, QUAT_IDENTITY)) <= 1e-12,
            "slew-start reference must equal q_from"
        );

        // Active mode id reports the TARGET mode during the slew.
        assert_eq!(manager.active_mode_id(), Some("inertial_hold"));

        // During the slew: profile references interpolate between the
        // holds; no further records; angle to the target decreases
        // monotonically (equivalently the angle from q_from grows).
        let theta = 60.0_f64.to_radians();
        let config = slew_config();
        let expected_duration =
            theta / config.max_rate_rad_s + config.max_rate_rad_s / config.max_accel_rad_s2;
        let mut last_angle_to_target = quat_angle(quat_error(reference.q_ri, q_target));
        for k in 1..=20 {
            let t = 100.0 + expected_duration * k as f64 / 21.0;
            let (reference, record) = manager
                .resolve(&circular_ctx(&nav, t))
                .expect("resolve during the slew");
            assert!(record.is_none(), "no repeat record during the slew");
            let angle_to_target = quat_angle(quat_error(reference.q_ri, q_target));
            assert!(
                angle_to_target < last_angle_to_target,
                "t = {t}: angle to target must decrease monotonically \
                 during the slew"
            );
            let angle_from = quat_angle(quat_error(QUAT_IDENTITY, reference.q_ri));
            assert!(
                angle_from <= theta + 1e-12,
                "t = {t}: profile stays between the holds"
            );
            last_angle_to_target = angle_to_target;

            // active_reference returns the same slew profile reference.
            let held = manager
                .active_reference(&circular_ctx(&nav, t))
                .expect("active reference during the slew");
            assert_eq!(held.q_ri, reference.q_ri);
            assert_eq!(manager.active_mode_id(), Some("inertial_hold"));
        }

        // After end_time_s: exactly the target hold with zero rates, no
        // record (the record was emitted once at slew start). Bit-compare
        // against the captured record quaternion — that is the incoming
        // hold's stored reference, the slew's exact planned end attitude.
        let t_after = 100.0 + expected_duration + 1.0;
        let (reference, record_after) = manager
            .resolve(&circular_ctx(&nav, t_after))
            .expect("resolve after the slew");
        assert!(record_after.is_none(), "no record on slew completion");
        for k in 0..4 {
            assert_eq!(
                reference.q_ri[k].to_bits(),
                record.q_to_bi[k].to_bits(),
                "post-slew reference is exactly the target hold"
            );
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);

        // reset() clears the slew: the next resolve is a first activation.
        manager.reset();
        assert_eq!(manager.active_mode_id(), None);
        let (reference, record_reset) = manager
            .resolve(&circular_ctx(&nav, 100.0))
            .expect("resolve after reset");
        assert!(record_reset.is_none(), "first activation after reset");
        for k in 0..4 {
            assert_eq!(
                reference.q_ri[k].to_bits(),
                record.q_to_bi[k].to_bits(),
                "post-reset resolve delegates directly to the timeline mode"
            );
        }
    }

    #[test]
    fn mid_slew_retarget_plans_from_the_commanded_profile_attitude() {
        // Holds at t = 0 (identity), t = 100 (60 deg about +y), t = 110
        // (40 deg about +x). The first slew (duration ~72 s at 0.02 rad/s
        // / 0.001 rad/s2) is still in progress when the t = 110 entry
        // activates: the retarget must depart from the slew profile
        // attitude the loop actually commanded, NOT jump to the overtaken
        // 60-deg target.
        let q_mid =
            quat_from_axis_angle([0.0, 1.0, 0.0], 60.0_f64.to_radians()).expect("valid axis-angle");
        let q_third =
            quat_from_axis_angle([1.0, 0.0, 0.0], 40.0_f64.to_radians()).expect("valid axis-angle");
        let timeline = ModeTimeline::new(vec![
            entry(
                0.0,
                GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            ),
            entry(100.0, GuidanceModeConfig::InertialHold { q_ri: q_mid }),
            entry(110.0, GuidanceModeConfig::InertialHold { q_ri: q_third }),
        ])
        .expect("valid three-hold timeline");
        let config = slew_config();
        let mut manager =
            ModeManager::new(&timeline, Some(config.clone())).expect("manager builds");
        let nav = nav_stub();

        manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        // First slew starts at t = 100; step through 1-s ticks up to
        // t = 109, tracking the last commanded reference.
        let mut previous_q = manager
            .resolve(&circular_ctx(&nav, 100.0))
            .expect("resolve at t = 100")
            .0
            .q_ri;
        for k in 101..=109 {
            let (reference, record) = manager
                .resolve(&circular_ctx(&nav, k as f64))
                .expect("resolve during the first slew");
            assert!(record.is_none(), "no record during the first slew");
            previous_q = reference.q_ri;
        }

        // Retarget tick: the t = 110 entry overtakes the in-progress slew.
        let (reference, record) = manager
            .resolve(&circular_ctx(&nav, 110.0))
            .expect("resolve at t = 110");
        let record = record.expect("the retarget emits a transition record");

        // Per-tick reference step bound: the profile advances at most
        // max_rate over the 1-s tick.
        let step_bound_rad = config.max_rate_rad_s * 1.0 + 1e-9;
        // The record's q_from is the reference the loop actually held
        // (the mid-slew profile attitude), not the overtaken 60-deg hold
        // (~48 deg away at t = 110).
        let record_step_rad = quat_angle(quat_error(record.q_from_bi, previous_q));
        assert!(
            record_step_rad <= step_bound_rad,
            "record q_from_bi must be the commanded mid-slew attitude: \
             angle from the previous tick's reference is {record_step_rad} \
             rad (bound {step_bound_rad})",
        );
        // The commanded reference stays continuous across the retarget:
        // the replacement slew departs from the captured attitude.
        let reference_step_rad = quat_angle(quat_error(reference.q_ri, previous_q));
        assert!(
            reference_step_rad <= step_bound_rad,
            "the commanded reference must not jump across the retarget: \
             step is {reference_step_rad} rad (bound {step_bound_rad})",
        );
        assert!(
            quat_angle(quat_error(reference.q_ri, record.q_from_bi)) <= 1e-12,
            "the replacement slew starts at the captured q_from attitude",
        );
        assert_eq!(record.time_s, 110.0);
        for k in 0..4 {
            assert!(
                (record.q_to_bi[k] - q_third[k]).abs() <= 1e-12,
                "q_to_bi[{k}] must be the new target hold",
            );
        }

        // The replacement slew keeps the reference rate-limited all the
        // way to the new target.
        let mut previous_q = reference.q_ri;
        for k in 111..=220 {
            let (reference, record) = manager
                .resolve(&circular_ctx(&nav, k as f64))
                .expect("resolve during the replacement slew");
            assert!(record.is_none(), "exactly one record for the retarget");
            let step_rad = quat_angle(quat_error(reference.q_ri, previous_q));
            assert!(
                step_rad <= step_bound_rad,
                "t = {k}: reference step {step_rad} rad exceeds the shaped \
                 bound {step_bound_rad}",
            );
            previous_q = reference.q_ri;
        }
        // And it settles on the new target.
        assert!(
            quat_angle(quat_error(previous_q, q_third)) <= 1e-9,
            "the replacement slew settles on the retargeted hold",
        );
    }

    #[test]
    fn zero_angle_transition_with_slew_config_skips_the_slew() {
        // Both entries hold the SAME attitude: the transition still emits
        // one record but must not plan a slew.
        let timeline = ModeTimeline::new(vec![
            entry(
                0.0,
                GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            ),
            entry(
                100.0,
                GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            ),
        ])
        .expect("valid timeline");
        let mut manager = ModeManager::new(&timeline, Some(slew_config())).expect("manager builds");
        let nav = nav_stub();

        manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        let (reference, record) = manager
            .resolve(&circular_ctx(&nav, 100.0))
            .expect("resolve at t = 100");
        assert!(record.is_some(), "a single transition record still fires");
        assert!(
            manager.active_slew.is_none(),
            "zero-angle transition must not leave slew profile state behind"
        );
        assert_eq!(
            reference.q_ri, QUAT_IDENTITY,
            "immediate target reference, no shaping"
        );

        let (_, record) = manager
            .resolve(&circular_ctx(&nav, 101.0))
            .expect("resolve at t = 101");
        assert!(record.is_none(), "exactly one record for the transition");
    }

    #[test]
    fn slew_config_none_preserves_m5_transition_bit_exactly() {
        // Regression guard for the None path: identical resolve sequence
        // with and without the (absent) slew must return bit-identical
        // references and records.
        let timeline = two_entry_timeline();
        let mut manager = ModeManager::new(&timeline, None).expect("manager builds");
        let nav = nav_stub();

        let (reference_t0, record_t0) = manager
            .resolve(&circular_ctx(&nav, 0.0))
            .expect("resolve at t = 0");
        assert!(record_t0.is_none());
        assert_eq!(reference_t0.q_ri, QUAT_IDENTITY);

        let transition_ctx = circular_ctx(&nav, 100.0);
        let expected = LvlhHold::new()
            .reference(&transition_ctx)
            .expect("LVLH reference at t = 100");
        let (reference, record) = manager
            .resolve(&transition_ctx)
            .expect("resolve at t = 100");
        let record = record.expect("M5 transition record");
        for k in 0..4 {
            assert_eq!(
                reference.q_ri[k].to_bits(),
                expected.q_ri[k].to_bits(),
                "None path must return the incoming mode reference bit-exactly"
            );
            assert_eq!(record.q_to_bi[k].to_bits(), expected.q_ri[k].to_bits());
        }
        for k in 0..3 {
            assert_eq!(
                reference.omega_ref_b_rad_s[k].to_bits(),
                expected.omega_ref_b_rad_s[k].to_bits(),
            );
        }
        assert!(
            manager.active_slew.is_none(),
            "None config never plans a slew"
        );
    }
}
