//! Guidance mode timeline and mode manager (M4).
//!
//! `ModeTransitionRecord` is REUSED from `crate::analysis::adcs` (single
//! home); it is never redefined here.

use super::{
    AttitudeGuidance, AttitudeReference, GuidanceContext,
    modes::{GuidanceModeConfig, GuidanceModeRegistry},
};
use crate::{
    analysis::adcs::ModeTransitionRecord,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_finite, require_strictly_increasing},
    },
};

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
}

impl ModeManager {
    /// New mode manager over a validated timeline; prebuilds one guidance
    /// mode per entry via [`GuidanceModeRegistry`].
    pub fn new(timeline: &ModeTimeline) -> LeibnizResult<Self> {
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
        })
    }

    /// Resolve the attitude reference for this tick, reporting a transition
    /// record when the active mode changed.
    ///
    /// On a mode change the outgoing mode is also evaluated at this same
    /// context so the record carries both reference quaternions; the first
    /// activation emits no record.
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

        let reference = self.modes[active].reference(ctx)?;
        let record = match self.active_index {
            Some(previous) if previous != active => {
                let outgoing = &self.modes[previous];
                let outgoing_reference = outgoing.reference(ctx)?;
                Some(ModeTransitionRecord {
                    time_s: ctx.t_s,
                    from_mode: outgoing.mode_id().to_string(),
                    to_mode: self.modes[active].mode_id().to_string(),
                    q_from_bi: outgoing_reference.q_ri,
                    q_to_bi: reference.q_ri,
                })
            }
            _ => None,
        };
        self.active_index = Some(active);
        Ok((reference, record))
    }

    /// Identifier of the currently active mode, if any tick has resolved.
    pub fn active_mode_id(&self) -> Option<&'static str> {
        self.active_index.map(|index| self.modes[index].mode_id())
    }

    /// Forget the active mode, returning to the pre-first-tick state: the
    /// next [`ModeManager::resolve`] is a first activation and emits no
    /// transition record. Called by `FswPipeline::initialize` so a reused
    /// pipeline never reports a spurious transition out of a stale mode.
    pub fn reset(&mut self) {
        self.active_index = None;
    }

    /// Evaluate the CURRENTLY ACTIVE mode's reference at `ctx` without
    /// resolving the timeline: no state change, no transition record.
    ///
    /// Used for the terminal telemetry sample, where the truth at the final
    /// segment boundary must be paired with the active mode's reference at
    /// that same time (guidance modes are pure functions of the context).
    /// Fails with a validation error if no tick has resolved yet.
    pub fn active_reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let active = self.active_index.ok_or_else(|| {
            LeibnizError::validation(
                "guidance mode manager: active_reference requires a resolved \
                 tick (no guidance mode is active yet)",
            )
        })?;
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
        let mut manager = ModeManager::new(&timeline).expect("manager builds");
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
        let mut manager = ModeManager::new(&timeline).expect("manager builds");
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
        let mut manager = ModeManager::new(&timeline).expect("manager builds");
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
}
