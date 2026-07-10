//! Attitude-first pointing source (P4).
//!
//! Attitude is obtained ONLY via `analysis::adcs::AttitudeSource` (the
//! shared telemetry seam); the analytic `SolarArrayPointing` variants
//! are the fallback when no attitude source is provided. Incidence
//! math is single-homed in `power/geometry/incidence.rs` (frozen
//! convention 9). Fully deterministic, no RNG.

use std::sync::Arc;

use super::incidence::{IncidenceGeometry, attitude_incidence, lvlh_incidence};
use crate::{
    analysis::{LeibnizResult, adcs::AttitudeSource},
    math::numerics::quaternion::Quat,
    mission::power::SolarArrayPointing,
};

/// Where panel incidence geometry comes from.
///
/// CLOSED enum — consumers match exhaustively with no wildcard arm, so
/// a new variant fails to compile until handled everywhere.
/// No `PartialEq` (holds a trait object).
#[derive(Debug, Clone)]
pub enum PointingSource {
    /// True attitude via the shared `AttitudeSource` seam
    /// (attitude-first path).
    TrueAttitude(Arc<dyn AttitudeSource>),
    /// Analytic ideal sun tracking: incidence 1.0 whenever sunlit.
    AnalyticSunTracking,
    /// Analytic LVLH-fixed array normal (frozen M4 RSW triad).
    AnalyticBodyFixedLvlh {
        /// Array normal, LVLH-frame unit vector.
        normal_lvlh: [f64; 3],
    },
}

impl PointingSource {
    /// Lower a pure-config `SolarArrayPointing` into an analytic source.
    ///
    /// Exhaustive match (no wildcard): a new `SolarArrayPointing`
    /// variant fails to compile here until it is deliberately mapped.
    pub fn from_analytic(pointing: SolarArrayPointing) -> Self {
        match pointing {
            SolarArrayPointing::SunTracking => Self::AnalyticSunTracking,
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh } => {
                Self::AnalyticBodyFixedLvlh { normal_lvlh }
            }
        }
    }

    /// FROZEN attitude-first selection rule: telemetry wins whenever
    /// provided — `Some(source)` yields [`Self::TrueAttitude`]; only a
    /// run that carries NO attitude source at all falls back to the
    /// analytic pointing model via [`Self::from_analytic`].
    pub fn attitude_first(
        attitude: Option<Arc<dyn AttitudeSource>>,
        analytic: SolarArrayPointing,
    ) -> Self {
        match attitude {
            Some(source) => Self::TrueAttitude(source),
            None => Self::from_analytic(analytic),
        }
    }

    /// Resolve the per-epoch pointing state ONCE (TDB `et` seconds past
    /// J2000): the attitude source is queried here — and ONLY here — so
    /// a multi-panel evaluator performs one attitude interpolation per
    /// sample instead of one per panel. Per-panel incidence is then the
    /// pure math of [`ResolvedPointing::incidence`], which is
    /// bit-identical to querying per panel (the source is
    /// deterministic).
    ///
    /// # Error semantics (FROZEN)
    ///
    /// If an explicitly provided attitude source errors INSIDE its time
    /// bounds, the error PROPAGATES — never a silent analytic fallback.
    /// Epochs OUTSIDE `time_bounds()` are ALSO a propagated validation
    /// error (`TelemetryAttitudeSource` clamps only within its 1e-6 s
    /// containment tolerance and errors farther out): callers must
    /// sample within `time_bounds()`; the analytic fallback exists only
    /// for runs that carry NO attitude source at all.
    pub fn resolve_at(&self, epoch_et_s: f64) -> LeibnizResult<ResolvedPointing> {
        match self {
            Self::TrueAttitude(source) => {
                Ok(ResolvedPointing::Attitude(source.attitude_at(epoch_et_s)?))
            }
            Self::AnalyticSunTracking => Ok(ResolvedPointing::SunTracking),
            Self::AnalyticBodyFixedLvlh { normal_lvlh } => Ok(ResolvedPointing::BodyFixedLvlh {
                normal_lvlh: *normal_lvlh,
            }),
        }
    }

    /// Evaluate the incidence factor for one panel normal at one epoch
    /// (TDB `et` seconds past J2000): [`Self::resolve_at`] followed by
    /// [`ResolvedPointing::incidence`]. Error semantics are exactly
    /// those of [`Self::resolve_at`] (attitude errors PROPAGATE — never
    /// a silent analytic fallback).
    ///
    /// Multi-panel callers should resolve once per epoch via
    /// [`Self::resolve_at`] and evaluate panels against the resolved
    /// state instead of calling this per panel.
    pub fn incidence(
        &self,
        epoch_et_s: f64,
        normal_b: [f64; 3],
        geometry: &IncidenceGeometry,
    ) -> LeibnizResult<f64> {
        Ok(self.resolve_at(epoch_et_s)?.incidence(normal_b, geometry))
    }
}

/// A [`PointingSource`] resolved at one epoch: the (possibly fallible,
/// possibly interpolating) attitude query has already happened, so
/// per-panel incidence evaluation is pure, infallible math.
#[derive(Debug, Clone, Copy)]
pub enum ResolvedPointing {
    /// True attitude: the body-to-inertial quaternion at the epoch.
    Attitude(Quat),
    /// Analytic ideal sun tracking.
    SunTracking,
    /// Analytic LVLH-fixed array normal.
    BodyFixedLvlh {
        /// Array normal, LVLH-frame unit vector.
        normal_lvlh: [f64; 3],
    },
}

impl ResolvedPointing {
    /// Evaluate the incidence factor for one panel normal against the
    /// resolved per-epoch pointing state.
    ///
    /// BOTH analytic variants deliberately IGNORE the per-panel
    /// `normal_b` parameter — they reproduce the legacy C7
    /// single-effective-normal array semantics, which is only physically
    /// meaningful for a SINGLE-panel array (a rigid body cannot present
    /// every face to the sun at once; `evaluate_array_illumination`
    /// REJECTS the multi-panel-plus-analytic combination loudly):
    /// - [`Self::SunTracking`] returns exactly `1.0`, the exact legacy
    ///   C7 `SunTracking` semantics (darkness enters only through the
    ///   shadow factor).
    /// - [`Self::BodyFixedLvlh`] delegates to [`lvlh_incidence`] with
    ///   the stored LVLH normal.
    pub fn incidence(&self, normal_b: [f64; 3], geometry: &IncidenceGeometry) -> f64 {
        match self {
            Self::Attitude(q_bi) => attitude_incidence(*q_bi, normal_b, geometry.sun_dir_i),
            Self::SunTracking => 1.0,
            Self::BodyFixedLvlh { normal_lvlh } => lvlh_incidence(
                *normal_lvlh,
                geometry.sc_pos_rel_body_km,
                geometry.sc_vel_i_km_s,
                geometry.sun_dir_i,
            ),
        }
    }
}
