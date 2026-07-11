//! Attitude sampling seam: the [`AttitudeSource`] trait plus the
//! telemetry-backed [`TelemetryAttitudeSource`] over the frozen
//! [`AdcsTelemetryView`] SoA contract. Single home shared by the comms C9
//! link pointing-loss engine and the ADCS M11 payload achieved-access
//! machinery (see the convergence note below).
//!
//! FROZEN conventions: quaternions are scalar-first Hamilton
//! `[qw, qx, qy, qz]`, body-to-inertial (`v_I = C_BI(q) v_B`), single home
//! `math/numerics/quaternion.rs`; time is TDB `et` seconds past J2000
//! everywhere (`epoch_et_s` anchors the relative telemetry `times_s` onto
//! the absolute `et` axis; UTC only at the SPICE boundary).
//!
//! Single home for attitude sampling, shared by the comms C9 link
//! pointing-loss engine AND the ADCS M11 `achieved_access` payload
//! machinery (unified on merge): `achieved_access` imports the
//! [`AttitudeSource`] trait, [`TelemetryAttitudeSource`], and
//! [`AttitudeChannel`] from here rather than defining its own. The payload
//! tier propagates `attitude_at` errors (including out-of-span queries)
//! through the shared fallible switching-function boundary. Do not fork a
//! second attitude-sampling trait.

use crate::{
    analysis::{
        adcs::AdcsTelemetryView,
        budget::{AnalysisBudget, MAX_ANALYSIS_SAMPLES},
    },
    math::numerics::quaternion::{Quat, quat_norm, quat_slerp},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_strictly_increasing,
    },
};

/// Unit-norm tolerance for attitude quaternions accepted by
/// [`TelemetryAttitudeSource::from_samples`] (same value as the frozen
/// telemetry-contract `QUAT_UNIT_TOL` in `analysis/adcs/telemetry.rs`).
const UNIT_QUAT_TOL: f64 = 1.0e-9;

/// Slack allowed when checking an epoch against the source time bounds,
/// seconds: absorbs f64 rounding in absolute-epoch offsets without
/// admitting genuinely out-of-range epochs.
///
/// Same value and rationale as the `pub(crate)`
/// `TRAJECTORY_CONTAINMENT_TOL_S` in `comms/link/service.rs`; re-declared
/// here because `analysis` must never import `comms` (layering:
/// comms depends on analysis, never the reverse). Public so validation
/// boundaries that pre-check a march grid against an [`AttitudeSource`]
/// (e.g. the P6 power simulation service) share the single tolerance
/// home instead of re-declaring it.
pub const ATTITUDE_CONTAINMENT_TOL_S: f64 = 1.0e-6;

/// Maximum samples retained by one telemetry-backed attitude source.
pub const MAX_ATTITUDE_SOURCE_SAMPLES: usize = MAX_ANALYSIS_SAMPLES;

fn validate_attitude_sample_shape(time_count: usize, quaternion_count: usize) -> LeibnizResult<()> {
    if time_count == 0 || quaternion_count == 0 {
        return Err(LeibnizError::validation(format!(
            "TelemetryAttitudeSource::from_samples: times_s and q_bi must be non-empty \
             (got {time_count} times and {quaternion_count} quaternions)"
        )));
    }
    let budget = AnalysisBudget::default();
    budget.validate_sample_count(time_count).map_err(|error| {
        LeibnizError::validation(format!(
            "TelemetryAttitudeSource::from_samples: times_s: {error}"
        ))
    })?;
    budget
        .validate_sample_count(quaternion_count)
        .map_err(|error| {
            LeibnizError::validation(format!(
                "TelemetryAttitudeSource::from_samples: q_bi: {error}"
            ))
        })?;
    if time_count != quaternion_count {
        return Err(LeibnizError::validation(format!(
            "TelemetryAttitudeSource::from_samples: times_s has {time_count} entries but q_bi has \
             {quaternion_count}; the channels must be parallel"
        )));
    }
    budget.checked_total_work(&[
        ("attitude sample count", time_count),
        ("retained time/quaternion scalars", 5),
    ])?;
    Ok(())
}

/// Post-hoc attitude sampling seam: the body-to-inertial attitude of the
/// spacecraft as a function of absolute epoch.
///
/// # Contract
///
/// - Implementations fail explicitly ([`LeibnizError::validation`]) for
///   epochs outside [`Self::time_bounds`]; they never silently clamp the
///   attitude to an edge value for genuinely out-of-range epochs.
/// - `attitude_at` is continuous in the epoch inside the bounds: the
///   comms access engine Brent-refines a switching function built on this
///   source, and a discontinuity would break the root bracketing.
pub trait AttitudeSource: Send + Sync + core::fmt::Debug {
    /// Body-to-inertial quaternion (scalar-first Hamilton) at the given
    /// absolute epoch, TDB `et` seconds past J2000.
    fn attitude_at(&self, epoch_et_s: f64) -> LeibnizResult<Quat>;

    /// Inclusive `(start_et_s, end_et_s)` absolute-epoch bounds over which
    /// [`Self::attitude_at`] is defined.
    fn time_bounds(&self) -> (f64, f64);
}

/// Which telemetry attitude channel a [`TelemetryAttitudeSource`] samples
/// (ADCS M11 payload achieved-access selects between the flown and the
/// commanded attitude; the comms C9 default is the flown/true channel).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttitudeChannel {
    /// The truth attitude channel (`q_true_bi`).
    True,
    /// The commanded/reference attitude channel (`q_ref_bi`).
    Commanded,
}

/// Telemetry-backed attitude source: slerps the selected attitude channel of
/// an [`AdcsTelemetryView`] (anchored at an absolute epoch) between
/// samples.
///
/// FROZEN node-hit contract: when the queried epoch coincides exactly
/// with a stored sample time, the stored quaternion is returned
/// bit-exactly (no interpolation round-trip). Single-sample sources are
/// legal; their bounds collapse to one instant.
#[derive(Debug, Clone)]
pub struct TelemetryAttitudeSource {
    /// Absolute sample epochs, TDB `et` seconds past J2000, strictly
    /// increasing.
    times_et_s: Vec<f64>,
    /// Body-to-inertial quaternion per sample, scalar-first Hamilton.
    q_bi: Vec<[f64; 4]>,
    time_bounds: (f64, f64),
}

impl TelemetryAttitudeSource {
    /// Validate retained channel lengths before an adapter copies either
    /// sample vector across a transport boundary.
    pub fn validate_sample_shape(time_count: usize, quaternion_count: usize) -> LeibnizResult<()> {
        validate_attitude_sample_shape(time_count, quaternion_count)
    }

    /// Build from raw attitude samples: `times_s` relative to
    /// `epoch_et_s`, quaternions scalar-first Hamilton body-to-inertial.
    ///
    /// Validation: `epoch_et_s` finite; both lists non-empty and of equal
    /// length; `times_s` finite and strictly increasing (also on the
    /// stored absolute axis `epoch_et_s + times_s[i]`, which f64 rounding
    /// could otherwise collapse for large epochs); every quaternion
    /// finite and unit within [`UNIT_QUAT_TOL`].
    pub fn from_samples(
        times_s: Vec<f64>,
        q_bi: Vec<[f64; 4]>,
        epoch_et_s: f64,
    ) -> LeibnizResult<Self> {
        Self::validate_sample_shape(times_s.len(), q_bi.len())?;
        if !epoch_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TelemetryAttitudeSource::from_samples: epoch_et_s = {epoch_et_s} must be finite",
            )));
        }
        // `require_strictly_increasing` checks pairwise finiteness, which
        // covers every element except in the single-sample case — guard
        // the lone first element explicitly.
        if !times_s[0].is_finite() {
            return Err(LeibnizError::validation(format!(
                "TelemetryAttitudeSource::from_samples: times_s[0] = {} must be finite",
                times_s[0],
            )));
        }
        require_strictly_increasing(&times_s, "TelemetryAttitudeSource::from_samples: times_s")?;
        for (i, &q) in q_bi.iter().enumerate() {
            let norm_err = (quat_norm(q) - 1.0).abs();
            if q.iter().any(|c| !c.is_finite()) || norm_err > UNIT_QUAT_TOL {
                return Err(LeibnizError::validation(format!(
                    "TelemetryAttitudeSource::from_samples: q_bi[{i}] = {q:?} must be a finite \
                     unit quaternion within {UNIT_QUAT_TOL:e}",
                )));
            }
        }

        let times_et_s: Vec<f64> = times_s.iter().map(|&t| epoch_et_s + t).collect();
        // Guard the stored absolute axis too: a large epoch_et_s can round
        // adjacent shifted times onto the same f64 value, which would make
        // the interpolation interval degenerate.
        require_strictly_increasing(
            &times_et_s,
            "TelemetryAttitudeSource::from_samples: times_et_s (epoch_et_s + times_s)",
        )?;

        let time_bounds = (times_et_s[0], times_et_s[times_et_s.len() - 1]);
        Ok(Self {
            times_et_s,
            q_bi,
            time_bounds,
        })
    }

    /// Build from the true-attitude channel (`times_s`, `q_true_bi`) of a
    /// telemetry view anchored at `epoch_et_s` (the comms C9 default).
    ///
    /// Convenience wrapper over [`Self::from_view_channel`] with
    /// [`AttitudeChannel::True`].
    pub fn new(view: &AdcsTelemetryView, epoch_et_s: f64) -> LeibnizResult<Self> {
        Self::from_view_channel(view, AttitudeChannel::True, epoch_et_s)
    }

    /// Build from a chosen attitude `channel` of a telemetry view anchored
    /// at `epoch_et_s` (the ADCS M11 payload tier samples both the flown
    /// `True` and the `Commanded` channels).
    ///
    /// Preflights the retained sample shape, calls
    /// [`AdcsTelemetryView::validate`], then delegates to
    /// [`Self::from_samples`]. The view is read-only here — the frozen M0
    /// telemetry contract is consumed, never extended.
    pub fn from_view_channel(
        view: &AdcsTelemetryView,
        channel: AttitudeChannel,
        epoch_et_s: f64,
    ) -> LeibnizResult<Self> {
        let quats = match channel {
            AttitudeChannel::True => &view.q_true_bi,
            AttitudeChannel::Commanded => &view.q_ref_bi,
        };
        Self::validate_sample_shape(view.times_s.len(), quats.len())?;
        view.validate()?;
        Self::from_samples(view.times_s.clone(), quats.clone(), epoch_et_s)
    }
}

impl AttitudeSource for TelemetryAttitudeSource {
    /// Attitude at an absolute epoch, with the FROZEN node-hit contract:
    /// an epoch equal to a stored sample time returns the stored
    /// quaternion bit-exactly. Epochs within [`ATTITUDE_CONTAINMENT_TOL_S`]
    /// of the bounds are clamped onto the edge node; anything farther out
    /// is a validation error.
    fn attitude_at(&self, epoch_et_s: f64) -> LeibnizResult<Quat> {
        let (t0, t1) = self.time_bounds();
        // Negated containment form so a NaN epoch also fails the check.
        let lo = t0 - ATTITUDE_CONTAINMENT_TOL_S;
        let hi = t1 + ATTITUDE_CONTAINMENT_TOL_S;
        if !(lo..=hi).contains(&epoch_et_s) {
            return Err(LeibnizError::validation(format!(
                "TelemetryAttitudeSource::attitude_at: epoch_et_s = {epoch_et_s} is outside the \
                 source time bounds [{t0}, {t1}] (containment tolerance \
                 {ATTITUDE_CONTAINMENT_TOL_S:e} s)",
            )));
        }
        let t = epoch_et_s.clamp(t0, t1);

        // Greatest index i with times_et_s[i] <= t; t >= t0 after the clamp,
        // so at least one sample qualifies.
        let i = self.times_et_s.partition_point(|&s| s <= t) - 1;
        if self.times_et_s[i] == t {
            // FROZEN node-hit contract: bit-exact stored sample.
            return Ok(self.q_bi[i]);
        }
        // t now lies strictly between samples i and i+1 (an exact hit on
        // the last node — the only case where i+1 could overflow — was
        // returned above), so u is strictly inside (0, 1). The single-home
        // `quat_slerp` normalizes its endpoints, so as u -> 0+ the reference
        // tends to `normalize(q_bi[i])` rather than the raw node-hit sample;
        // since samples are stored unit within 1e-9 this leaves at most a
        // ~1e-9 removable discontinuity at nodes — far below the pointing-loss
        // margin resolution the access engine Brent-refines against.
        let u = (t - self.times_et_s[i]) / (self.times_et_s[i + 1] - self.times_et_s[i]);
        quat_slerp(self.q_bi[i], self.q_bi[i + 1], u).map_err(|e| {
            LeibnizError::validation(format!(
                "TelemetryAttitudeSource::attitude_at: slerp between samples {i} and {} failed \
                 for epoch_et_s = {epoch_et_s} (u = {u}): {e}",
                i + 1,
            ))
        })
    }

    fn time_bounds(&self) -> (f64, f64) {
        self.time_bounds
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::quaternion::{
        quat_angle, quat_error, quat_from_axis_angle, quat_mul,
    };

    /// Unit rotation axis for the constant-rate fixture (exactly unit in
    /// reals: 0.36² + 0.48² + 0.8² = 1).
    const AXIS: [f64; 3] = [0.36, 0.48, 0.8];

    /// Constant-rate rotation fixture: 11 samples at t = 0..=10 s, angle
    /// 0.05·t rad about [`AXIS`].
    fn constant_rate_samples() -> (Vec<f64>, Vec<[f64; 4]>) {
        let times: Vec<f64> = (0..=10).map(f64::from).collect();
        let quats: Vec<[f64; 4]> = times
            .iter()
            .map(|&t| quat_from_axis_angle(AXIS, 0.05 * t).expect("fixture quat"))
            .collect();
        (times, quats)
    }

    /// Well-formed telemetry view over the constant-rate fixture with
    /// `q_ref_bi` mirrored from `q_true_bi` and zero rates.
    fn constant_rate_view() -> AdcsTelemetryView {
        let (times_s, q_true_bi) = constant_rate_samples();
        let n = times_s.len();
        AdcsTelemetryView {
            times_s,
            q_ref_bi: q_true_bi.clone(),
            q_true_bi,
            omega_true_b_rad_s: vec![[0.0; 3]; n],
            ..Default::default()
        }
    }

    fn assert_validation_containing<T: core::fmt::Debug>(
        result: LeibnizResult<T>,
        needles: &[&str],
    ) {
        match result {
            Err(LeibnizError::Validation(msg)) => {
                for needle in needles {
                    assert!(
                        msg.contains(needle),
                        "validation message {msg:?} must contain {needle:?}",
                    );
                }
            }
            other => panic!("expected a validation error, got {other:?}"),
        }
    }

    fn assert_quat_bits_equal(actual: Quat, expected: Quat, label: &str) {
        for k in 0..4 {
            assert_eq!(
                actual[k].to_bits(),
                expected[k].to_bits(),
                "{label}: component {k} not bit-exact: actual {actual:?}, \
                 expected {expected:?}",
            );
        }
    }

    /// FROZEN node-hit contract (C9 key test dependency): sampling exactly
    /// on a telemetry node returns the stored quaternion bit-exactly.
    #[test]
    fn telemetry_source_node_hits_bit_exact() {
        let (times, quats) = constant_rate_samples();
        let source = TelemetryAttitudeSource::from_samples(times.clone(), quats.clone(), 0.0)
            .expect("fixture source builds");
        for (i, (&t, &q)) in times.iter().zip(&quats).enumerate() {
            let got = source.attitude_at(t).expect("node epoch is in bounds");
            assert_quat_bits_equal(got, q, &format!("node {i} (t = {t} s)"));
        }
    }

    #[test]
    fn attitude_sample_shape_is_bounded_before_channel_scans_or_clones() {
        validate_attitude_sample_shape(MAX_ATTITUDE_SOURCE_SAMPLES, MAX_ATTITUDE_SOURCE_SAMPLES)
            .expect("attitude sample limit should validate");

        let error = validate_attitude_sample_shape(
            MAX_ATTITUDE_SOURCE_SAMPLES + 1,
            MAX_ATTITUDE_SOURCE_SAMPLES + 1,
        )
        .expect_err("attitude sample limit + 1 must fail");
        assert!(error.to_string().contains("sample count"));
        assert!(validate_attitude_sample_shape(2, 1).is_err());
    }

    #[test]
    fn telemetry_source_slerp_matches_constant_rate_closed_form() {
        // Same-axis slerp is exact interpolation of the rotation angle, so
        // off-node samples of a constant-rate rotation match the closed
        // form to interpolation round-off.
        let (times, quats) = constant_rate_samples();
        let source = TelemetryAttitudeSource::from_samples(times, quats, 0.0)
            .expect("fixture source builds");
        for &t in &[2.5, 7.25] {
            let got = source.attitude_at(t).expect("epoch is in bounds");
            let expected = quat_from_axis_angle(AXIS, 0.05 * t).expect("closed form");
            let angle_err = quat_angle(quat_error(expected, got));
            assert!(
                angle_err <= 1.0e-12,
                "t = {t} s: closed-form error angle {angle_err:e} rad > 1e-12",
            );
        }
    }

    #[test]
    fn telemetry_source_epoch_offset_shifts_bounds() {
        let (times, quats) = constant_rate_samples();
        let source = TelemetryAttitudeSource::from_samples(times, quats, 1000.0)
            .expect("fixture source builds");
        assert_eq!(source.time_bounds(), (1000.0, 1010.0));

        // Absolute epochs sample the shifted timeline.
        let got = source.attitude_at(1002.5).expect("epoch is in bounds");
        let expected = quat_from_axis_angle(AXIS, 0.05 * 2.5).expect("closed form");
        let angle_err = quat_angle(quat_error(expected, got));
        assert!(
            angle_err <= 1.0e-12,
            "t = 1002.5 et: closed-form error angle {angle_err:e} rad > 1e-12",
        );

        // The un-shifted relative time is now out of bounds and the error
        // names both bounds.
        assert_validation_containing(source.attitude_at(2.5), &["2.5", "1000", "1010"]);
    }

    #[test]
    fn telemetry_source_rejects_out_of_bounds_and_bad_input() {
        let (times, quats) = constant_rate_samples();
        let source = TelemetryAttitudeSource::from_samples(times.clone(), quats.clone(), 0.0)
            .expect("fixture source builds");

        // Beyond the 1e-6 s containment tolerance: explicit failure.
        assert_validation_containing(source.attitude_at(-1.0e-3), &["epoch_et_s", "0", "10"]);
        assert_validation_containing(source.attitude_at(10.001), &["epoch_et_s", "0", "10"]);
        assert_validation_containing(source.attitude_at(f64::NAN), &["epoch_et_s"]);

        // Within tolerance: clamped onto the edge node bit-exactly.
        let before = source
            .attitude_at(-0.5e-6)
            .expect("within containment tolerance");
        assert_quat_bits_equal(before, quats[0], "clamp onto first node");
        let after = source
            .attitude_at(10.0 + 0.5e-6)
            .expect("within containment tolerance");
        assert_quat_bits_equal(after, quats[10], "clamp onto last node");

        // Construction rejections, each naming the offending field.
        assert_validation_containing(
            TelemetryAttitudeSource::from_samples(vec![], vec![], 0.0),
            &["times_s", "q_bi", "non-empty"],
        );
        assert_validation_containing(
            TelemetryAttitudeSource::from_samples(times.clone(), quats[..10].to_vec(), 0.0),
            &["times_s", "q_bi", "11", "10"],
        );
        assert_validation_containing(
            TelemetryAttitudeSource::from_samples(vec![0.0, 1.0, 1.0], quats[..3].to_vec(), 0.0),
            &["times_s", "strictly increasing"],
        );
        let mut non_unit = quats.clone();
        non_unit[3] = [1.01, 0.0, 0.0, 0.0];
        assert_validation_containing(
            TelemetryAttitudeSource::from_samples(times.clone(), non_unit, 0.0),
            &["q_bi[3]", "1.01", "unit quaternion"],
        );
        let mut non_finite = quats.clone();
        non_finite[5] = [f64::NAN, 0.0, 0.0, 0.0];
        assert_validation_containing(
            TelemetryAttitudeSource::from_samples(times.clone(), non_finite, 0.0),
            &["q_bi[5]", "unit quaternion"],
        );
        assert_validation_containing(
            TelemetryAttitudeSource::from_samples(times, quats, f64::NAN),
            &["epoch_et_s", "finite"],
        );
    }

    #[test]
    fn telemetry_source_single_sample_bounds_collapse_to_one_instant() {
        let q = quat_from_axis_angle(AXIS, 0.3).expect("fixture quat");
        let source = TelemetryAttitudeSource::from_samples(vec![4.0], vec![q], 100.0)
            .expect("single-sample source is legal");
        assert_eq!(source.time_bounds(), (104.0, 104.0));
        assert_quat_bits_equal(
            source.attitude_at(104.0).expect("the one instant"),
            q,
            "single-sample node hit",
        );
        assert_validation_containing(source.attitude_at(104.1), &["epoch_et_s", "104"]);
    }

    #[test]
    fn telemetry_source_from_view_matches_from_samples() {
        let view = constant_rate_view();
        view.validate().expect("fixture view is valid");

        let from_view =
            TelemetryAttitudeSource::new(&view, 500.0).expect("source from view builds");
        let from_samples =
            TelemetryAttitudeSource::from_samples(view.times_s, view.q_true_bi, 500.0)
                .expect("source from raw channels builds");
        assert_eq!(from_view.times_et_s, from_samples.times_et_s);
        assert_eq!(from_view.q_bi, from_samples.q_bi);

        // An invalid view (non-unit quaternion) is rejected via
        // AdcsTelemetryView::validate before any channel is consumed.
        let mut invalid = constant_rate_view();
        invalid.q_true_bi[2] = [1.01, 0.0, 0.0, 0.0];
        assert_validation_containing(
            TelemetryAttitudeSource::new(&invalid, 500.0),
            &["AdcsTelemetryView", "q_true_bi"],
        );
    }

    #[test]
    fn from_view_channel_selects_true_vs_commanded() {
        // The ADCS M11 payload tier samples BOTH channels: True must pick
        // q_true_bi, Commanded must pick q_ref_bi. Offset the commanded
        // channel by a fixed rotation so the two genuinely differ.
        let mut view = constant_rate_view();
        let offset = quat_from_axis_angle([0.0, 0.0, 1.0], 0.5).unwrap();
        view.q_ref_bi = view
            .q_true_bi
            .iter()
            .map(|&q| quat_mul(offset, q))
            .collect();
        view.validate().expect("fixture view is valid");
        assert!(
            quat_angle(quat_error(view.q_true_bi[0], view.q_ref_bi[0])) > 0.4,
            "fixture channels must differ so the selection is non-vacuous",
        );

        let epoch = 100.0;
        let true_src =
            TelemetryAttitudeSource::from_view_channel(&view, AttitudeChannel::True, epoch)
                .expect("true channel builds");
        let cmd_src =
            TelemetryAttitudeSource::from_view_channel(&view, AttitudeChannel::Commanded, epoch)
                .expect("commanded channel builds");

        // A node-hit at the first sample returns the SELECTED channel bitwise.
        let t0 = epoch + view.times_s[0];
        assert_quat_bits_equal(
            true_src.attitude_at(t0).unwrap(),
            view.q_true_bi[0],
            "true channel node 0",
        );
        assert_quat_bits_equal(
            cmd_src.attitude_at(t0).unwrap(),
            view.q_ref_bi[0],
            "commanded channel node 0",
        );
    }
}
