//! Per-body ephemeris sources.
//!
//! Every [`CelestialBody`](super::CelestialBody) carries an
//! [`EphemerisSource`] describing how its state is computed:
//!
//! - [`EphemerisSource::Spice`] — the default; states come from loaded SPICE
//!   kernels via the body's NAIF ID. All catalog bodies use this.
//! - [`EphemerisSource::Keplerian`] — analytic two-body propagation of a mean
//!   Keplerian element set about a center body (SBDB/MPC-style small-body
//!   elements, heliocentric ECLIPJ2000 by convention). No kernel required.
//! - [`EphemerisSource::Tle`] — SGP4 propagation of a two-line element set,
//!   Earth-anchored, rotated TEME → J2000.
//!
//! Element-based bodies compose with SPICE through their *anchor*: the state
//! of a Keplerian body relative to any observer is its element-propagated
//! state relative to its center plus the SPICE state of that center relative
//! to the observer. See `CelestialBody::states_at`.

use std::sync::Arc;

use super::BodyRegistryKey;
use crate::{
    dynamics::transfers::kepler::{MeanOrbitalElements, propagate_mean_orbital_elements},
    environment::{frames::teme::teme_state_to_j2000, spice::SpiceBackend},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// TT − UTC (seconds) since 2017-01-01: 32.184 s (TT−TAI) + 37 leap seconds.
///
/// Used to convert a TLE epoch to ephemeris time when no SPICE leap-second
/// kernel is available. Exact for epochs ≥ 2017; for older TLEs the error is
/// a few seconds (≈ tens of km along-track), so prefer passing a SPICE
/// backend to [`TleSource::from_lines`].
const TT_MINUS_UTC_POST_2017_S: f64 = 69.184;

/// How a body's translational state is obtained.
#[derive(Debug, Clone, Default)]
pub enum EphemerisSource {
    /// Query SPICE kernels by NAIF ID (default for all catalog bodies).
    #[default]
    Spice,
    /// Analytic propagation of mean Keplerian elements about a center body.
    Keplerian(Arc<KeplerianElementsSource>),
    /// SGP4 propagation of a two-line element set (Earth-anchored).
    Tle(Arc<TleSource>),
}

impl EphemerisSource {
    /// `true` when states come straight from SPICE kernels.
    pub fn is_spice(&self) -> bool {
        matches!(self, EphemerisSource::Spice)
    }
}

/// Mean Keplerian element set about a center body.
///
/// Elements follow the SBDB/MPC small-body convention: expressed in the
/// ecliptic J2000 frame (`ECLIPJ2000`) about `center_key` (usually `"sun"`).
/// Angles are radians, semi-major axis is km.
#[derive(Debug, Clone)]
pub struct KeplerianElementsSource {
    /// Mean elements at `epoch_et_s` (km, radians).
    elements: MeanOrbitalElements,
    /// Epoch of the elements (TDB seconds past J2000).
    epoch_et_s: f64,
    /// Registry key of the center body the elements are about. Must resolve
    /// to a SPICE-backed body (chained element-based centers are rejected).
    center_key: BodyRegistryKey,
}

impl KeplerianElementsSource {
    /// Frame the propagated state is expressed in.
    ///
    /// Frame-audit note: ECLIPJ2000 is correct — SBDB/MPC small-body elements
    /// are published in ecliptic J2000, and `element_offsets_and_anchor`
    /// rotates the propagated state into whatever frame the caller requests.
    pub const NATIVE_FRAME: &'static str = "ECLIPJ2000";

    /// Construct a validated element ephemeris source.
    pub fn new(
        elements: MeanOrbitalElements,
        epoch_et_s: f64,
        center_key: BodyRegistryKey,
    ) -> LeibnizResult<Self> {
        if !epoch_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "Keplerian element epoch must be finite, got {epoch_et_s}"
            )));
        }
        Ok(Self {
            elements,
            epoch_et_s,
            center_key,
        })
    }

    pub const fn elements(&self) -> MeanOrbitalElements {
        self.elements
    }

    pub const fn epoch_et_s(&self) -> f64 {
        self.epoch_et_s
    }

    pub fn center_key(&self) -> &BodyRegistryKey {
        &self.center_key
    }

    /// State `[x, y, z, vx, vy, vz]` (km, km/s) relative to the center body
    /// in [`Self::NATIVE_FRAME`] at `et`.
    pub fn state_at(&self, et: f64, center_mu_km3_s2: f64) -> LeibnizResult<[f64; 6]> {
        if !et.is_finite() {
            return Err(LeibnizError::validation(format!(
                "Keplerian ephemeris query time must be finite, got {et}"
            )));
        }
        if !center_mu_km3_s2.is_finite() || center_mu_km3_s2 <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "Keplerian ephemeris center '{}' requires finite positive mu, got {center_mu_km3_s2}",
                self.center_key
            )));
        }
        let (r, v) =
            propagate_mean_orbital_elements(self.elements, et - self.epoch_et_s, center_mu_km3_s2)?;
        Ok([r[0], r[1], r[2], v[0], v[1], v[2]])
    }
}

/// SGP4-propagated two-line element set.
///
/// The propagated state is Earth-relative in the TEME frame; [`Self::state_at`]
/// rotates it to J2000 so downstream frame handling can go through SPICE.
#[derive(Clone)]
pub struct TleSource {
    line1: String,
    line2: String,
    constants: sgp4::Constants,
    /// TLE epoch as TDB seconds past J2000.
    epoch_et_s: f64,
}

impl std::fmt::Debug for TleSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TleSource")
            .field("line1", &self.line1)
            .field("line2", &self.line2)
            .field("epoch_et_s", &self.epoch_et_s)
            .finish()
    }
}

impl TleSource {
    /// Frame the propagated state is expressed in after the TEME rotation.
    pub const NATIVE_FRAME: &'static str = "J2000";
    /// Registry key of the anchor body for TLE states.
    pub fn center_key() -> BodyRegistryKey {
        BodyRegistryKey::new("earth").expect("the built-in TLE center key is valid")
    }

    /// Parse a TLE and prepare the SGP4 propagator.
    ///
    /// When `spice` is provided (with a leap-second kernel loaded), the TLE
    /// epoch is converted UTC → ET exactly; otherwise a fixed post-2017
    /// TT−UTC offset is used (see [`TT_MINUS_UTC_POST_2017_S`]).
    pub fn from_lines(
        line1: &str,
        line2: &str,
        spice: Option<&dyn SpiceBackend>,
    ) -> LeibnizResult<Self> {
        let elements = sgp4::Elements::from_tle(None, line1.as_bytes(), line2.as_bytes())
            .map_err(|e| LeibnizError::validation(format!("invalid TLE: {e}")))?;
        let constants = sgp4::Constants::from_elements(&elements)
            .map_err(|e| LeibnizError::validation(format!("unsupported TLE elements: {e}")))?;

        let utc = elements.datetime;
        let epoch_utc = utc.format("%Y-%m-%dT%H:%M:%S%.6f").to_string();
        let epoch_et_s = match spice {
            Some(backend) => backend.utc2et(&epoch_utc)?,
            None => {
                let j2000 =
                    chrono::NaiveDate::from_ymd_opt(2000, 1, 1).expect("static date is valid");
                let j2000_noon = j2000.and_hms_opt(12, 0, 0).expect("static time is valid");
                let utc_past_j2000 = (utc - j2000_noon).num_nanoseconds().map_or_else(
                    || (utc - j2000_noon).num_seconds() as f64,
                    |ns| ns as f64 * 1e-9,
                );
                utc_past_j2000 + TT_MINUS_UTC_POST_2017_S
            }
        };

        Ok(Self {
            line1: line1.to_string(),
            line2: line2.to_string(),
            constants,
            epoch_et_s,
        })
    }

    /// The raw TLE lines this source was built from.
    pub fn lines(&self) -> (&str, &str) {
        (&self.line1, &self.line2)
    }

    /// TLE epoch (TDB seconds past J2000).
    pub fn epoch_et_s(&self) -> f64 {
        self.epoch_et_s
    }

    /// State `[x, y, z, vx, vy, vz]` (km, km/s) relative to Earth in
    /// [`Self::NATIVE_FRAME`] (J2000) at `et`.
    pub fn state_at(&self, et: f64) -> LeibnizResult<[f64; 6]> {
        let minutes = (et - self.epoch_et_s) / 60.0;
        let prediction = self
            .constants
            .propagate(sgp4::MinutesSinceEpoch(minutes))
            .map_err(|e| LeibnizError::runtime(format!("SGP4 propagation failed: {e}")))?;
        let teme = [
            prediction.position[0],
            prediction.position[1],
            prediction.position[2],
            prediction.velocity[0],
            prediction.velocity[1],
            prediction.velocity[2],
        ];
        Ok(teme_state_to_j2000(et, &teme))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FailingTimeSpice;

    impl SpiceBackend for FailingTimeSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            Err(LeibnizError::runtime("unused frame lookup"))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Err(LeibnizError::runtime("unused frame transform"))
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Err(LeibnizError::runtime("unused state transform"))
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime("unused ephemeris lookup"))
        }

        fn utc2et(&self, _utcstr: &str) -> LeibnizResult<f64> {
            Err(LeibnizError::runtime("forced utc2et failure"))
        }
    }

    // ISS (ZARYA)-style TLE, epoch day 61.549 of 2024 (2024-03-01).
    const ISS_L1: &str = "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998";
    const ISS_L2: &str = "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574";

    #[test]
    fn tle_parses_and_epoch_is_plausible() {
        let src = TleSource::from_lines(ISS_L1, ISS_L2, None).unwrap();
        // Day 61.549 of 2024 → ~2024-03-01T13:10 UTC → ET ≈ 7.626e8 s.
        assert!(
            (src.epoch_et_s() - 7.626e8).abs() < 2.0 * 86400.0,
            "epoch_et_s = {}",
            src.epoch_et_s()
        );
    }

    #[test]
    fn tle_state_is_leo_like() {
        let src = TleSource::from_lines(ISS_L1, ISS_L2, None).unwrap();
        let s = src.state_at(src.epoch_et_s() + 3600.0).unwrap();
        let r = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
        let v = (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]).sqrt();
        assert!((6650.0..6850.0).contains(&r), "|r| = {r} km");
        assert!((7.5..7.8).contains(&v), "|v| = {v} km/s");
    }

    #[test]
    fn invalid_tle_is_a_validation_error() {
        let err = TleSource::from_lines("garbage", "lines", None).unwrap_err();
        assert!(matches!(err, LeibnizError::Validation(_)));
    }

    #[test]
    fn supplied_spice_time_conversion_failure_is_not_approximated() {
        let error = TleSource::from_lines(ISS_L1, ISS_L2, Some(&FailingTimeSpice))
            .expect_err("a supplied backend's UTC conversion failure must propagate");
        assert!(error.to_string().contains("forced utc2et failure"));
    }

    #[test]
    fn keplerian_state_matches_direct_propagation() {
        let elements = MeanOrbitalElements::new(2.2e8, 0.2, 0.1, 0.3, 0.4, 0.5).unwrap();
        let src =
            KeplerianElementsSource::new(elements, 1000.0, BodyRegistryKey::new("sun").unwrap())
                .unwrap();
        const MU_SUN: f64 = 132_712_440_041.94;
        let got = src.state_at(1000.0 + 86_400.0, MU_SUN).unwrap();
        let (r, v) = propagate_mean_orbital_elements(elements, 86_400.0, MU_SUN).unwrap();
        for i in 0..3 {
            assert!((got[i] - r[i]).abs() < 1e-9);
            assert!((got[i + 3] - v[i]).abs() < 1e-12);
        }
    }

    #[test]
    fn keplerian_rejects_non_positive_center_mu() {
        let src = KeplerianElementsSource::new(
            MeanOrbitalElements::new(2.2e8, 0.2, 0.1, 0.3, 0.4, 0.5).unwrap(),
            0.0,
            BodyRegistryKey::new("sun").unwrap(),
        )
        .unwrap();
        assert!(src.state_at(0.0, 0.0).is_err());
    }

    #[test]
    fn keplerian_source_rejects_non_finite_epoch_and_query_time() {
        let elements = MeanOrbitalElements::new(2.2e8, 0.2, 0.1, 0.3, 0.4, 0.5).unwrap();
        let center = BodyRegistryKey::new("sun").unwrap();
        let error = KeplerianElementsSource::new(elements, f64::NAN, center.clone())
            .expect_err("non-finite source epochs must fail at construction");
        assert!(error.to_string().contains("epoch"));

        let source = KeplerianElementsSource::new(elements, 0.0, center).unwrap();
        let error = source
            .state_at(f64::INFINITY, 132_712_440_041.94)
            .expect_err("non-finite query epochs must fail");
        assert!(error.to_string().contains("query time"));
    }

    #[test]
    fn keplerian_source_propagates_anomaly_and_output_failures() {
        let source = KeplerianElementsSource::new(
            MeanOrbitalElements::new(-1.0, f64::MAX, 0.0, 0.0, 0.0, 0.0).unwrap(),
            0.0,
            BodyRegistryKey::new("sun").unwrap(),
        )
        .unwrap();

        let error = source
            .state_at(0.0, 1.0)
            .expect_err("non-finite propagated states must not become body ephemerides");
        assert!(error.to_string().contains("non-finite state component"));
    }
}
