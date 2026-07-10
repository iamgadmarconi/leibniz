//! Invariant-bearing access-domain values.

use crate::{
    analysis::interval::EphemerisInterval,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Derived facts associated with one access pass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccessCharacterization {
    tca_epoch_et: f64,
    tca_range_km: f64,
    max_elevation_rad: Option<f64>,
}

impl AccessCharacterization {
    pub fn new(
        tca_epoch_et: f64,
        tca_range_km: f64,
        max_elevation_rad: Option<f64>,
    ) -> LeibnizResult<Self> {
        if !tca_epoch_et.is_finite() {
            return Err(LeibnizError::validation("access TCA epoch must be finite"));
        }
        if !tca_range_km.is_finite() || tca_range_km < 0.0 {
            return Err(LeibnizError::validation(
                "access TCA range must be finite and nonnegative",
            ));
        }
        if max_elevation_rad.is_some_and(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "access maximum elevation must be finite when present",
            ));
        }
        Ok(Self {
            tca_epoch_et,
            tca_range_km,
            max_elevation_rad,
        })
    }

    pub fn tca_epoch_et(self) -> f64 {
        self.tca_epoch_et
    }

    pub fn tca_range_km(self) -> f64 {
        self.tca_range_km
    }

    pub fn max_elevation_rad(self) -> Option<f64> {
        self.max_elevation_rad
    }

    fn with_max_elevation_rad(mut self, value: Option<f64>) -> LeibnizResult<Self> {
        if value.is_some_and(|elevation| !elevation.is_finite()) {
            return Err(LeibnizError::validation(
                "access maximum elevation must be finite when present",
            ));
        }
        self.max_elevation_rad = value;
        Ok(self)
    }
}

/// One access interval plus optional characterization that is valid inside it.
#[derive(Debug, Clone, PartialEq)]
pub struct AccessPass {
    interval: EphemerisInterval,
    characterization: Option<AccessCharacterization>,
    observer_id: Option<String>,
    target_id: Option<String>,
}

impl AccessPass {
    pub fn new(
        interval: EphemerisInterval,
        characterization: Option<AccessCharacterization>,
    ) -> LeibnizResult<Self> {
        if let Some(characterization) = characterization
            && !interval.contains(characterization.tca_epoch_et())
        {
            return Err(LeibnizError::validation(format!(
                "access TCA {} lies outside interval [{}, {}]",
                characterization.tca_epoch_et(),
                interval.start_epoch_et(),
                interval.end_epoch_et()
            )));
        }
        Ok(Self {
            interval,
            characterization,
            observer_id: None,
            target_id: None,
        })
    }

    pub fn interval_only(interval: EphemerisInterval) -> Self {
        Self {
            interval,
            characterization: None,
            observer_id: None,
            target_id: None,
        }
    }

    pub fn interval(&self) -> EphemerisInterval {
        self.interval
    }

    pub fn start_epoch_et(&self) -> f64 {
        self.interval.start_epoch_et()
    }

    pub fn end_epoch_et(&self) -> f64 {
        self.interval.end_epoch_et()
    }

    pub fn duration_s(&self) -> f64 {
        self.interval.duration_s()
    }

    pub fn characterization(&self) -> Option<AccessCharacterization> {
        self.characterization
    }

    pub fn tca_epoch_et(&self) -> Option<f64> {
        self.characterization.map(|value| value.tca_epoch_et())
    }

    pub fn tca_range_km(&self) -> Option<f64> {
        self.characterization.map(|value| value.tca_range_km())
    }

    pub fn max_elevation_rad(&self) -> Option<f64> {
        self.characterization
            .and_then(|value| value.max_elevation_rad())
    }

    pub fn observer_id(&self) -> Option<&str> {
        self.observer_id.as_deref()
    }

    pub fn target_id(&self) -> Option<&str> {
        self.target_id.as_deref()
    }

    pub fn set_max_elevation_rad(&mut self, value: Option<f64>) -> LeibnizResult<()> {
        let characterization = self.characterization.ok_or_else(|| {
            LeibnizError::validation(
                "cannot attach maximum elevation to an uncharacterized access interval",
            )
        })?;
        self.characterization = Some(characterization.with_max_elevation_rad(value)?);
        Ok(())
    }

    pub fn set_labels(&mut self, observer_id: Option<String>, target_id: Option<String>) {
        self.observer_id = observer_id;
        self.target_id = target_id;
    }

    /// Return an interval-only pass after interval algebra invalidates the
    /// original characterization and labels.
    pub fn without_characterization(&self) -> Self {
        Self::interval_only(self.interval)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::{access::BodySurfacePoint, coverage::station::GroundStationSpec};

    #[test]
    fn surface_point_and_ground_station_reject_every_nonfinite_or_out_of_domain_field() {
        for (label, lat, lon, alt, radius) in [
            ("nan latitude", f64::NAN, 0.0, 0.0, 6378.137),
            ("infinite latitude", f64::INFINITY, 0.0, 0.0, 6378.137),
            ("latitude high", 90.000_001, 0.0, 0.0, 6378.137),
            ("latitude low", -90.000_001, 0.0, 0.0, 6378.137),
            ("nan longitude", 0.0, f64::NAN, 0.0, 6378.137),
            ("longitude high", 0.0, 180.000_001, 0.0, 6378.137),
            ("longitude low", 0.0, -180.000_001, 0.0, 6378.137),
            ("negative altitude", 0.0, 0.0, -1.0, 6378.137),
            ("infinite altitude", 0.0, 0.0, f64::INFINITY, 6378.137),
            ("zero radius", 0.0, 0.0, 0.0, 0.0),
            ("negative radius", 0.0, 0.0, 0.0, -1.0),
            ("nan radius", 0.0, 0.0, 0.0, f64::NAN),
            ("overflowing radius", 0.0, 0.0, f64::MAX, f64::MAX),
        ] {
            assert!(
                BodySurfacePoint::new(lat, lon, alt, "earth", radius).is_err(),
                "surface point accepted {label}"
            );
            assert!(
                GroundStationSpec::new("station", lat, lon, alt, 5.0, "earth", radius).is_err(),
                "ground station accepted {label}"
            );
        }
        for bad_mask in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY, -90.0, 90.0] {
            assert!(
                GroundStationSpec::new("station", 0.0, 0.0, 0.0, bad_mask, "earth", 6378.137,)
                    .is_err(),
                "ground station accepted elevation mask {bad_mask}"
            );
        }
        for bad_id in ["", "  ", "station\n2"] {
            assert!(
                GroundStationSpec::new(bad_id, 0.0, 0.0, 0.0, 5.0, "earth", 6378.137).is_err(),
                "ground station accepted id {bad_id:?}"
            );
        }
    }

    #[test]
    fn characterization_must_lie_inside_its_interval() {
        let interval = EphemerisInterval::new(10.0, 20.0).unwrap();
        let outside = AccessCharacterization::new(21.0, 100.0, None).unwrap();
        assert!(AccessPass::new(interval, Some(outside)).is_err());
    }

    #[test]
    fn duration_is_derived_and_algebra_can_clear_characterization() {
        let interval = EphemerisInterval::new(10.0, 20.0).unwrap();
        let characterization = AccessCharacterization::new(15.0, 100.0, None).unwrap();
        let pass = AccessPass::new(interval, Some(characterization)).unwrap();
        assert_eq!(pass.duration_s(), 10.0);
        assert!(pass.without_characterization().characterization().is_none());
    }
}
