//! Semantic newtype wrappers for physical quantities at API boundaries.
//!
//! These types provide compile-time distinction between different physical
//! quantities that are all represented as `f64` at the domain level.
//! They use `Deref<Target=f64>` for ergonomic access in domain code.

use std::ops::Deref;

use super::errors::{LeibnizError, LeibnizResult};

macro_rules! define_unit {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
        #[repr(transparent)]
        pub struct $name(f64);

        impl $name {
            #[inline]
            pub fn new(value: f64) -> Self { Self(value) }

            #[inline]
            pub fn raw(self) -> f64 { self.0 }
        }

        impl From<f64> for $name {
            #[inline]
            fn from(value: f64) -> Self { Self(value) }
        }

        impl From<$name> for f64 {
            #[inline]
            fn from(value: $name) -> Self { value.0 }
        }

        impl Deref for $name {
            type Target = f64;
            #[inline]
            fn deref(&self) -> &f64 { &self.0 }
        }
    };
}

/// A finite, strictly positive gravitational parameter in km^3/s^2.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct GravitationalParameterKm3S2(f64);

impl GravitationalParameterKm3S2 {
    /// Validates a gravitational parameter before it enters the domain model.
    pub fn new(value: f64) -> LeibnizResult<Self> {
        if !value.is_finite() || value <= 0.0 {
            return Err(LeibnizError::value_error(
                "gravitational parameter must be finite and strictly positive",
            ));
        }
        Ok(Self(value))
    }

    #[inline]
    pub fn raw(self) -> f64 {
        self.0
    }
}

impl TryFrom<f64> for GravitationalParameterKm3S2 {
    type Error = LeibnizError;

    fn try_from(value: f64) -> Result<Self, Self::Error> {
        Self::new(value)
    }
}

impl From<GravitationalParameterKm3S2> for f64 {
    #[inline]
    fn from(value: GravitationalParameterKm3S2) -> Self {
        value.0
    }
}

impl Deref for GravitationalParameterKm3S2 {
    type Target = f64;

    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

/// A finite CR3BP mass ratio in the supported open interval `(0, 1)`.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
#[repr(transparent)]
pub struct Cr3bpMassRatio(f64);

impl Cr3bpMassRatio {
    /// Validates a dimensionless CR3BP mass ratio.
    pub fn new(value: f64) -> LeibnizResult<Self> {
        if !value.is_finite() || value <= 0.0 || value >= 1.0 {
            return Err(LeibnizError::value_error(
                "CR3BP mass ratio must be finite and in the open interval (0, 1)",
            ));
        }
        Ok(Self(value))
    }

    #[inline]
    pub fn raw(self) -> f64 {
        self.0
    }
}

impl TryFrom<f64> for Cr3bpMassRatio {
    type Error = LeibnizError;

    fn try_from(value: f64) -> Result<Self, Self::Error> {
        Self::new(value)
    }
}

impl From<Cr3bpMassRatio> for f64 {
    #[inline]
    fn from(value: Cr3bpMassRatio) -> Self {
        value.0
    }
}

impl Deref for Cr3bpMassRatio {
    type Target = f64;

    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

define_unit! {
    /// Altitude above a body surface in kilometers.
    AltitudeKm
}

define_unit! {
    /// Velocity magnitude in km/s.
    VelocityKmS
}

define_unit! {
    /// Mass in kilograms.
    MassKg
}

define_unit! {
    /// Cross-sectional area in square meters.
    AreaM2
}

define_unit! {
    /// Celestial body radius in kilometers.
    BodyRadiusKm
}

define_unit! {
    /// Angle in degrees (used at config boundaries; domain code converts to radians).
    AngleDeg
}

define_unit! {
    /// Epoch in seconds (typically since J2000).
    EpochS
}

define_unit! {
    /// Time of flight in seconds.
    TimeOfFlightS
}

define_unit! {
    /// Flyby periapsis radius in kilometers.
    PeriapsisRadiusKm
}

#[cfg(test)]
mod tests {
    use super::{Cr3bpMassRatio, GravitationalParameterKm3S2};

    #[test]
    fn gravitational_parameter_accepts_smallest_positive_finite_boundary() {
        let smallest_positive = f64::from_bits(1);
        let value = GravitationalParameterKm3S2::new(smallest_positive)
            .expect("the smallest positive finite value should be valid");

        assert_eq!(value.raw(), smallest_positive);
    }

    #[test]
    fn gravitational_parameter_rejects_zero_and_negative_values() {
        for value in [0.0, -f64::MIN_POSITIVE, -1.0] {
            assert!(GravitationalParameterKm3S2::new(value).is_err());
        }
    }

    #[test]
    fn gravitational_parameter_rejects_nonfinite_values() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(GravitationalParameterKm3S2::new(value).is_err());
        }
    }

    #[test]
    fn gravitational_parameter_round_trip_preserves_bits() {
        let input = 398_600.441_8;
        let value = GravitationalParameterKm3S2::try_from(input)
            .expect("Earth's gravitational parameter should be valid");

        assert_eq!(f64::from(value).to_bits(), input.to_bits());
    }

    #[test]
    fn cr3bp_mass_ratio_accepts_supported_open_interval_boundaries() {
        let largest_below_one = f64::from_bits(1.0_f64.to_bits() - 1);
        for value in [f64::from_bits(1), largest_below_one] {
            assert_eq!(
                Cr3bpMassRatio::new(value)
                    .expect("values inside the open interval should be valid")
                    .raw(),
                value
            );
        }
    }

    #[test]
    fn cr3bp_mass_ratio_rejects_closed_interval_boundaries() {
        for value in [0.0, 1.0, -f64::MIN_POSITIVE, 1.0 + f64::EPSILON] {
            assert!(Cr3bpMassRatio::new(value).is_err());
        }
    }

    #[test]
    fn cr3bp_mass_ratio_rejects_nonfinite_values() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(Cr3bpMassRatio::new(value).is_err());
        }
    }

    #[test]
    fn cr3bp_mass_ratio_round_trip_preserves_bits() {
        let input = 0.012_150_585_6;
        let value = Cr3bpMassRatio::try_from(input).expect("Earth-Moon mass ratio should be valid");

        assert_eq!(f64::from(value).to_bits(), input.to_bits());
    }
}
