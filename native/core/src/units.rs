//! Semantic newtype wrappers for physical quantities at API boundaries.
//!
//! These types provide compile-time distinction between different physical
//! quantities that are all represented as `f64` at the domain level.
//! They use `Deref<Target=f64>` for ergonomic access in domain code.

use std::ops::Deref;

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

define_unit! {
    /// Gravitational parameter in km^3/s^2 (or dimensionless mass ratio for CR3BP).
    GravParam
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
