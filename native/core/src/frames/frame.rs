//! Frame type system: Origin + Axes separation.
//!
//! A [`Frame`] represents a reference frame as a composition of translational
//! origin ([`FrameOrigin`]) and rotational orientation ([`FrameAxes`]),
//! following the consensus pattern from GMAT (`CoordinateSystem = Origin + Axes`),
//! ANISE (`Frame { ephemeris_id, orientation_id }`), and SPICE (body IDs vs frame IDs).

use std::fmt;

use crate::dynamics::context::{StateFrame, UnitSystem};

// ---------------------------------------------------------------------------
// FrameOrigin — translational center
// ---------------------------------------------------------------------------

/// What positions are measured relative to.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum FrameOrigin {
    CentralBody(String),
    SystemBarycenter { primary: String, secondary: String },
    Sun,
}

impl FrameOrigin {
    /// Returns the primary body name, if one exists.
    ///
    /// - `CentralBody("earth")` -> `Some("earth")`
    /// - `SystemBarycenter { primary: "earth", .. }` -> `Some("earth")`
    /// - `Sun` -> `None`
    pub fn body_name(&self) -> Option<&str> {
        match self {
            Self::CentralBody(name) => Some(name),
            Self::SystemBarycenter { primary, .. } => Some(primary),
            Self::Sun => None,
        }
    }
}

impl FrameOrigin {
    /// SPICE target name for use with `spkezr`.
    ///
    /// Returns the uppercase body name. For `SystemBarycenter`, returns the
    /// primary body (the barycenter must be computed separately).
    pub fn spice_target(&self) -> Option<String> {
        match self {
            Self::CentralBody(name) => Some(name.to_uppercase()),
            Self::Sun => Some("SUN".to_string()),
            Self::SystemBarycenter { .. } => None,
        }
    }
}

impl fmt::Display for FrameOrigin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CentralBody(name) => write!(f, "{name}"),
            Self::SystemBarycenter { primary, secondary } => {
                write!(f, "{primary}-{secondary}")
            }
            Self::Sun => write!(f, "sun"),
        }
    }
}

// ---------------------------------------------------------------------------
// FrameAxes — rotational orientation
// ---------------------------------------------------------------------------

/// What orientation the axes have.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum FrameAxes {
    /// Non-rotating axes (e.g. J2000, ECLIPJ2000, ICRF).
    Inertial(InertialAxes),
    /// Axes rotating with a named body (e.g. IAU_EARTH, ITRF93).
    BodyFixed(String),
    /// Local orbital frame defined by spacecraft state relative to a body.
    LocalOrbital(LocalOrbitalType),
    /// CR3BP synodic rotating frame defined by primary-secondary line.
    Synodic { primary: String, secondary: String },
    /// Unknown or unspecified axes (for arbitrary dynamics models).
    Unknown,
}

impl fmt::Display for FrameAxes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Inertial(axes) => write!(f, "{axes}"),
            Self::BodyFixed(body) => write!(f, "body_fixed({body})"),
            Self::LocalOrbital(lot) => write!(f, "{lot}"),
            Self::Synodic { primary, secondary } => {
                write!(f, "synodic({primary}-{secondary})")
            }
            Self::Unknown => write!(f, "unknown"),
        }
    }
}

/// Standard inertial axis systems.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum InertialAxes {
    /// J2000 mean equator and equinox.
    J2000,
    /// Ecliptic plane at J2000 epoch.
    EclipJ2000,
    /// International Celestial Reference Frame (practically ≈ J2000).
    Icrf,
}

impl InertialAxes {
    /// SPICE frame name string for use with `sxform`/`pxform`.
    pub fn spice_name(self) -> &'static str {
        match self {
            Self::J2000 | Self::Icrf => "J2000",
            Self::EclipJ2000 => "ECLIPJ2000",
        }
    }
}

impl fmt::Display for InertialAxes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::J2000 => write!(f, "j2000"),
            Self::EclipJ2000 => write!(f, "eclipj2000"),
            Self::Icrf => write!(f, "icrf"),
        }
    }
}

/// Types of local orbital frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LocalOrbitalType {
    /// Radial, Along-track (S), Cross-track (W).
    Lvlh,
    /// Velocity, Normal, Binormal.
    Vnb,
    /// Radial, Transverse, Normal.
    Rtn,
    /// QSW (equivalent to RSW/LVLH in some conventions).
    Qsw,
    /// Tangent (velocity), Normal, W.
    Tnw,
}

impl fmt::Display for LocalOrbitalType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Lvlh => write!(f, "lvlh"),
            Self::Vnb => write!(f, "vnb"),
            Self::Rtn => write!(f, "rtn"),
            Self::Qsw => write!(f, "qsw"),
            Self::Tnw => write!(f, "tnw"),
        }
    }
}

// ---------------------------------------------------------------------------
// Frame — the composed type
// ---------------------------------------------------------------------------

/// A reference frame: where (origin) + which way (axes).
///
/// Follows the GMAT/ANISE/SPICE consensus pattern of separating translational
/// origin from rotational orientation. New frame combinations are created by
/// pairing any [`FrameOrigin`] with any [`FrameAxes`] — no new code paths needed.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub origin: FrameOrigin,
    pub axes: FrameAxes,
}

impl Frame {
    pub fn new(origin: FrameOrigin, axes: FrameAxes) -> Self {
        Self { origin, axes }
    }

    // -- Convenience constructors ------------------------------------------

    /// Body-centered J2000 inertial frame.
    pub fn body_j2000(body: impl Into<String>) -> Self {
        Self {
            origin: FrameOrigin::CentralBody(body.into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        }
    }

    /// Sun-centered ecliptic J2000 frame.
    pub fn sun_eclipj2000() -> Self {
        Self {
            origin: FrameOrigin::Sun,
            axes: FrameAxes::Inertial(InertialAxes::EclipJ2000),
        }
    }

    /// CR3BP synodic rotating frame centered on system barycenter.
    pub fn cr3bp_synodic(
        primary: impl Into<String>,
        secondary: impl Into<String>,
    ) -> Self {
        let p = primary.into();
        let s = secondary.into();
        Self {
            origin: FrameOrigin::SystemBarycenter {
                primary: p.clone(),
                secondary: s.clone(),
            },
            axes: FrameAxes::Synodic {
                primary: p,
                secondary: s,
            },
        }
    }

    /// Body-centered with body-fixed rotating axes.
    pub fn body_fixed(body: impl Into<String>) -> Self {
        let b = body.into();
        Self {
            origin: FrameOrigin::CentralBody(b.clone()),
            axes: FrameAxes::BodyFixed(b),
        }
    }

    // -- Parsing -----------------------------------------------------------

    /// Parse a frame from a type string, reference body, and optional params.
    ///
    /// This is the public entry point for constructing frames from user input.
    /// Internally delegates to [`FrameSpec::parse`] for validation.
    pub fn parse(
        frame_type: &str,
        reference_body: &str,
        frame_params: &std::collections::HashMap<String, crate::frames::FrameParamValue>,
    ) -> crate::errors::LeibnizResult<Self> {
        let spec = crate::frames::FrameSpec::parse(frame_type, reference_body, frame_params)?;
        Ok(spec.to_frame())
    }

    // -- Legacy conversion -------------------------------------------------

    /// Convert from the legacy `TrajectoryFrame` representation.
    ///
    /// Maps `StateFrame::InertialCartesian` → `Inertial(J2000)`,
    /// `Cr3bpRotating` → `Synodic` (bodies from origin), `Unknown` → `Unknown`.
    pub fn from_legacy(tf: &crate::trajectory::TrajectoryFrame) -> Self {
        let axes = match tf.state_frame {
            StateFrame::InertialCartesian => FrameAxes::Inertial(InertialAxes::J2000),
            StateFrame::Cr3bpRotating => match &tf.origin {
                FrameOrigin::SystemBarycenter { primary, secondary } => FrameAxes::Synodic {
                    primary: primary.clone(),
                    secondary: secondary.clone(),
                },
                _ => FrameAxes::Synodic {
                    primary: "unknown".into(),
                    secondary: "unknown".into(),
                },
            },
            StateFrame::Unknown => FrameAxes::Unknown,
        };
        Self {
            origin: tf.origin.clone(),
            axes,
        }
    }

    /// Convert back to the legacy `TrajectoryFrame` representation.
    pub fn to_legacy(&self, units: UnitSystem) -> crate::trajectory::TrajectoryFrame {
        let state_frame = match &self.axes {
            FrameAxes::Inertial(_) => StateFrame::InertialCartesian,
            FrameAxes::Synodic { .. } => StateFrame::Cr3bpRotating,
            _ => StateFrame::Unknown,
        };
        crate::trajectory::TrajectoryFrame {
            state_frame,
            units,
            origin: self.origin.clone(),
        }
    }

    /// Format as the legacy string representation: `"axes_tag/units_tag/origin"`.
    pub fn display_legacy(&self, units: UnitSystem) -> String {
        self.to_legacy(units).to_string()
    }

    // -- Queries -----------------------------------------------------------

    /// Whether the axes are inertial (non-rotating).
    pub fn is_inertial(&self) -> bool {
        matches!(self.axes, FrameAxes::Inertial(_))
    }

    /// Whether this is a CR3BP synodic rotating frame.
    pub fn is_synodic(&self) -> bool {
        matches!(self.axes, FrameAxes::Synodic { .. })
    }

    /// Whether this is a local orbital frame (state-dependent axes).
    pub fn is_local_orbital(&self) -> bool {
        matches!(self.axes, FrameAxes::LocalOrbital(_))
    }
}

impl fmt::Display for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}@{}", self.axes, self.origin)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::context::{StateFrame, UnitSystem};
    use crate::trajectory::TrajectoryFrame;

    #[test]
    fn frame_display_shows_axes_at_origin() {
        let f = Frame::body_j2000("earth");
        assert_eq!(f.to_string(), "j2000@earth");

        let f = Frame::cr3bp_synodic("earth", "moon");
        assert_eq!(f.to_string(), "synodic(earth-moon)@earth-moon");

        let f = Frame::sun_eclipj2000();
        assert_eq!(f.to_string(), "eclipj2000@sun");

        let f = Frame::body_fixed("earth");
        assert_eq!(f.to_string(), "body_fixed(earth)@earth");
    }

    #[test]
    fn inertial_axes_display() {
        assert_eq!(InertialAxes::J2000.to_string(), "j2000");
        assert_eq!(InertialAxes::EclipJ2000.to_string(), "eclipj2000");
        assert_eq!(InertialAxes::Icrf.to_string(), "icrf");
    }

    #[test]
    fn local_orbital_type_display() {
        assert_eq!(LocalOrbitalType::Lvlh.to_string(), "lvlh");
        assert_eq!(LocalOrbitalType::Vnb.to_string(), "vnb");
        assert_eq!(LocalOrbitalType::Rtn.to_string(), "rtn");
        assert_eq!(LocalOrbitalType::Qsw.to_string(), "qsw");
        assert_eq!(LocalOrbitalType::Tnw.to_string(), "tnw");
    }

    #[test]
    fn frame_origin_display() {
        assert_eq!(FrameOrigin::CentralBody("earth".into()).to_string(), "earth");
        assert_eq!(
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into()
            }
            .to_string(),
            "earth-moon"
        );
        assert_eq!(FrameOrigin::Sun.to_string(), "sun");
    }

    #[test]
    fn body_name_returns_correct_value() {
        assert_eq!(
            FrameOrigin::CentralBody("earth".into()).body_name(),
            Some("earth")
        );
        assert_eq!(
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into()
            }
            .body_name(),
            Some("earth")
        );
        assert_eq!(FrameOrigin::Sun.body_name(), None);
    }

    #[test]
    fn from_legacy_inertial_cartesian() {
        let tf = TrajectoryFrame {
            state_frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            origin: FrameOrigin::CentralBody("earth".into()),
        };
        let frame = Frame::from_legacy(&tf);
        assert_eq!(frame.origin, FrameOrigin::CentralBody("earth".into()));
        assert_eq!(frame.axes, FrameAxes::Inertial(InertialAxes::J2000));
    }

    #[test]
    fn from_legacy_cr3bp_rotating() {
        let tf = TrajectoryFrame {
            state_frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            origin: FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            },
        };
        let frame = Frame::from_legacy(&tf);
        assert_eq!(
            frame.origin,
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into()
            }
        );
        assert_eq!(
            frame.axes,
            FrameAxes::Synodic {
                primary: "earth".into(),
                secondary: "moon".into()
            }
        );
    }

    #[test]
    fn from_legacy_unknown() {
        let tf = TrajectoryFrame {
            state_frame: StateFrame::Unknown,
            units: UnitSystem::Unknown,
            origin: FrameOrigin::Sun,
        };
        let frame = Frame::from_legacy(&tf);
        assert_eq!(frame.axes, FrameAxes::Unknown);
        assert_eq!(frame.origin, FrameOrigin::Sun);
    }

    #[test]
    fn to_legacy_round_trips_inertial() {
        let tf = TrajectoryFrame {
            state_frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            origin: FrameOrigin::CentralBody("earth".into()),
        };
        let frame = Frame::from_legacy(&tf);
        let round_tripped = frame.to_legacy(UnitSystem::DimensionalKm);
        assert_eq!(round_tripped, tf);
    }

    #[test]
    fn to_legacy_round_trips_cr3bp() {
        let tf = TrajectoryFrame {
            state_frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            origin: FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            },
        };
        let frame = Frame::from_legacy(&tf);
        let round_tripped = frame.to_legacy(UnitSystem::Nondimensional);
        assert_eq!(round_tripped, tf);
    }

    #[test]
    fn to_legacy_round_trips_unknown() {
        let tf = TrajectoryFrame {
            state_frame: StateFrame::Unknown,
            units: UnitSystem::Unknown,
            origin: FrameOrigin::Sun,
        };
        let frame = Frame::from_legacy(&tf);
        let round_tripped = frame.to_legacy(UnitSystem::Unknown);
        assert_eq!(round_tripped, tf);
    }

    #[test]
    fn display_legacy_matches_old_format() {
        // Inertial cartesian
        let frame = Frame::body_j2000("earth");
        assert_eq!(
            frame.display_legacy(UnitSystem::DimensionalKm),
            "inertial_cartesian/dimensional_km/earth"
        );

        // CR3BP rotating
        let frame = Frame::cr3bp_synodic("earth", "moon");
        assert_eq!(
            frame.display_legacy(UnitSystem::Nondimensional),
            "cr3bp_rotating/nondimensional/earth-moon"
        );

        // Unknown
        let frame = Frame::new(FrameOrigin::Sun, FrameAxes::Unknown);
        assert_eq!(
            frame.display_legacy(UnitSystem::Unknown),
            "unknown/unknown/sun"
        );
    }

    #[test]
    fn convenience_constructors() {
        let f = Frame::body_j2000("mars");
        assert_eq!(f.origin, FrameOrigin::CentralBody("mars".into()));
        assert!(f.is_inertial());
        assert!(!f.is_synodic());

        let f = Frame::cr3bp_synodic("sun", "jupiter");
        assert!(f.is_synodic());
        assert!(!f.is_inertial());

        let f = Frame::body_fixed("earth");
        assert!(!f.is_inertial());
        assert!(!f.is_synodic());

        let f = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
        );
        assert!(f.is_local_orbital());
    }
}
