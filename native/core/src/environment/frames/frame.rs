//! Frame type system: Origin + Axes separation.
//!
//! A [`Frame`] represents a reference frame as a composition of translational
//! origin ([`FrameOrigin`]) and rotational orientation ([`FrameAxes`]),
//! following the consensus pattern from GMAT (`CoordinateSystem = Origin + Axes`),
//! ANISE (`Frame { ephemeris_id, orientation_id }`), and SPICE (body IDs vs frame IDs).

use std::fmt;

use crate::environment::bodies::{BodyRegistryKey, IntoBodyRegistryKey};

// ---------------------------------------------------------------------------
// FrameOrigin — translational center
// ---------------------------------------------------------------------------

/// What positions are measured relative to.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum FrameOrigin {
    CentralBody(BodyRegistryKey),
    SystemBarycenter {
        primary: BodyRegistryKey,
        secondary: BodyRegistryKey,
    },
    Opaque(String),
    Sun,
}

impl FrameOrigin {
    /// Returns the primary body name, if one exists.
    ///
    /// - `CentralBody("earth")` -> `Some("earth")`
    /// - `SystemBarycenter { primary: "earth", .. }` -> `Some("earth")`
    /// - `Sun` -> `None`
    pub fn body_key(&self) -> Option<&BodyRegistryKey> {
        match self {
            Self::CentralBody(name) => Some(name),
            Self::SystemBarycenter { primary, .. } => Some(primary),
            Self::Opaque(_) => None,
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
            Self::CentralBody(name) => Some(name.as_str().to_ascii_uppercase()),
            Self::Sun => Some("SUN".to_string()),
            Self::SystemBarycenter { .. } | Self::Opaque(_) => None,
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
            Self::Opaque(label) => write!(f, "{label}"),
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
    BodyFixed(BodyRegistryKey),
    /// Local orbital frame defined by spacecraft state relative to a body.
    LocalOrbital(LocalOrbitalType),
    /// CR3BP synodic rotating frame defined by primary-secondary line.
    Synodic {
        primary: BodyRegistryKey,
        secondary: BodyRegistryKey,
    },
    /// Unknown or unspecified axes (for arbitrary dynamics models).
    Unknown,
}

impl FrameAxes {
    /// Whether these axes vary with time (and thus produce non-zero rotation rates).
    ///
    /// Time-dependent axes (body-fixed, local orbital, synodic) benefit from
    /// finite-difference rotation rate enrichment in batch transforms.
    pub fn is_time_dependent(&self) -> bool {
        match self {
            Self::Inertial(_) => false,
            Self::BodyFixed(_) | Self::LocalOrbital(_) | Self::Synodic { .. } => true,
            Self::Unknown => false,
        }
    }

    /// Parse a SPICE frame name string into a `FrameAxes`.
    ///
    /// Recognised names (case-insensitive):
    /// - `"J2000"` / `"ICRF"` → `Inertial(J2000)` / `Inertial(Icrf)`
    /// - `"ECLIPJ2000"` → `Inertial(EclipJ2000)`
    /// - `"IAU_<BODY>"` → `BodyFixed("<BODY>")`
    pub fn from_spice_name(name: &str) -> crate::runtime::errors::LeibnizResult<Self> {
        let upper = name.to_uppercase();
        match upper.as_str() {
            "J2000" => Ok(Self::Inertial(InertialAxes::J2000)),
            "ICRF" => Ok(Self::Inertial(InertialAxes::Icrf)),
            "ECLIPJ2000" => Ok(Self::Inertial(InertialAxes::EclipJ2000)),
            _ if upper.starts_with("IAU_") => {
                Ok(Self::BodyFixed(BodyRegistryKey::new(&upper[4..])?))
            }
            _ => Err(crate::runtime::errors::LeibnizError::ValueError(format!(
                "unrecognised SPICE frame name '{name}'"
            ))),
        }
    }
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
    pub fn body_j2000(body: impl IntoBodyRegistryKey) -> Self {
        Self {
            origin: FrameOrigin::CentralBody(body.into_body_registry_key()),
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

    /// Body-centered ecliptic J2000 inertial frame.
    pub fn body_eclipj2000(body: impl IntoBodyRegistryKey) -> Self {
        Self {
            origin: FrameOrigin::CentralBody(body.into_body_registry_key()),
            axes: FrameAxes::Inertial(InertialAxes::EclipJ2000),
        }
    }

    /// CR3BP synodic rotating frame centered on system barycenter.
    pub fn cr3bp_synodic(
        primary: impl IntoBodyRegistryKey,
        secondary: impl IntoBodyRegistryKey,
    ) -> Self {
        let p = primary.into_body_registry_key();
        let s = secondary.into_body_registry_key();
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
    pub fn body_fixed(body: impl IntoBodyRegistryKey) -> Self {
        let b = body.into_body_registry_key();
        Self {
            origin: FrameOrigin::CentralBody(b.clone()),
            axes: FrameAxes::BodyFixed(b),
        }
    }

    /// Sun-centered J2000 inertial frame.
    pub fn sun_j2000() -> Self {
        Self {
            origin: FrameOrigin::Sun,
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        }
    }

    /// Body-centered orbital rotating frame (body-Sun synodic).
    pub fn body_orbital_rotating(body: impl IntoBodyRegistryKey) -> Self {
        let b = body.into_body_registry_key();
        Self {
            origin: FrameOrigin::CentralBody(b.clone()),
            axes: FrameAxes::Synodic {
                primary: b,
                secondary: BodyRegistryKey::from_static("sun"),
            },
        }
    }

    /// Body-centered LVLH (Local Vertical Local Horizontal) frame.
    pub fn lvlh(body: impl IntoBodyRegistryKey) -> Self {
        Self {
            origin: FrameOrigin::CentralBody(body.into_body_registry_key()),
            axes: FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
        }
    }

    /// Body-centered VNB (Velocity-Normal-Binormal) frame.
    pub fn vnb(body: impl IntoBodyRegistryKey) -> Self {
        Self {
            origin: FrameOrigin::CentralBody(body.into_body_registry_key()),
            axes: FrameAxes::LocalOrbital(LocalOrbitalType::Vnb),
        }
    }

    /// Body-centered RTN (Radial-Transverse-Normal) frame.
    pub fn rtn(body: impl IntoBodyRegistryKey) -> Self {
        Self {
            origin: FrameOrigin::CentralBody(body.into_body_registry_key()),
            axes: FrameAxes::LocalOrbital(LocalOrbitalType::Rtn),
        }
    }

    // -- Body name extraction -----------------------------------------------

    /// Returns the deduplicated set of celestial body keys this frame needs
    /// for ephemeris resolution (from both origin and axes).
    pub fn required_body_keys(&self) -> Vec<BodyRegistryKey> {
        let mut names = Vec::with_capacity(4);
        match &self.origin {
            FrameOrigin::CentralBody(name) => names.push(name.clone()),
            FrameOrigin::SystemBarycenter { primary, secondary } => {
                names.push(primary.clone());
                names.push(secondary.clone());
            }
            FrameOrigin::Opaque(_) => {}
            FrameOrigin::Sun => names.push(BodyRegistryKey::from_static("sun")),
        }
        match &self.axes {
            FrameAxes::BodyFixed(name) => {
                if !names.iter().any(|n| n == name) {
                    names.push(name.clone());
                }
            }
            FrameAxes::Synodic { primary, secondary } => {
                if !names.iter().any(|n| n == primary) {
                    names.push(primary.clone());
                }
                if !names.iter().any(|n| n == secondary) {
                    names.push(secondary.clone());
                }
            }
            FrameAxes::Inertial(_) | FrameAxes::LocalOrbital(_) | FrameAxes::Unknown => {}
        }
        names
    }

    // -- Parsing -----------------------------------------------------------

    /// All supported frame type strings.
    pub fn supported_frame_types() -> &'static [&'static str] {
        &[
            "sun_inertial",
            "body_inertial",
            "body_orbital_rotating",
            "body_fixed_rotating",
            "cr3bp_rotating",
            "lvlh",
            "vnb",
            "rtn",
        ]
    }

    /// Parse a frame from a type string, reference body, and optional params.
    ///
    /// This is the public entry point for constructing frames from user input.
    pub fn parse(
        frame_type: &str,
        reference_body: &str,
        frame_params: &std::collections::HashMap<
            String,
            crate::environment::frames::FrameParamValue,
        >,
    ) -> crate::runtime::errors::LeibnizResult<Self> {
        use crate::{
            environment::frames::{
                FrameParamValue,
                spec::{normalize_body_name, normalize_frame_type},
            },
            runtime::errors::{LeibnizError, LeibnizResult},
        };

        fn expect_no_params(
            frame_params: &std::collections::HashMap<String, FrameParamValue>,
        ) -> LeibnizResult<()> {
            if frame_params.is_empty() {
                return Ok(());
            }
            let mut keys = frame_params.keys().collect::<Vec<_>>();
            keys.sort();
            let keys_str = keys
                .iter()
                .map(|k| k.as_str())
                .collect::<Vec<_>>()
                .join(", ");
            Err(LeibnizError::ValueError(format!(
                "frame does not accept frame_params; unexpected keys: {keys_str}"
            )))
        }

        fn required_body_key(
            frame_params: &std::collections::HashMap<String, FrameParamValue>,
            key: &str,
        ) -> LeibnizResult<BodyRegistryKey> {
            match frame_params.get(key) {
                Some(FrameParamValue::String(value)) => normalize_body_name(value, key),
                Some(_) => Err(LeibnizError::ValueError(format!(
                    "frame_params['{key}'] must be a string"
                ))),
                None => Err(LeibnizError::ValueError(format!(
                    "frame requires frame_params['{key}']"
                ))),
            }
        }

        fn reject_unknown(
            frame_params: &std::collections::HashMap<String, FrameParamValue>,
            accepted: &[&str],
        ) -> LeibnizResult<()> {
            let mut unexpected: Vec<_> = frame_params
                .keys()
                .filter(|key| !accepted.iter().any(|a| a == &key.as_str()))
                .collect();
            unexpected.sort();
            if unexpected.is_empty() {
                return Ok(());
            }
            let keys_str = unexpected
                .iter()
                .map(|k| k.as_str())
                .collect::<Vec<_>>()
                .join(", ");
            Err(LeibnizError::ValueError(format!(
                "frame does not accept frame_params keys: {keys_str}"
            )))
        }

        let normalized = normalize_frame_type(frame_type);
        match normalized.as_str() {
            "sun_inertial" => {
                expect_no_params(frame_params)?;
                Ok(Frame::new(
                    FrameOrigin::Sun,
                    FrameAxes::Inertial(InertialAxes::J2000),
                ))
            }
            "body_inertial" => {
                expect_no_params(frame_params)?;
                let body = normalize_body_name(reference_body, "reference_body")?;
                Ok(Frame::new(
                    FrameOrigin::CentralBody(body),
                    FrameAxes::Inertial(InertialAxes::J2000),
                ))
            }
            "body_orbital_rotating" => {
                expect_no_params(frame_params)?;
                let body = normalize_body_name(reference_body, "reference_body")?;
                Ok(Frame::new(
                    FrameOrigin::CentralBody(body.clone()),
                    FrameAxes::Synodic {
                        primary: body,
                        secondary: BodyRegistryKey::from_static("sun"),
                    },
                ))
            }
            "body_fixed_rotating" => {
                expect_no_params(frame_params)?;
                let body = normalize_body_name(reference_body, "reference_body")?;
                Ok(Frame::new(
                    FrameOrigin::CentralBody(body.clone()),
                    FrameAxes::BodyFixed(body),
                ))
            }
            "cr3bp_rotating" => {
                let primary_body = required_body_key(frame_params, "primary_body")?;
                let secondary_body = required_body_key(frame_params, "secondary_body")?;
                reject_unknown(frame_params, &["primary_body", "secondary_body"])?;
                if primary_body == secondary_body {
                    return Err(LeibnizError::ValueError(
                        "cr3bp_rotating requires distinct primary_body and secondary_body".into(),
                    ));
                }
                Ok(Frame::new(
                    FrameOrigin::SystemBarycenter {
                        primary: primary_body.clone(),
                        secondary: secondary_body.clone(),
                    },
                    FrameAxes::Synodic {
                        primary: primary_body,
                        secondary: secondary_body,
                    },
                ))
            }
            "lvlh" => {
                expect_no_params(frame_params)?;
                let body = normalize_body_name(reference_body, "reference_body")?;
                Ok(Frame::new(
                    FrameOrigin::CentralBody(body),
                    FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
                ))
            }
            "vnb" => {
                expect_no_params(frame_params)?;
                let body = normalize_body_name(reference_body, "reference_body")?;
                Ok(Frame::new(
                    FrameOrigin::CentralBody(body),
                    FrameAxes::LocalOrbital(LocalOrbitalType::Vnb),
                ))
            }
            "rtn" => {
                expect_no_params(frame_params)?;
                let body = normalize_body_name(reference_body, "reference_body")?;
                Ok(Frame::new(
                    FrameOrigin::CentralBody(body),
                    FrameAxes::LocalOrbital(LocalOrbitalType::Rtn),
                ))
            }
            _ => {
                let supported = Self::supported_frame_types().join("|");
                Err(LeibnizError::ValueError(format!(
                    "unknown frame_type '{normalized}', expected {supported}"
                )))
            }
        }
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
        assert_eq!(
            FrameOrigin::CentralBody("earth".into()).to_string(),
            "earth"
        );
        assert_eq!(
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into()
            }
            .to_string(),
            "earth-moon"
        );
        assert_eq!(
            FrameOrigin::Opaque("CANONICAL".into()).to_string(),
            "CANONICAL"
        );
        assert_eq!(FrameOrigin::Sun.to_string(), "sun");
    }

    #[test]
    fn body_key_returns_correct_value() {
        assert_eq!(
            FrameOrigin::CentralBody("earth".into())
                .body_key()
                .map(|key| key.as_str()),
            Some("earth")
        );
        assert_eq!(
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into()
            }
            .body_key()
            .map(|key| key.as_str()),
            Some("earth")
        );
        assert_eq!(FrameOrigin::Opaque("CANONICAL".into()).body_key(), None);
        assert_eq!(FrameOrigin::Sun.body_key(), None);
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
