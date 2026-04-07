//! Ephemeris tree: static celestial-body hierarchy and common-ancestor path-finding.
//!
//! The tree encodes the SPICE-like parent-child relationships between solar system
//! bodies. It is the *translational* half of the dual-tree frame architecture:
//!
//! ```text
//!          SSB
//!        /     \
//!      Sun    Earth  Mars  Jupiter ...
//!               |
//!              Moon
//! ```
//!
//! Given two [`EphemerisNode`]s, [`common_ancestor`] finds the lowest common
//! ancestor by walking both paths to the root (SSB) and returning the deepest
//! shared node.

use crate::frames::frame::FrameOrigin;

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Maximum depth of the ephemeris tree (safety bound for path_to_root).
pub const MAX_DEPTH: usize = 8;

/// Lookup table mapping lowercase satellite names to their parent planet.
const SATELLITE_PARENTS: &[(&str, &str)] = &[
    // Earth
    ("moon", "earth"),
    // Mars
    ("phobos", "mars"),
    ("deimos", "mars"),
    // Jupiter
    ("io", "jupiter"),
    ("europa", "jupiter"),
    ("ganymede", "jupiter"),
    ("callisto", "jupiter"),
    // Saturn
    ("titan", "saturn"),
    ("enceladus", "saturn"),
    ("mimas", "saturn"),
    ("tethys", "saturn"),
    ("dione", "saturn"),
    ("rhea", "saturn"),
    ("iapetus", "saturn"),
    ("hyperion", "saturn"),
    // Neptune
    ("triton", "neptune"),
    // Pluto
    ("charon", "pluto"),
    // Uranus
    ("ariel", "uranus"),
    ("umbriel", "uranus"),
    ("titania", "uranus"),
    ("oberon", "uranus"),
    ("miranda", "uranus"),
];

// ---------------------------------------------------------------------------
// EphemerisNode
// ---------------------------------------------------------------------------

/// A node in the static ephemeris (translation) tree.
///
/// Each variant maps to a celestial body or pseudo-body whose position can be
/// queried via SPICE relative to its parent.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum EphemerisNode {
    /// Solar System Barycenter -- the root of the tree.
    Ssb,
    /// The Sun, child of SSB.
    Sun,
    /// A planet or natural satellite identified by name.
    Body(String),
    /// A system barycenter (e.g. Earth-Moon barycenter).
    Barycenter { primary: String, secondary: String },
}

impl EphemerisNode {
    /// Convert a [`FrameOrigin`] into the corresponding ephemeris node.
    #[allow(unreachable_patterns)] // FrameOrigin is #[non_exhaustive]
    pub fn from_origin(origin: &FrameOrigin) -> Self {
        match origin {
            FrameOrigin::Sun => Self::Sun,
            FrameOrigin::CentralBody(name) => Self::Body(name.clone()),
            FrameOrigin::SystemBarycenter { primary, secondary } => Self::Barycenter {
                primary: primary.clone(),
                secondary: secondary.clone(),
            },
            // FrameOrigin is #[non_exhaustive], so handle future variants gracefully.
            _ => Self::Ssb,
        }
    }

    /// Returns `true` only for the root node ([`EphemerisNode::Ssb`]).
    pub fn is_root(&self) -> bool {
        matches!(self, Self::Ssb)
    }

    /// Returns the parent of this node in the ephemeris tree, or `None` for the
    /// root ([`Ssb`](Self::Ssb)).
    ///
    /// Hierarchy rules:
    /// - `Ssb` has no parent.
    /// - `Sun` is a direct child of `Ssb`.
    /// - `Body(name)`: if `name` appears in [`SATELLITE_PARENTS`], the parent is
    ///   the owning planet (`Body`); otherwise the body is assumed to be a planet
    ///   whose parent is `Ssb`.
    /// - `Barycenter { primary, .. }` follows the same logic as `Body(primary)`.
    pub fn parent(&self) -> Option<Self> {
        match self {
            Self::Ssb => None,
            Self::Sun => Some(Self::Ssb),
            Self::Body(name) => Some(satellite_parent(name)),
            Self::Barycenter { primary, .. } => Some(satellite_parent(primary)),
        }
    }

    /// Path from this node up to the root, inclusive on both ends.
    ///
    /// Example: `Body("moon").path_to_root()` returns
    /// `[Body("moon"), Body("earth"), Ssb]`.
    ///
    /// The path length is bounded by [`MAX_DEPTH`] to guard against
    /// hypothetical cycles in misconfigured lookup tables.
    pub fn path_to_root(&self) -> Vec<Self> {
        let mut path = Vec::with_capacity(MAX_DEPTH);
        let mut current = self.clone();
        for _ in 0..MAX_DEPTH {
            let next = current.parent();
            path.push(current);
            match next {
                Some(p) => current = p,
                None => break,
            }
        }
        path
    }

    /// SPICE target name suitable for `spkezr` calls.
    ///
    /// - `Ssb` -> `"SSB"`
    /// - `Sun` -> `"SUN"`
    /// - `Body(name)` -> uppercase of `name`
    /// - `Barycenter` -> `None` (barycenters have no single SPICE target)
    pub fn spice_target(&self) -> Option<String> {
        match self {
            Self::Ssb => Some("SSB".to_string()),
            Self::Sun => Some("SUN".to_string()),
            Self::Body(name) => Some(name.to_uppercase()),
            Self::Barycenter { .. } => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Common ancestor
// ---------------------------------------------------------------------------

/// Find the lowest common ancestor (LCA) of two ephemeris nodes.
///
/// Algorithm:
/// 1. If `a == b`, return `a`.
/// 2. Build both paths to root.
/// 3. Walk backward from the root end to find the deepest shared node.
pub fn common_ancestor(a: &EphemerisNode, b: &EphemerisNode) -> EphemerisNode {
    if a == b {
        return a.clone();
    }

    let path_a = a.path_to_root();
    let path_b = b.path_to_root();

    // Walk from the root (last element) toward the leaves. The paths always
    // share at least SSB, so `ancestor` will always be assigned.
    let mut ancestor = EphemerisNode::Ssb;
    let mut iter_a = path_a.iter().rev();
    let mut iter_b = path_b.iter().rev();

    loop {
        match (iter_a.next(), iter_b.next()) {
            (Some(na), Some(nb)) if na == nb => ancestor = na.clone(),
            _ => break,
        }
    }

    ancestor
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Look up the parent of a body name. Returns `Body(planet)` if the name is a
/// known satellite, otherwise `Ssb`.
fn satellite_parent(name: &str) -> EphemerisNode {
    let lower = name.to_lowercase();
    for &(sat, planet) in SATELLITE_PARENTS {
        if sat == lower {
            return EphemerisNode::Body(planet.to_string());
        }
    }
    EphemerisNode::Ssb
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    // -- is_root --------------------------------------------------------

    #[test]
    fn ssb_is_root() {
        assert!(EphemerisNode::Ssb.is_root());
        assert!(!EphemerisNode::Sun.is_root());
        assert!(!EphemerisNode::Body("earth".into()).is_root());
    }

    // -- parent ---------------------------------------------------------

    #[test]
    fn sun_parent_is_ssb() {
        assert_eq!(EphemerisNode::Sun.parent(), Some(EphemerisNode::Ssb));
    }

    #[test]
    fn planet_parent_is_ssb() {
        assert_eq!(
            EphemerisNode::Body("earth".into()).parent(),
            Some(EphemerisNode::Ssb),
        );
    }

    #[test]
    fn moon_parent_is_planet() {
        assert_eq!(
            EphemerisNode::Body("moon".into()).parent(),
            Some(EphemerisNode::Body("earth".into())),
        );
    }

    #[test]
    fn barycenter_parent_falls_back_to_ssb() {
        let bc = EphemerisNode::Barycenter {
            primary: "earth".into(),
            secondary: "moon".into(),
        };
        // "earth" is not a satellite, so its parent is SSB.
        assert_eq!(bc.parent(), Some(EphemerisNode::Ssb));
    }

    // -- path_to_root ---------------------------------------------------

    #[test]
    fn ssb_path_is_just_ssb() {
        assert_eq!(EphemerisNode::Ssb.path_to_root(), vec![EphemerisNode::Ssb]);
    }

    #[test]
    fn sun_path_is_sun_ssb() {
        assert_eq!(
            EphemerisNode::Sun.path_to_root(),
            vec![EphemerisNode::Sun, EphemerisNode::Ssb],
        );
    }

    #[test]
    fn earth_path_is_earth_ssb() {
        assert_eq!(
            EphemerisNode::Body("earth".into()).path_to_root(),
            vec![EphemerisNode::Body("earth".into()), EphemerisNode::Ssb],
        );
    }

    #[test]
    fn moon_path_is_moon_earth_ssb() {
        assert_eq!(
            EphemerisNode::Body("moon".into()).path_to_root(),
            vec![
                EphemerisNode::Body("moon".into()),
                EphemerisNode::Body("earth".into()),
                EphemerisNode::Ssb,
            ],
        );
    }

    // -- common_ancestor ------------------------------------------------

    #[test]
    fn same_node_common_ancestor_is_self() {
        let earth = EphemerisNode::Body("earth".into());
        assert_eq!(common_ancestor(&earth, &earth), earth);
    }

    #[test]
    fn earth_sun_common_ancestor_is_ssb() {
        let earth = EphemerisNode::Body("earth".into());
        let sun = EphemerisNode::Sun;
        assert_eq!(common_ancestor(&earth, &sun), EphemerisNode::Ssb);
    }

    #[test]
    fn earth_moon_common_ancestor_is_earth() {
        let earth = EphemerisNode::Body("earth".into());
        let moon = EphemerisNode::Body("moon".into());
        assert_eq!(common_ancestor(&earth, &moon), earth);
    }

    #[test]
    fn moon_mars_common_ancestor_is_ssb() {
        let moon = EphemerisNode::Body("moon".into());
        let mars = EphemerisNode::Body("mars".into());
        assert_eq!(common_ancestor(&moon, &mars), EphemerisNode::Ssb);
    }

    // -- from_origin ----------------------------------------------------

    #[test]
    fn frame_origin_to_ephemeris_node() {
        // Sun
        assert_eq!(
            EphemerisNode::from_origin(&FrameOrigin::Sun),
            EphemerisNode::Sun,
        );

        // CentralBody
        assert_eq!(
            EphemerisNode::from_origin(&FrameOrigin::CentralBody("mars".into())),
            EphemerisNode::Body("mars".into()),
        );

        // SystemBarycenter
        assert_eq!(
            EphemerisNode::from_origin(&FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            }),
            EphemerisNode::Barycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            },
        );
    }
}
