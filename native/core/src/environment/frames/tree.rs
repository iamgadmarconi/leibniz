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

use super::transform::FrameTransform;
use crate::{
    environment::{bodies::BodyRegistryKey, frames::frame::FrameOrigin},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Maximum depth of the ephemeris tree (safety bound for path_to_root).
pub const MAX_DEPTH: usize = 8;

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
    Body(BodyRegistryKey),
    /// A system barycenter (e.g. Earth-Moon barycenter).
    Barycenter {
        primary: BodyRegistryKey,
        secondary: BodyRegistryKey,
    },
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

    /// Returns the parent of this node in the ephemeris tree, or `None` for the
    /// root ([`Ssb`](Self::Ssb)).
    ///
    /// The satellite/planet hierarchy is resolved from the authoritative
    /// [`BodyRegistry`](crate::environment::bodies::BodyRegistry) carried by
    /// `ctx` (`CelestialBody.physical.orbital_parent_key`), so a body added only
    /// to the catalog is placed under its true parent rather than silently
    /// treated as an SSB child.
    ///
    /// Hierarchy rules:
    /// - `Ssb` has no parent.
    /// - `Sun` is a direct child of `Ssb`.
    /// - `Body(name)`: if `name`'s registered `orbital_parent_key` is a body
    ///   other than the Sun, the parent is that owning body (`Body`); otherwise
    ///   (parent is the Sun, or the body/parent is unknown) the parent is `Ssb`.
    ///   Planets orbit the Sun in the catalog but are direct children of `Ssb`
    ///   in the translation tree, matching the SPICE ephemeris layout.
    /// - `Barycenter { primary, .. }` follows the same logic as `Body(primary)`.
    pub fn parent(&self, ctx: &Context<'_>) -> Option<Self> {
        match self {
            Self::Ssb => None,
            Self::Sun => Some(Self::Ssb),
            Self::Body(name) => Some(satellite_parent(name, ctx)),
            Self::Barycenter { primary, .. } => Some(satellite_parent(primary, ctx)),
        }
    }

    /// Path from this node up to the root, inclusive on both ends.
    ///
    /// Example: `Body("moon").path_to_root(ctx)` returns
    /// `[Body("moon"), Body("earth"), Ssb]` when the registry records the
    /// Moon's `orbital_parent_key` as `earth`.
    ///
    /// The path length is bounded by [`MAX_DEPTH`] to guard against
    /// hypothetical cycles in misconfigured registries.
    pub fn path_to_root(&self, ctx: &Context<'_>) -> Vec<Self> {
        let mut path = Vec::with_capacity(MAX_DEPTH);
        let mut current = self.clone();
        for _ in 0..MAX_DEPTH {
            let next = current.parent(ctx);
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
            Self::Body(name) => Some(name.as_str().to_ascii_uppercase()),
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
pub fn common_ancestor(a: &EphemerisNode, b: &EphemerisNode, ctx: &Context<'_>) -> EphemerisNode {
    if a == b {
        return a.clone();
    }

    let path_a = a.path_to_root(ctx);
    let path_b = b.path_to_root(ctx);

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
// Tree-based translation via SPICE
// ---------------------------------------------------------------------------

/// Translate between two [`EphemerisNode`]s by walking toward their common
/// ancestor and accumulating `spkezr` vectors via SPICE.
///
/// Returns a pure-translation [`FrameTransform`] that maps states from the
/// `source` origin to the `target` origin in J2000.
///
/// Convention: applying the returned transform subtracts the translation from
/// the input state, i.e. `p' = p - T`.
pub fn translate_between(
    source: &EphemerisNode,
    target: &EphemerisNode,
    et: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<FrameTransform> {
    // 1. Same node => identity
    if source == target {
        return Ok(FrameTransform::identity());
    }

    // 2. Find common ancestor
    let lca = common_ancestor(source, target, ctx);

    // 3. Accumulate source→LCA and target→LCA state vectors
    let source_to_lca = accumulate_to_ancestor(source, &lca, et, ctx)?;
    let target_to_lca = accumulate_to_ancestor(target, &lca, et, ctx)?;

    // 4. Translation T = target_to_lca - source_to_lca
    let t = [
        target_to_lca[0] - source_to_lca[0],
        target_to_lca[1] - source_to_lca[1],
        target_to_lca[2] - source_to_lca[2],
        target_to_lca[3] - source_to_lca[3],
        target_to_lca[4] - source_to_lca[4],
        target_to_lca[5] - source_to_lca[5],
    ];

    // 5. If all zeros, return identity; otherwise pure translation
    if t.iter().all(|&v| v.abs() < 1e-30) {
        Ok(FrameTransform::identity())
    } else {
        Ok(FrameTransform::from_translation(t))
    }
}

/// Walk from `node` toward `ancestor`, accumulating the state vector at each
/// hop via [`spkezr_hop`]. Returns the total state of `node` relative to
/// `ancestor` in J2000.
///
/// Bounded by [`MAX_DEPTH`] iterations. Returns an error if the ancestor is
/// not reached within that bound.
fn accumulate_to_ancestor(
    node: &EphemerisNode,
    ancestor: &EphemerisNode,
    et: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<[f64; 6]> {
    if node == ancestor {
        return Ok([0.0; 6]);
    }

    let mut total = [0.0f64; 6];
    let mut current = node.clone();

    for _ in 0..MAX_DEPTH {
        let parent = current.parent(ctx).ok_or_else(|| {
            LeibnizError::runtime(format!(
                "reached root without finding ancestor {:?} from {:?}",
                ancestor, node
            ))
        })?;

        let hop = spkezr_hop(&current, &parent, et, ctx)?;
        for i in 0..6 {
            total[i] += hop[i];
        }

        if parent == *ancestor {
            return Ok(total);
        }

        current = parent;
    }

    Err(LeibnizError::runtime(format!(
        "exceeded MAX_DEPTH ({}) walking from {:?} to {:?}",
        MAX_DEPTH, node, ancestor
    )))
}

/// Single-hop `spkezr` between adjacent tree nodes. Returns the state of
/// `child` relative to `parent` in J2000.
///
/// For [`Barycenter`](EphemerisNode::Barycenter) children: queries SPICE for
/// both primary and secondary relative to the parent, then returns the
/// mass-weighted barycenter using registered gravitational parameters.
///
/// For all other cases: calls `spice.spkezr(child_target, et, "J2000", "NONE",
/// parent_target)`.
fn spkezr_hop(
    child: &EphemerisNode,
    parent: &EphemerisNode,
    et: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<[f64; 6]> {
    let parent_target = parent.spice_target().ok_or_else(|| {
        LeibnizError::runtime(format!(
            "parent node {:?} has no SPICE target (barycenters cannot be direct parents in spkezr)",
            parent
        ))
    })?;

    match child {
        EphemerisNode::Barycenter { primary, secondary } => {
            let primary_upper = primary.as_str().to_ascii_uppercase();
            let secondary_upper = secondary.as_str().to_ascii_uppercase();
            let state_primary =
                ctx.spice()
                    .spkezr(&primary_upper, et, "J2000", "NONE", &parent_target)?;
            let state_secondary =
                ctx.spice()
                    .spkezr(&secondary_upper, et, "J2000", "NONE", &parent_target)?;
            let primary_mu = body_mu(ctx, primary)?;
            let secondary_mu = body_mu(ctx, secondary)?;
            let total_mu = primary_mu + secondary_mu;
            if !total_mu.is_finite() || total_mu <= 0.0 {
                return Err(LeibnizError::runtime(format!(
                    "invalid barycenter gravitational parameters for {}-{}",
                    primary, secondary
                )));
            }
            let primary_weight = primary_mu / total_mu;
            let secondary_weight = secondary_mu / total_mu;
            Ok([
                primary_weight * state_primary[0] + secondary_weight * state_secondary[0],
                primary_weight * state_primary[1] + secondary_weight * state_secondary[1],
                primary_weight * state_primary[2] + secondary_weight * state_secondary[2],
                primary_weight * state_primary[3] + secondary_weight * state_secondary[3],
                primary_weight * state_primary[4] + secondary_weight * state_secondary[4],
                primary_weight * state_primary[5] + secondary_weight * state_secondary[5],
            ])
        }
        _ => {
            let child_target = child.spice_target().ok_or_else(|| {
                LeibnizError::runtime(format!("child node {:?} has no SPICE target", child))
            })?;
            ctx.spice()
                .spkezr(&child_target, et, "J2000", "NONE", &parent_target)
        }
    }
}

fn body_mu(ctx: &Context<'_>, name: &BodyRegistryKey) -> LeibnizResult<f64> {
    ctx.bodies()
        .get_by_key(name)
        .map(|body| body.mu_km3_s2)
        .filter(|mu| mu.is_finite() && *mu > 0.0)
        .ok_or_else(|| {
            LeibnizError::runtime(format!(
                "missing positive gravitational parameter for barycenter body '{}'",
                name
            ))
        })
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Resolve the ephemeris-tree parent of a body name from the authoritative
/// [`BodyRegistry`](crate::environment::bodies::BodyRegistry) in `ctx`.
///
/// Returns `Body(parent)` when the body's registered `orbital_parent_key` is a
/// body other than the Sun (i.e. a natural satellite of a planet). Returns
/// `Ssb` when the parent is the Sun (planets are direct SSB children in the
/// translation tree), or when the body or its parent key is not registered.
fn satellite_parent(name: &BodyRegistryKey, ctx: &Context<'_>) -> EphemerisNode {
    match ctx
        .bodies()
        .get_by_key(name)
        .and_then(|body| body.physical.orbital_parent_key.as_ref())
    {
        Some(parent) if parent.as_str() != "sun" => EphemerisNode::Body(parent.clone()),
        _ => EphemerisNode::Ssb,
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::context::Context,
    };

    /// Build a domain [`Context`] backed by the full solar-system registry so
    /// tree parent resolution reads real `orbital_parent_key` data.
    fn tree_context<'a>(spice: &'a TreeMockSpice, bodies: &'a BodyRegistry) -> Context<'a> {
        Context::new(spice, bodies)
    }

    // -- parent ---------------------------------------------------------

    #[test]
    fn sun_parent_is_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(EphemerisNode::Sun.parent(&ctx), Some(EphemerisNode::Ssb));
    }

    #[test]
    fn planet_parent_is_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(
            EphemerisNode::Body("earth".into()).parent(&ctx),
            Some(EphemerisNode::Ssb),
        );
    }

    #[test]
    fn moon_parent_is_planet() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(
            EphemerisNode::Body("moon".into()).parent(&ctx),
            Some(EphemerisNode::Body("earth".into())),
        );
    }

    #[test]
    fn barycenter_parent_falls_back_to_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        let bc = EphemerisNode::Barycenter {
            primary: "earth".into(),
            secondary: "moon".into(),
        };
        // "earth" orbits the Sun, so its tree parent is SSB.
        assert_eq!(bc.parent(&ctx), Some(EphemerisNode::Ssb));
    }

    // -- path_to_root ---------------------------------------------------

    #[test]
    fn ssb_path_is_just_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(
            EphemerisNode::Ssb.path_to_root(&ctx),
            vec![EphemerisNode::Ssb]
        );
    }

    #[test]
    fn sun_path_is_sun_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(
            EphemerisNode::Sun.path_to_root(&ctx),
            vec![EphemerisNode::Sun, EphemerisNode::Ssb],
        );
    }

    #[test]
    fn earth_path_is_earth_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(
            EphemerisNode::Body("earth".into()).path_to_root(&ctx),
            vec![EphemerisNode::Body("earth".into()), EphemerisNode::Ssb],
        );
    }

    #[test]
    fn moon_path_is_moon_earth_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        assert_eq!(
            EphemerisNode::Body("moon".into()).path_to_root(&ctx),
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
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        let earth = EphemerisNode::Body("earth".into());
        assert_eq!(common_ancestor(&earth, &earth, &ctx), earth);
    }

    #[test]
    fn earth_sun_common_ancestor_is_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        let earth = EphemerisNode::Body("earth".into());
        let sun = EphemerisNode::Sun;
        assert_eq!(common_ancestor(&earth, &sun, &ctx), EphemerisNode::Ssb);
    }

    #[test]
    fn earth_moon_common_ancestor_is_earth() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        let earth = EphemerisNode::Body("earth".into());
        let moon = EphemerisNode::Body("moon".into());
        assert_eq!(common_ancestor(&earth, &moon, &ctx), earth);
    }

    #[test]
    fn moon_mars_common_ancestor_is_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = tree_context(&spice, &bodies);
        let moon = EphemerisNode::Body("moon".into());
        let mars = EphemerisNode::Body("mars".into());
        assert_eq!(common_ancestor(&moon, &mars, &ctx), EphemerisNode::Ssb);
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

    // -- translate_between -------------------------------------------------

    /// Mock SPICE backend for translation tests.
    struct TreeMockSpice;

    impl SpiceBackend for TreeMockSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, body: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body.to_uppercase()))
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0f64; 6]; 6];
            for i in 0..6 {
                m[i][i] = 1.0;
            }
            Ok(m)
        }
        fn spkezr(
            &self,
            target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            // States relative to SSB in J2000:
            let state_of = |body: &str| -> [f64; 6] {
                match body.to_uppercase().as_str() {
                    "SSB" => [0.0; 6],
                    "SUN" => [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    "EARTH" => [1.5e8, 0.0, 0.0, 0.0, 30.0, 0.0],
                    "MOON" => [1.5e8 + 384_400.0, 0.0, 0.0, 0.0, 31.0, 0.0],
                    "MARS" => [2.2e8, 0.0, 0.0, 0.0, 24.0, 0.0],
                    _ => [0.0; 6],
                }
            };
            let t = state_of(target);
            let o = state_of(observer);
            Ok([
                t[0] - o[0],
                t[1] - o[1],
                t[2] - o[2],
                t[3] - o[3],
                t[4] - o[4],
                t[5] - o[5],
            ])
        }
    }

    #[test]
    fn translate_same_node_is_identity() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let earth = EphemerisNode::Body("earth".into());
        let tf = translate_between(&earth, &earth, 0.0, &ctx).unwrap();
        assert!(tf.is_identity(1e-12));
    }

    #[test]
    fn translate_earth_to_moon_shifts_by_moon_offset() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = EphemerisNode::Body("earth".into());
        let moon = EphemerisNode::Body("moon".into());
        let tf = translate_between(&earth, &moon, 0.0, &ctx).unwrap();

        // Applying the transform to origin [0,0,0,0,0,0] in the Earth frame
        // should give the position/velocity in the Moon frame.
        // Moon is at [1.5e8 + 384400, 0, 0, 0, 31, 0] relative to SSB
        // Earth is at [1.5e8, 0, 0, 0, 30, 0] relative to SSB
        // Translation T = target_to_lca - source_to_lca
        //   source (Earth) -> LCA (Earth): [0,0,0,0,0,0]
        //   target (Moon) -> Earth: Moon relative to Earth = [384400, 0, 0, 0, 1, 0]
        // T = [384400, 0, 0, 0, 1, 0] - [0, 0, 0, 0, 0, 0] = [384400, 0, 0, 0, 1, 0]
        // apply: p' = p - T = [0,0,0,0,0,0] - [384400,0,0,0,1,0] = [-384400, 0, 0, 0, -1, 0]
        let result = tf.apply(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        assert!(
            (result[0] - (-384_400.0)).abs() < 1e-6,
            "x: expected -384400, got {}",
            result[0]
        );
        assert!(
            (result[4] - (-1.0)).abs() < 1e-6,
            "vy: expected -1, got {}",
            result[4]
        );
    }

    #[test]
    fn barycenter_hop_uses_mass_weighted_origin() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let barycenter = EphemerisNode::Barycenter {
            primary: "earth".into(),
            secondary: "moon".into(),
        };

        let state = spkezr_hop(&barycenter, &EphemerisNode::Ssb, 0.0, &ctx).unwrap();

        let earth_mu = bodies.get("earth").unwrap().mu_km3_s2;
        let moon_mu = bodies.get("moon").unwrap().mu_km3_s2;
        let total_mu = earth_mu + moon_mu;
        let expected_x = (earth_mu * 1.5e8 + moon_mu * (1.5e8 + 384_400.0)) / total_mu;
        let expected_vy = (earth_mu * 30.0 + moon_mu * 31.0) / total_mu;

        assert!(
            (state[0] - expected_x).abs() < 1e-6,
            "x: expected {}, got {}",
            expected_x,
            state[0]
        );
        assert!(
            (state[4] - expected_vy).abs() < 1e-12,
            "vy: expected {}, got {}",
            expected_vy,
            state[4]
        );
        assert!((state[0] - (1.5e8 + 192_200.0)).abs() > 100_000.0);
    }

    #[test]
    fn translate_earth_to_mars_via_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = EphemerisNode::Body("earth".into());
        let mars = EphemerisNode::Body("mars".into());
        let tf = translate_between(&earth, &mars, 0.0, &ctx).unwrap();

        // LCA = SSB
        // source_to_lca (Earth→SSB): Earth relative to SSB = [1.5e8, 0, 0, 0, 30, 0]
        // target_to_lca (Mars→SSB): Mars relative to SSB = [2.2e8, 0, 0, 0, 24, 0]
        // T = [2.2e8 - 1.5e8, 0, 0, 0, 24-30, 0] = [7e7, 0, 0, 0, -6, 0]
        // apply: p' = p - T = [0,0,0,0,0,0] - [7e7,0,0,0,-6,0] = [-7e7, 0, 0, 0, 6, 0]
        let result = tf.apply(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let expected_x = 1.5e8 - 2.2e8; // -7e7
        assert!(
            (result[0] - expected_x).abs() < 1e-6,
            "x: expected {}, got {}",
            expected_x,
            result[0]
        );
    }

    #[test]
    fn translate_moon_to_mars_via_ssb() {
        let spice = TreeMockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let moon = EphemerisNode::Body("moon".into());
        let mars = EphemerisNode::Body("mars".into());
        let tf = translate_between(&moon, &mars, 0.0, &ctx).unwrap();

        // LCA = SSB
        // source_to_lca (Moon→SSB): Moon→Earth + Earth→SSB
        //   Moon relative to Earth = [384400, 0, 0, 0, 1, 0]
        //   Earth relative to SSB = [1.5e8, 0, 0, 0, 30, 0]
        //   total = [1.5e8 + 384400, 0, 0, 0, 31, 0]
        // target_to_lca (Mars→SSB): Mars relative to SSB = [2.2e8, 0, 0, 0, 24, 0]
        // T = [2.2e8 - (1.5e8+384400), 0, 0, 0, 24-31, 0]
        // apply: p' = [0,0,0,0,0,0] - T
        //   x = -T_x = (1.5e8 + 384400) - 2.2e8
        let result = tf.apply(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let expected_x = (1.5e8 + 384_400.0) - 2.2e8;
        assert!(
            (result[0] - expected_x).abs() < 1e-6,
            "x: expected {}, got {}",
            expected_x,
            result[0]
        );
    }
}
