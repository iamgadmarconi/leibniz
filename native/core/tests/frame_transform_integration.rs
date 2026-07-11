//! Integration tests for the dual-tree frame transform architecture.
//!
//! Verifies that the orientation tree (rotation) and ephemeris tree (translation)
//! compose correctly through `FrameTransformService` for all major frame
//! combinations.

use native_core::{
    environment::{
        bodies::BodyRegistry,
        frames::{
            Frame, FrameTransformService,
            frame::{FrameAxes, FrameOrigin, InertialAxes},
        },
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Mock SPICE backend with realistic-ish solar system state vectors
// ---------------------------------------------------------------------------

struct IntegrationMockSpice;

impl SpiceBackend for IntegrationMockSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::EphemerisStates)
            .with(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body.to_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        // 30-degree rotation about Z for body-fixed frames
        let theta = std::f64::consts::FRAC_PI_6;
        let (s, c) = theta.sin_cos();
        Ok([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let theta = std::f64::consts::FRAC_PI_6;
        let (s, c) = theta.sin_cos();
        let mut m = [[0.0f64; 6]; 6];
        m[0][0] = c;
        m[0][1] = -s;
        m[1][0] = s;
        m[1][1] = c;
        m[2][2] = 1.0;
        m[3][3] = c;
        m[3][4] = -s;
        m[4][3] = s;
        m[4][4] = c;
        m[5][5] = 1.0;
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
        let state_of = |body: &str| -> [f64; 6] {
            match body.to_uppercase().as_str() {
                "SSB" => [0.0; 6],
                "SUN" => [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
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

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn assert_state_near(a: &[f64; 6], b: &[f64; 6], tol: f64, msg: &str) {
    for i in 0..6 {
        assert!(
            (a[i] - b[i]).abs() < tol,
            "{msg}: component {i} differs: {} vs {} (delta={})",
            a[i],
            b[i],
            (a[i] - b[i]).abs()
        );
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// Earth-centered J2000 to Sun-centered J2000: verify large position offset.
///
/// Earth is at [1.5e8, 0, 0] relative to SSB, Sun is at [100, 0, 0].
/// A point at Earth's center should appear offset by ~ (1.5e8 - 100) in Sun-J2000.
#[test]
fn earth_j2000_to_sun_j2000() {
    let spice = IntegrationMockSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let service = FrameTransformService::new(&ctx);

    let earth_j2000 = Frame::body_j2000("earth");
    let sun_j2000 = Frame::new(FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000));

    let tf = service
        .compute(&earth_j2000, &sun_j2000, 0.0, None)
        .expect("earth->sun J2000 should compute");

    // Apply to Earth's origin: should give Earth's position relative to Sun.
    let origin = [0.0; 6];
    let result = tf.apply(&origin);

    // Earth-SSB = [1.5e8, 0, 0], Sun-SSB = [100, 0, 0]
    // Expected offset x: 1.5e8 - 100 = 149_999_900
    let expected_x = 1.5e8 - 100.0;
    assert!(
        (result[0] - expected_x).abs() < 1.0,
        "expected x ~ {}, got {}",
        expected_x,
        result[0]
    );
    assert!(
        result[0].abs() > 1e7,
        "position offset should be large (interplanetary), got {}",
        result[0]
    );

    // Velocity: Earth vy=30, Sun vy=0 => delta vy = 30
    assert!(
        (result[4] - 30.0).abs() < 1e-6,
        "expected vy ~ 30, got {}",
        result[4]
    );
}

/// Round-trip: Earth->Sun then Sun->Earth should recover original state.
#[test]
fn round_trip_preserves_state() {
    let spice = IntegrationMockSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let service = FrameTransformService::new(&ctx);

    let earth_j2000 = Frame::body_j2000("earth");
    let sun_j2000 = Frame::new(FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000));

    let forward = service
        .compute(&earth_j2000, &sun_j2000, 0.0, None)
        .expect("forward transform");
    let backward = service
        .compute(&sun_j2000, &earth_j2000, 0.0, None)
        .expect("backward transform");

    let original = [1000.0, 2000.0, 3000.0, 1.5, 2.5, 3.5];
    let in_sun = forward.apply(&original);
    let recovered = backward.apply(&in_sun);

    assert_state_near(&recovered, &original, 1e-6, "round-trip earth<->sun");
}

/// Moon to Mars: multi-hop through SSB via the ephemeris tree.
///
/// Moon->Earth->SSB->Mars requires the tree walk to find SSB as the
/// common ancestor, accumulate hops correctly, and produce the right offset.
#[test]
fn moon_to_mars_via_tree() {
    let spice = IntegrationMockSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let service = FrameTransformService::new(&ctx);

    let moon_j2000 = Frame::body_j2000("moon");
    let mars_j2000 = Frame::body_j2000("mars");

    let tf = service
        .compute(&moon_j2000, &mars_j2000, 0.0, None)
        .expect("moon->mars should compute via tree walk");

    let origin = [0.0; 6];
    let result = tf.apply(&origin);

    // Moon is at [1.5e8 + 384400, 0, 0] relative to SSB
    // Mars is at [2.2e8, 0, 0] relative to SSB
    // Expected x offset: (1.5e8 + 384400) - 2.2e8 = -69_615_600
    let expected_x = (1.5e8 + 384_400.0) - 2.2e8;
    assert!(
        (result[0] - expected_x).abs() < 1.0,
        "expected x ~ {}, got {}",
        expected_x,
        result[0]
    );

    // Velocity: Moon vy=31, Mars vy=24 => delta vy = 31 - 24 = 7
    let expected_vy = 31.0 - 24.0;
    assert!(
        (result[4] - expected_vy).abs() < 1e-6,
        "expected vy ~ {}, got {}",
        expected_vy,
        result[4]
    );
}

/// J2000 to LVLH with a spacecraft on the x-axis.
///
/// For spacecraft at [7000, 0, 0, 0, 7.5, 0] in Earth-J2000:
/// - RSW basis: R_hat=[1,0,0], S_hat=[0,1,0], W_hat=[0,0,1]
///   (position along x, velocity along y => h along z)
/// - In LVLH, the radial component should be ~7000 km.
///
/// With a rotated spacecraft state, the radial component (position magnitude
/// projected onto R_hat) should still equal the orbital radius.
#[test]
fn local_orbital_with_spacecraft_state() {
    let spice = IntegrationMockSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let service = FrameTransformService::new(&ctx);

    let earth_j2000 = Frame::body_j2000("earth");
    let earth_lvlh = Frame::lvlh("earth");

    // Spacecraft in a tilted orbit: position and velocity not axis-aligned.
    let angle = std::f64::consts::FRAC_PI_4; // 45 degrees
    let (s, c) = angle.sin_cos();
    let r_mag = 7000.0;
    let v_mag = 7.5;
    let sc_state: [f64; 6] = [r_mag * c, r_mag * s, 0.0, -v_mag * s, v_mag * c, 0.0];

    let tf = service
        .compute(&earth_j2000, &earth_lvlh, 0.0, Some(&sc_state))
        .expect("J2000->LVLH should compute");

    let result = tf.apply(&sc_state);

    // In LVLH, the radial (x) component should be the orbital radius.
    assert!(
        (result[0] - r_mag).abs() < 1e-6,
        "radial component should be ~{}, got {}",
        r_mag,
        result[0]
    );

    // The along-track (y) and cross-track (z) position components should be ~0,
    // since the spacecraft position defines the R-axis.
    assert!(
        result[1].abs() < 1e-6,
        "along-track position should be ~0, got {}",
        result[1]
    );
    assert!(
        result[2].abs() < 1e-6,
        "cross-track position should be ~0, got {}",
        result[2]
    );

    // Velocity should be entirely along-track (S direction) for circular orbit.
    assert!(
        result[3].abs() < 1e-6,
        "radial velocity should be ~0, got {}",
        result[3]
    );
    assert!(
        (result[4] - v_mag).abs() < 1e-6,
        "along-track velocity should be ~{}, got {}",
        v_mag,
        result[4]
    );
}

/// Same frame as source and target produces identity transform.
#[test]
fn same_frame_is_identity() {
    let spice = IntegrationMockSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let service = FrameTransformService::new(&ctx);

    let frame = Frame::body_j2000("earth");
    let tf = service
        .compute(&frame, &frame, 0.0, None)
        .expect("same-frame transform should succeed");

    assert!(tf.is_identity(1e-14), "same frame should be identity");

    // Also verify numerically: applying to an arbitrary state returns it unchanged.
    let state = [123.456, -789.0, 42.0, 1.1, -2.2, 3.3];
    let result = tf.apply(&state);
    assert_state_near(&result, &state, 1e-12, "identity preserves state");
}
