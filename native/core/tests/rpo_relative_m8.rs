//! M8 milestone key test: LVLH cross-validation of `RelativeState::compute`
//! against the frames-engine local-orbital (finite-difference) path.
//!
//! Analytic circular target orbit (radius 7000 km, equatorial) and analytic
//! chaser orbit (radius 7000.5 km, inclination 0.001 rad, phase offset
//! 1e-4 rad) are sampled every 10 s over one target period. The chaser
//! trajectory is transformed into the target LVLH frame through
//! `Trajectory::transform_frame` (which finite-differences the basis rotation
//! rate), and every interior knot is compared against
//! `RelativeState::compute`, which uses the exact two-body transport rate.

use native_core::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        rpo::RelativeState,
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, LocalOrbitalType},
        spice::SpiceBackend,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Minimal mock SPICE backend (pattern from frame_transform_integration.rs).
// Origins of source and target frames match, so no SPICE state queries fire;
// epoch_et is still required in the trajectory metadata.
// ---------------------------------------------------------------------------

struct RpoMockSpice;

impl SpiceBackend for RpoMockSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body.to_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut m = [[0.0f64; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }
}

// ---------------------------------------------------------------------------
// Analytic orbits
// ---------------------------------------------------------------------------

const MU_KM3_S2: f64 = 398600.4418;
const TARGET_RADIUS_KM: f64 = 7000.0;
const CHASER_RADIUS_KM: f64 = 7000.5;
const CHASER_INCLINATION_RAD: f64 = 0.001;
const CHASER_PHASE_OFFSET_RAD: f64 = 1e-4;
const SAMPLE_STEP_S: f64 = 10.0;

/// Equatorial circular target state at time `t` (km, km/s).
fn target_state(t: f64) -> ([f64; 3], [f64; 3]) {
    let n = (MU_KM3_S2 / TARGET_RADIUS_KM.powi(3)).sqrt();
    let (s, c) = (n * t).sin_cos();
    (
        [TARGET_RADIUS_KM * c, TARGET_RADIUS_KM * s, 0.0],
        [-TARGET_RADIUS_KM * n * s, TARGET_RADIUS_KM * n * c, 0.0],
    )
}

/// Inclined circular chaser state at time `t` (km, km/s).
fn chaser_state(t: f64) -> ([f64; 3], [f64; 3]) {
    let n = (MU_KM3_S2 / CHASER_RADIUS_KM.powi(3)).sqrt();
    let u = n * t + CHASER_PHASE_OFFSET_RAD;
    let (su, cu) = u.sin_cos();
    let (si, ci) = CHASER_INCLINATION_RAD.sin_cos();
    // R_x(i) applied to the in-plane circular state.
    let r_plane = [CHASER_RADIUS_KM * cu, CHASER_RADIUS_KM * su, 0.0];
    let v_plane = [-CHASER_RADIUS_KM * n * su, CHASER_RADIUS_KM * n * cu, 0.0];
    (
        [r_plane[0], ci * r_plane[1], si * r_plane[1]],
        [v_plane[0], ci * v_plane[1], si * v_plane[1]],
    )
}

fn build_trajectory(
    times: &[f64],
    state_fn: fn(f64) -> ([f64; 3], [f64; 3]),
) -> Trajectory {
    let mut states_flat = Vec::with_capacity(times.len() * 6);
    for &t in times {
        let (r, v) = state_fn(t);
        states_flat.extend_from_slice(&r);
        states_flat.extend_from_slice(&v);
    }
    Trajectory::new(
        times.to_vec(),
        states_flat,
        6,
        Frame::body_j2000("earth"),
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: times.len(),
            rejected_steps: 0,
        },
        None,
    )
    .expect("trajectory construction should succeed")
}

// ---------------------------------------------------------------------------
// Milestone key test
// ---------------------------------------------------------------------------

#[test]
fn lvlh_engine_cross_validates_relative_state() {
    let spice = RpoMockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    // One target period sampled every 10 s.
    let n_t = (MU_KM3_S2 / TARGET_RADIUS_KM.powi(3)).sqrt();
    let period_s = 2.0 * std::f64::consts::PI / n_t;
    let n_samples = (period_s / SAMPLE_STEP_S).floor() as usize + 1;
    let times: Vec<f64> = (0..n_samples).map(|k| k as f64 * SAMPLE_STEP_S).collect();

    let target = build_trajectory(&times, target_state);
    let chaser = build_trajectory(&times, chaser_state);

    let lvlh_frame = Frame::new(
        FrameOrigin::CentralBody("earth".into()),
        FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
    );
    let chaser_lvlh = chaser
        .transform_frame(&lvlh_frame, &ctx, Some(&target))
        .expect("LVLH transform with reference target should succeed");

    assert_eq!(chaser_lvlh.times().len(), times.len());

    // Skip 2 samples at each end where the engine applies one-sided finite
    // differences for the basis rotation rate.
    let mut checked = 0usize;
    for (k, &t) in times.iter().enumerate().skip(2).take(times.len() - 4) {
        let engine_state = chaser_lvlh
            .state_at_index(k)
            .expect("engine LVLH state should exist");

        let (r_t, v_t) = target_state(t);
        let (r_c, v_c) = chaser_state(t);
        let rel = RelativeState::compute_translational(r_t, v_t, r_c, v_c)
            .expect("analytic relative state should compute");
        let analytic = rel.lvlh_state6();

        for i in 0..3 {
            let delta = (engine_state[i] - analytic[i]).abs();
            assert!(
                delta < 1e-9,
                "t={t}: position component {i} disagrees: engine {} vs analytic {} \
                 (delta {delta})",
                engine_state[i],
                analytic[i],
            );
        }
        for i in 3..6 {
            let delta = (engine_state[i] - analytic[i]).abs();
            assert!(
                delta < 1e-6,
                "t={t}: velocity component {i} disagrees: engine {} vs analytic {} \
                 (delta {delta})",
                engine_state[i],
                analytic[i],
            );
        }
        checked += 1;
    }

    assert!(
        checked > 500,
        "expected several hundred interior knots, checked {checked}"
    );
}
