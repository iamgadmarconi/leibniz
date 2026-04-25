//! [`StateProvider`] trait and implementations.
//!
//! The trait is implemented directly on existing domain types (`Trajectory`,
//! `GroundStationSpec`, `CelestialBody`) — no wrapper structs.  `SurfacePoint`
//! is the only new type, representing an arbitrary point on a body's surface.

use crate::{
    analysis::coverage::station::{GroundStationSpec, geodetic_to_ecef_spherical},
    dynamics::trajectory::Trajectory,
    environment::{
        bodies::CelestialBody,
        frames::{FrameAxes, InertialAxes, orientation::axes_rotation_to_j2000},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Trait
// ---------------------------------------------------------------------------

/// Anything that has a position and velocity at a given epoch.
///
/// The access computation's fundamental abstraction — analogous to Orekit's
/// `PVCoordinatesProvider`.  Access is computed between any two
/// `StateProvider`s, making the computation fully type-agnostic.
///
/// Implementors: `Trajectory`, `GroundStationSpec`, `CelestialBody`,
/// `SurfacePoint`.
///
/// # Frame convention
///
/// All positions are in J2000 equatorial coordinates.  The access computation
/// context determines the observer origin; providers that are body-fixed
/// (ground stations, surface points) transform through SPICE at query time.
pub trait StateProvider: Send + Sync {
    /// State vector `[x, y, z, vx, vy, vz]` in km, km/s at the given epoch
    /// (ET seconds past J2000).
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]>;

    /// Position only — default extracts from [`state_at`](Self::state_at).
    fn position_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 3]> {
        let s = self.state_at(epoch_et, ctx)?;
        Ok([s[0], s[1], s[2]])
    }

    /// Time bounds `(start_et, end_et)` for which this provider is valid.
    ///
    /// Ephemeris-backed providers (celestial bodies, ground stations) return
    /// `(NEG_INFINITY, INFINITY)`.  Trajectory providers return the span of
    /// the underlying time series.
    fn time_bounds(&self) -> (f64, f64);
}

// ---------------------------------------------------------------------------
// SurfacePoint — the only NEW type
// ---------------------------------------------------------------------------

/// Arbitrary point on the surface of a celestial body.
///
/// Unlike `coverage::types::SurfacePoint` (a simple lat/lon pair for footprint
/// geometry), this struct carries the body identity needed to compute an
/// inertial state via SPICE rotation.
#[derive(Debug, Clone)]
pub struct SurfacePoint {
    pub lat_rad: f64,
    pub lon_rad: f64,
    pub alt_km: f64,
    pub body_name: String,
    pub body_radius_km: f64,
}

impl SurfacePoint {
    pub fn new(
        lat_deg: f64,
        lon_deg: f64,
        alt_km: f64,
        body_name: impl Into<String>,
        body_radius_km: f64,
    ) -> Self {
        Self {
            lat_rad: lat_deg.to_radians(),
            lon_rad: lon_deg.to_radians(),
            alt_km,
            body_name: body_name.into(),
            body_radius_km,
        }
    }
}

// ---------------------------------------------------------------------------
// Shared helper: body-fixed geodetic → J2000 state
// ---------------------------------------------------------------------------

/// Compute the J2000 state of a point fixed on a rotating body.
///
/// Routes through the frame orientation tree (`axes_rotation_to_j2000`) rather
/// than calling SPICE directly — same code path as all other frame conversions.
/// The body-fixed velocity is zero; the `FrameTransform` rotation rate produces
/// the J2000 velocity from body rotation.
fn body_fixed_point_state(
    lat_rad: f64,
    lon_rad: f64,
    alt_km: f64,
    body_name: &str,
    body_radius_km: f64,
    epoch_et: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<[f64; 6]> {
    let ecef = geodetic_to_ecef_spherical(lat_rad, lon_rad, alt_km, body_radius_km);

    let transform = axes_rotation_to_j2000(
        &FrameAxes::BodyFixed(body_name.to_string()),
        epoch_et,
        ctx,
        None,
    )?;

    // Body-fixed state: position = ecef, velocity = 0 (rotation handled by transform)
    Ok(transform.apply(&[ecef[0], ecef[1], ecef[2], 0.0, 0.0, 0.0]))
}

fn trajectory_query_time(trajectory: &Trajectory, epoch_et: f64) -> f64 {
    trajectory
        .metadata()
        .epoch_et
        .map(|trajectory_epoch| epoch_et - trajectory_epoch)
        .unwrap_or(epoch_et)
}

// ---------------------------------------------------------------------------
// Impl: Trajectory
// ---------------------------------------------------------------------------

/// [`Trajectory`] implements [`StateProvider`] by delegating point queries to
/// native-core interpolation.
///
/// # Out-of-bounds behavior
///
/// Epochs before the first trajectory knot are clamped to the first state.
/// Epochs after the last trajectory knot are clamped to the last state.
/// This matches [`Trajectory::sample_at`] and is explicit native-core policy.
impl StateProvider for Trajectory {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let query_time = trajectory_query_time(self, epoch_et);
        let sampled = self.sample_at(&[query_time])?;
        let state = sampled.typed_state_at_index(0)?;
        let (position, velocity) = state.translational_components()?;
        self.normalize_translational_state_to_inertial_axes(
            [
                position[0],
                position[1],
                position[2],
                velocity[0],
                velocity[1],
                velocity[2],
            ],
            epoch_et,
            InertialAxes::J2000,
            ctx,
        )
    }

    fn time_bounds(&self) -> (f64, f64) {
        let t = self.times();
        match self.metadata().epoch_et {
            Some(epoch_et) => (epoch_et + t[0], epoch_et + t[t.len() - 1]),
            None => (t[0], t[t.len() - 1]),
        }
    }
}

// ---------------------------------------------------------------------------
// Impl: GroundStationSpec
// ---------------------------------------------------------------------------

impl StateProvider for GroundStationSpec {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        body_fixed_point_state(
            self.lat_rad,
            self.lon_rad,
            self.alt_km,
            &self.body_name,
            self.body_radius_km,
            epoch_et,
            ctx,
        )
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

// ---------------------------------------------------------------------------
// Impl: CelestialBody
// ---------------------------------------------------------------------------

impl StateProvider for CelestialBody {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let sun = ctx
            .bodies()
            .get("sun")
            .ok_or_else(|| LeibnizError::validation("sun not found in body registry"))?;
        CelestialBody::state_at(self, epoch_et, sun, "J2000", ctx)
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

// ---------------------------------------------------------------------------
// Impl: SurfacePoint
// ---------------------------------------------------------------------------

impl StateProvider for SurfacePoint {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        body_fixed_point_state(
            self.lat_rad,
            self.lon_rad,
            self.alt_km,
            &self.body_name,
            self.body_radius_km,
            epoch_et,
            ctx,
        )
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

// ---------------------------------------------------------------------------
// BatchedSurfacePoint — SurfacePoint with a precomputed rotation cache
// ---------------------------------------------------------------------------

/// [`SurfacePoint`] with a precomputed body-fixed → J2000 rotation cache on a
/// uniform time grid.
///
/// The body-fixed state of a surface point is the same for every cell on the
/// same body — only the rotation matrix depends on time.  Coverage grid analyses
/// query thousands of cells × tens-of-samples per cell, all hitting the same
/// uniform time grid; without caching, each query takes a SPICE lock and burns
/// ~1M sxform calls for a 90×180 globe at 30s sampling.
///
/// `BatchedSurfacePoint` consumes a rotation grid built upstream by a single
/// [`pxform_batch`](crate::environment::spice::SpiceBackend::pxform_batch) call.
/// `state_at` snaps the requested epoch to the nearest grid index when within
/// `step / 2`, otherwise falls back to a fresh SPICE rotation.  Velocity is
/// zeroed on the cached path (no constraint used by the grid path consumes
/// target velocity); the off-grid fallback returns the full sxform-derived
/// 6-vector for compatibility.
///
/// The rotation grid is shared across all cells via [`Arc`].
#[derive(Debug, Clone)]
pub struct BatchedSurfacePoint {
    pub lat_rad: f64,
    pub lon_rad: f64,
    pub alt_km: f64,
    pub body_name: String,
    pub body_radius_km: f64,
    /// Uniform time grid (ET seconds) the rotations are sampled at.
    /// `times[0]` and `step_s` define the index lookup.
    pub times: std::sync::Arc<Vec<f64>>,
    /// Sample step in seconds (matches the access search `sample_step_s`).
    pub step_s: f64,
    /// Body-fixed → J2000 rotation matrices, one per `times[i]`.
    pub rotations: std::sync::Arc<Vec<[[f64; 3]; 3]>>,
}

impl BatchedSurfacePoint {
    /// Build a new batched surface point with a precomputed rotation cache.
    pub fn new(
        lat_deg: f64,
        lon_deg: f64,
        alt_km: f64,
        body_name: impl Into<String>,
        body_radius_km: f64,
        times: std::sync::Arc<Vec<f64>>,
        step_s: f64,
        rotations: std::sync::Arc<Vec<[[f64; 3]; 3]>>,
    ) -> Self {
        Self {
            lat_rad: lat_deg.to_radians(),
            lon_rad: lon_deg.to_radians(),
            alt_km,
            body_name: body_name.into(),
            body_radius_km,
            times,
            step_s,
            rotations,
        }
    }

    /// Locate `epoch_et` on the uniform grid; return Some(idx) if within
    /// half a step of a grid sample.
    fn cache_index(&self, epoch_et: f64) -> Option<usize> {
        if self.times.is_empty() || self.step_s <= 0.0 {
            return None;
        }
        let raw = (epoch_et - self.times[0]) / self.step_s;
        if !raw.is_finite() {
            return None;
        }
        let idx = raw.round() as i64;
        if idx < 0 || (idx as usize) >= self.times.len() {
            return None;
        }
        let idx = idx as usize;
        if (epoch_et - self.times[idx]).abs() <= self.step_s * 0.5 + 1e-9 {
            Some(idx)
        } else {
            None
        }
    }
}

impl StateProvider for BatchedSurfacePoint {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let ecef = geodetic_to_ecef_spherical(
            self.lat_rad,
            self.lon_rad,
            self.alt_km,
            self.body_radius_km,
        );

        if let Some(idx) = self.cache_index(epoch_et) {
            let r = &self.rotations[idx];
            let pos = [
                r[0][0] * ecef[0] + r[0][1] * ecef[1] + r[0][2] * ecef[2],
                r[1][0] * ecef[0] + r[1][1] * ecef[1] + r[1][2] * ecef[2],
                r[2][0] * ecef[0] + r[2][1] * ecef[1] + r[2][2] * ecef[2],
            ];
            // Velocity intentionally zero on the cached path: no constraint
            // used by `compute_coverage_grid` (FOV / range / line-of-sight /
            // occlusion) reads target velocity.  The off-grid fallback below
            // returns the full sxform-derived 6-vector for any future caller.
            return Ok([pos[0], pos[1], pos[2], 0.0, 0.0, 0.0]);
        }

        body_fixed_point_state(
            self.lat_rad,
            self.lon_rad,
            self.alt_km,
            &self.body_name,
            self.body_radius_km,
            epoch_et,
            ctx,
        )
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::TrajectoryMetadata,
        },
        environment::{
            bodies::{BodyPhysicalData, BodyRegistry},
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType},
            spice::SpiceBackend,
        },
        runtime::{context::Context, errors::LeibnizResult},
    };

    /// Stub SPICE backend for tests that don't exercise ephemeris queries.
    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            unimplemented!()
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            unimplemented!()
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    struct EclipticToJ2000Spice;
    impl SpiceBackend for EclipticToJ2000Spice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            unimplemented!()
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, from: &str, to: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            match (from, to) {
                ("ECLIPJ2000", "J2000") => Ok([
                    [0.0, -1.0, 0.0, 0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, -1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                ]),
                ("J2000", "J2000") => Ok([
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                ]),
                _ => unimplemented!(),
            }
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    /// Build a minimal 2-point trajectory for testing.
    fn test_trajectory() -> Trajectory {
        // Two points: [1,0,0, 0,1,0] at t=0 and [0,1,0, -1,0,0] at t=100
        let times = vec![0.0, 100.0];
        let states = vec![
            1000.0, 0.0, 0.0, 0.0, 7.5, 0.0, // point 0
            0.0, 1000.0, 0.0, -7.5, 0.0, 0.0, // point 1
        ];
        let frame = Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: 2,
            rejected_steps: 0,
        };
        Trajectory::new(
            times,
            states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .unwrap()
    }

    fn trajectory_with_epoch(epoch_et: f64) -> Trajectory {
        let mut trajectory = test_trajectory();
        trajectory = trajectory.with_epoch_et(Some(epoch_et));
        trajectory
    }

    fn ecliptic_trajectory(epoch_et: f64) -> Trajectory {
        let times = vec![0.0, 100.0];
        let states = vec![
            1000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 0.0, 1000.0, 0.0, -7.5, 0.0, 0.0,
        ];
        let frame = Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::EclipJ2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et: Some(epoch_et),
            state_layout: StateLayout::Translational6,
            accepted_steps: 2,
            rejected_steps: 0,
        };
        Trajectory::new(
            times,
            states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .unwrap()
    }

    // --- Trajectory StateProvider ---

    #[test]
    fn trajectory_state_at_knot_point() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = test_trajectory();
        let s = StateProvider::state_at(&traj, 0.0, &ctx).unwrap();
        assert!((s[0] - 1000.0).abs() < 1e-10);
        assert!(s[1].abs() < 1e-10);
        assert!((s[4] - 7.5).abs() < 1e-10);
    }

    #[test]
    fn trajectory_state_at_midpoint() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = test_trajectory();
        let s = StateProvider::state_at(&traj, 50.0, &ctx).unwrap();
        // Linear interpolation midpoint: (1000+0)/2 = 500, (0+1000)/2 = 500
        assert!((s[0] - 500.0).abs() < 1e-6);
        assert!((s[1] - 500.0).abs() < 1e-6);
    }

    #[test]
    fn trajectory_state_at_uses_epoch_offset_for_et_queries() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = trajectory_with_epoch(1000.0);

        let s = StateProvider::state_at(&traj, 1050.0, &ctx).unwrap();

        assert!((s[0] - 500.0).abs() < 1e-6);
        assert!((s[1] - 500.0).abs() < 1e-6);
        assert!((s[3] + 3.75).abs() < 1e-6);
        assert!((s[4] - 3.75).abs() < 1e-6);
    }

    #[test]
    fn trajectory_state_at_before_time_bounds_clamps_to_first_state() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = test_trajectory();

        let s = StateProvider::state_at(&traj, -10.0, &ctx).unwrap();

        assert_eq!(s, [1000.0, 0.0, 0.0, 0.0, 7.5, 0.0]);
    }

    #[test]
    fn trajectory_state_at_after_time_bounds_clamps_to_last_state() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = test_trajectory();

        let s = StateProvider::state_at(&traj, 150.0, &ctx).unwrap();

        assert_eq!(s, [0.0, 1000.0, 0.0, -7.5, 0.0, 0.0]);
    }

    #[test]
    fn trajectory_state_at_normalizes_inertial_axes_to_j2000() {
        let spice = EclipticToJ2000Spice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = ecliptic_trajectory(0.0);

        let s = StateProvider::state_at(&traj, 0.0, &ctx).unwrap();

        assert_eq!(s, [0.0, 1000.0, 0.0, -7.5, 0.0, 0.0]);
    }

    #[test]
    fn trajectory_state_at_rejects_local_orbital_frames() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = Trajectory::new(
            vec![0.0, 100.0],
            vec![
                1000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 0.0, 1000.0, 0.0, -7.5, 0.0, 0.0,
            ],
            6,
            Frame::new(
                FrameOrigin::CentralBody("earth".into()),
                FrameAxes::LocalOrbital(LocalOrbitalType::Lvlh),
            ),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let err = StateProvider::state_at(&traj, 0.0, &ctx)
            .expect_err("local orbital trajectories should not masquerade as J2000 providers");

        assert!(err.to_string().contains("local orbital"));
    }

    #[test]
    fn trajectory_state_at_variational42_uses_base_translational_state() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let times = vec![0.0, 10.0];
        let mut state0 = vec![0.0; 42];
        state0[..36].copy_from_slice(&(1..=36).map(|value| value as f64).collect::<Vec<_>>());
        state0[36..42].copy_from_slice(&[7000.0, 10.0, 20.0, 1.0, 7.5, 0.5]);
        let mut state1 = vec![0.0; 42];
        state1[..36].copy_from_slice(&(101..=136).map(|value| value as f64).collect::<Vec<_>>());
        state1[36..42].copy_from_slice(&[7100.0, 11.0, 21.0, 1.5, 7.0, 0.25]);
        let mut states_flat = state0;
        states_flat.extend_from_slice(&state1);
        let traj = Trajectory::new(
            times,
            states_flat,
            42,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Variational42,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let s = StateProvider::state_at(&traj, 0.0, &ctx).unwrap();

        assert_eq!(s, [7000.0, 10.0, 20.0, 1.0, 7.5, 0.5]);
    }

    #[test]
    fn trajectory_state_at_rejects_arbitrary_layout_even_with_six_values() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = Trajectory::new_internal(
            vec![0.0, 10.0],
            vec![
                7000.0, 10.0, 20.0, 1.0, 7.5, 0.5, 7100.0, 11.0, 21.0, 1.5, 7.0, 0.25,
            ],
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Arbitrary,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let err = StateProvider::state_at(&traj, 0.0, &ctx)
            .expect_err("arbitrary layouts should not be treated as translational");

        assert!(err.to_string().contains("Arbitrary"));
    }

    #[test]
    fn trajectory_time_bounds() {
        let traj = test_trajectory();
        let (t0, t1) = traj.time_bounds();
        assert!((t0 - 0.0).abs() < 1e-12);
        assert!((t1 - 100.0).abs() < 1e-12);
    }

    #[test]
    fn trajectory_time_bounds_include_epoch_offset_when_present() {
        let traj = trajectory_with_epoch(1000.0);
        let (t0, t1) = traj.time_bounds();
        assert!((t0 - 1000.0).abs() < 1e-12);
        assert!((t1 - 1100.0).abs() < 1e-12);
    }

    #[test]
    fn trajectory_position_at_uses_default() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = test_trajectory();
        let p = traj.position_at(0.0, &ctx).unwrap();
        assert!((p[0] - 1000.0).abs() < 1e-10);
        assert!(p[1].abs() < 1e-10);
        assert!(p[2].abs() < 1e-10);
    }

    // --- SurfacePoint construction ---

    #[test]
    fn surface_point_new_converts_degrees() {
        let sp = SurfacePoint::new(45.0, 90.0, 0.0, "earth", 6378.137);
        assert!((sp.lat_rad - 45.0_f64.to_radians()).abs() < 1e-12);
        assert!((sp.lon_rad - 90.0_f64.to_radians()).abs() < 1e-12);
        assert_eq!(sp.body_name, "earth");
    }

    // --- GroundStationSpec time_bounds ---

    #[test]
    fn ground_station_time_bounds_infinite() {
        let gs = GroundStationSpec::new("test", 35.0, -117.0);
        let (t0, t1) = StateProvider::time_bounds(&gs);
        assert!(t0.is_infinite() && t0 < 0.0);
        assert!(t1.is_infinite() && t1 > 0.0);
    }

    // --- CelestialBody time_bounds ---

    #[test]
    fn celestial_body_time_bounds_infinite() {
        let body = CelestialBody {
            key: "test".into(),
            name: "Test".into(),
            naif_id: 399,
            mu_km3_s2: 398600.0,
            radius_km: 6378.0,
            physical: BodyPhysicalData::default(),
        };
        let (t0, t1) = StateProvider::time_bounds(&body);
        assert!(t0.is_infinite() && t0 < 0.0);
        assert!(t1.is_infinite() && t1 > 0.0);
    }

    // --- SurfacePoint time_bounds ---

    #[test]
    fn surface_point_time_bounds_infinite() {
        let sp = SurfacePoint::new(0.0, 0.0, 0.0, "earth", 6378.137);
        let (t0, t1) = sp.time_bounds();
        assert!(t0.is_infinite() && t0 < 0.0);
        assert!(t1.is_infinite() && t1 > 0.0);
    }

    // --- Trait object safety ---

    #[test]
    fn trait_is_object_safe() {
        // Verify StateProvider can be used as a trait object (required for PyO3 boundary)
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let traj = test_trajectory();
        let provider: &dyn StateProvider = &traj;
        let s = provider.state_at(0.0, &ctx).unwrap();
        assert!((s[0] - 1000.0).abs() < 1e-10);
    }

    // --- Send + Sync ---

    fn _assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn trajectory_is_send_sync() {
        _assert_send_sync::<Trajectory>();
    }

    #[test]
    fn ground_station_is_send_sync() {
        _assert_send_sync::<GroundStationSpec>();
    }

    #[test]
    fn celestial_body_is_send_sync() {
        _assert_send_sync::<CelestialBody>();
    }

    #[test]
    fn surface_point_is_send_sync() {
        _assert_send_sync::<SurfacePoint>();
    }
}
