use std::sync::LazyLock;

use crate::{
    environment::frames::{
        FrameBody, FrameBundle, FrameContext, frame::Frame,
        orientation::axes_rotation_to_j2000_batch, resolve_body_positions,
    },
    math::numerics::math::transpose3,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// 3x3 matrix where rows are the frame's x/y/z axes expressed in J2000.
pub type Basis3 = [[f64; 3]; 3];

pub(crate) mod body_fixed_rotating;
pub(crate) mod body_inertial;
pub(crate) mod body_orbital_rotating;
pub(crate) mod cr3bp_rotating;
mod interpolation;
pub(crate) mod local_orbital;
pub(crate) mod lvlh;
pub(crate) mod rtn;
pub(crate) mod sun_inertial;
pub(crate) mod vnb;

pub(crate) type FrameTransformResult = (FrameBundle, Option<Vec<Vec<f64>>>);

/// Trait for frame transformation engines. Each engine decides whether it
/// can handle the given frame combination and, if so, performs the transform.
pub(crate) trait FrameEngine: Send + Sync {
    /// Return `true` if this engine handles the given `(origin, axes)` pair.
    fn accepts(&self, frame: &Frame) -> bool;

    /// Execute the frame transform.
    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult>;

    /// Compute the per-sample basis (rows = frame axes expressed in J2000).
    ///
    /// Engines whose basis depends on the spacecraft trajectory (e.g.
    /// LocalOrbital frames) must error when the required trajectory data is
    /// absent rather than substitute defaults — silently producing an
    /// identity basis is a correctness hazard.
    ///
    /// The default implementation handles every frame whose orientation is a
    /// pure function of epoch (inertial, body-fixed, synodic): it dispatches
    /// through `axes_rotation_to_j2000_batch` with no spacecraft state.
    fn basis(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<Vec<Basis3>> {
        default_basis(ctx, frame, frame_ctx)
    }
}

/// Default basis computation used by every engine whose orientation does not
/// depend on spacecraft state. Local-orbital engines override this.
pub(crate) fn default_basis(
    ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<Vec<Basis3>> {
    let sample_times = resolved_sample_times(frame_ctx)?;
    let rotations = axes_rotation_to_j2000_batch(&frame.axes, &sample_times, ctx, None)?;
    Ok(rotations.into_iter().map(transpose3).collect())
}

/// Resolve the time grid the basis series is sampled on.
///
/// Prefers `frame_ctx.trajectory.sample_times` when present; falls back to
/// `[0..n_points)` derived from the body ephemeris length, matching the
/// historical behaviour of `frame_xyz_basis` for callers that pass no times.
pub(crate) fn resolved_sample_times(frame_ctx: &FrameContext<'_>) -> LeibnizResult<Vec<f64>> {
    let n_points = frame_ctx
        .body_ephemeris
        .bodies()
        .first()
        .map(|b| b.positions.len())
        .unwrap_or(0);

    if let Some(times) = frame_ctx.trajectory.sample_times {
        if !times.is_empty() && n_points != 0 && times.len() != n_points {
            return Err(LeibnizError::ValueError(format!(
                "sample_times length {} does not match ephemeris length {}",
                times.len(),
                n_points
            )));
        }
        Ok(times.to_vec())
    } else {
        Ok((0..n_points).map(|i| i as f64).collect())
    }
}

/// Registry of all frame engines, initialised once via `LazyLock`.
pub(crate) struct FrameEngineRegistry {
    engines: Vec<Box<dyn FrameEngine>>,
}

impl FrameEngineRegistry {
    pub(crate) fn new() -> Self {
        let mut reg = Self {
            engines: Vec::new(),
        };
        // Registration order = match priority. Specific before general.
        reg.engines.push(Box::new(sun_inertial::SunInertialEngine));
        reg.engines
            .push(Box::new(body_inertial::BodyInertialEngine));
        reg.engines
            .push(Box::new(cr3bp_rotating::Cr3bpRotatingEngine));
        reg.engines
            .push(Box::new(body_orbital_rotating::BodyOrbitalRotatingEngine));
        reg.engines
            .push(Box::new(body_fixed_rotating::BodyFixedRotatingEngine));
        reg.engines
            .push(Box::new(local_orbital::LocalOrbitalEngine));
        reg
    }

    pub(crate) fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        for engine in &self.engines {
            if engine.accepts(frame) {
                return engine.transform(ctx, frame, frame_ctx);
            }
        }
        Err(LeibnizError::validation(format!(
            "no frame engine accepts frame axes {:?}",
            frame.axes
        )))
    }

    pub(crate) fn basis(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<Vec<Basis3>> {
        for engine in &self.engines {
            if engine.accepts(frame) {
                return engine.basis(ctx, frame, frame_ctx);
            }
        }
        Err(LeibnizError::validation(format!(
            "no frame engine accepts frame axes {:?}",
            frame.axes
        )))
    }
}

static FRAME_ENGINES: LazyLock<FrameEngineRegistry> = LazyLock::new(FrameEngineRegistry::new);

pub(crate) fn transform_frame_data(
    ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    FRAME_ENGINES.transform(ctx, frame, frame_ctx)
}

pub(crate) fn frame_basis(
    ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<Vec<Basis3>> {
    FRAME_ENGINES.basis(ctx, frame, frame_ctx)
}

pub(crate) fn require_reference_positions<'a>(
    frame_name: &str,
    frame: &'a Frame,
    ctx: &'a FrameContext<'_>,
) -> LeibnizResult<(&'a str, &'a [[f64; 3]])> {
    let reference_body = frame.origin.body_name().ok_or_else(|| {
        LeibnizError::ValueError(format!("{frame_name} requires a reference body"))
    })?;
    let ref_positions =
        resolve_body_positions(ctx.body_ephemeris, reference_body).ok_or_else(|| {
            LeibnizError::ValueError(format!(
                "reference body '{}' not in cached data",
                reference_body
            ))
        })?;
    Ok((reference_body, ref_positions))
}

pub(crate) fn validate_body_length(
    label: &str,
    actual_len: usize,
    expected_len: usize,
) -> LeibnizResult<()> {
    if actual_len != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "{label} length {actual_len} does not match reference length {expected_len}"
        )));
    }
    Ok(())
}

pub(crate) fn clone_trajectory_states(states: Option<&[Vec<f64>]>) -> Option<Vec<Vec<f64>>> {
    states.map(|rows| rows.to_vec())
}

pub(crate) fn frame_body(name: &str, positions: Vec<[f64; 3]>) -> FrameBody {
    FrameBody {
        name: name.to_string(),
        positions,
        velocities: None,
    }
}

/// Resolve reference body velocities: prefer provided velocities from the
/// FrameBundle, fall back to finite-difference computation from positions.
pub(crate) fn resolve_reference_velocities(
    ctx: &FrameContext<'_>,
    reference_body: &str,
    ref_positions: &[[f64; 3]],
    sample_times: &[f64],
) -> Vec<[f64; 3]> {
    if let Some(vel) = ctx.body_ephemeris.body_velocities(reference_body) {
        vel.to_vec()
    } else {
        super::math::finite_difference_velocity(ref_positions, sample_times)
    }
}

pub(crate) fn transform_relative_frame<F>(
    ctx: &FrameContext<'_>,
    ref_positions: &[[f64; 3]],
    mut transform: F,
) -> LeibnizResult<FrameTransformResult>
where
    F: FnMut([f64; 3], [f64; 3]) -> [f64; 3],
{
    let n_points = ref_positions.len();
    let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
    for body in ctx.body_ephemeris.bodies() {
        let positions = body.positions.as_slice();
        validate_body_length(
            &format!("ephemeris body '{}'", body.name),
            positions.len(),
            n_points,
        )?;

        let out = positions
            .iter()
            .zip(ref_positions.iter().copied())
            .map(|(position, reference)| transform(*position, reference))
            .collect();
        transformed_ephem.push(frame_body(&body.name, out));
    }

    let transformed_states = ctx.trajectory.trajectory_states.map(|states: &[Vec<f64>]| {
        let n_traj = states.len();
        let traj_ref = (n_traj != n_points)
            .then(|| super::math::interpolate_ref_positions(ref_positions, n_traj));
        states
            .iter()
            .enumerate()
            .map(|(i, state)| {
                let mut new_state = state.clone();
                if new_state.len() >= 3 {
                    let reference = traj_ref
                        .as_ref()
                        .map(|values| values[i])
                        .unwrap_or_else(|| ref_positions[i]);
                    let out = transform([new_state[0], new_state[1], new_state[2]], reference);
                    new_state[0] = out[0];
                    new_state[1] = out[1];
                    new_state[2] = out[2];
                }
                new_state
            })
            .collect()
    });

    Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
}
