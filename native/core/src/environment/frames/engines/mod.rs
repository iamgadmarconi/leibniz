use std::sync::LazyLock;

use crate::{
    environment::{
        bodies::BodyRegistryKey,
        frames::{
            FrameContext, frame::Frame, orientation::axes_rotation_to_j2000_batch,
            resolve_body_positions,
        },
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

/// Strategy for computing the basis of one frame family.
pub(crate) trait FrameEngine: Send + Sync {
    /// Return `true` if this engine handles the given `(origin, axes)` pair.
    fn accepts(&self, frame: &Frame) -> bool;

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

/// Resolve the explicit time grid the basis series is sampled on.
pub(crate) fn resolved_sample_times(frame_ctx: &FrameContext<'_>) -> LeibnizResult<Vec<f64>> {
    let times = frame_ctx.trajectory.sample_times.ok_or_else(|| {
        LeibnizError::ValueError(
            "sample_times must be supplied explicitly with frame ephemeris".into(),
        )
    })?;
    super::math::validate_frame_epochs("sample_times", times, times.len())?;
    for body in frame_ctx.body_ephemeris.bodies() {
        validate_body_length(
            &format!("ephemeris body '{}' positions", body.name),
            body.positions.len(),
            times.len(),
        )?;
    }
    Ok(times.to_vec())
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
) -> LeibnizResult<(&'a BodyRegistryKey, &'a [[f64; 3]])> {
    let reference_body = frame.origin.body_key().ok_or_else(|| {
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

/// Resolve authoritative reference-body velocities from the frame bundle.
pub(crate) fn resolve_reference_velocities(
    ctx: &FrameContext<'_>,
    reference_body: &BodyRegistryKey,
    ref_positions: &[[f64; 3]],
    sample_times: &[f64],
) -> LeibnizResult<Vec<[f64; 3]>> {
    super::math::validate_frame_epochs("reference body epochs", sample_times, ref_positions.len())?;
    let velocities = ctx
        .body_ephemeris
        .body_velocities(reference_body)
        .ok_or_else(|| {
            LeibnizError::ValueError(format!(
                "reference body '{reference_body}' requires authoritative velocity samples"
            ))
        })?;
    validate_body_length(
        &format!("reference body '{reference_body}' velocities"),
        velocities.len(),
        ref_positions.len(),
    )?;
    // Sampling at the same epochs performs the shared finite-value validation
    // without inventing a derivative from positions.
    super::math::sample_vec3_series(
        "reference body velocities",
        velocities,
        sample_times,
        sample_times,
    )
}
