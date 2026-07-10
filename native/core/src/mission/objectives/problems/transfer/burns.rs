//! Tangential/Hohmann/bi-elliptic/plane change/escape burns.

use std::f64::consts::PI;

use super::{
    dla_rla,
    nbody::{coast_to_periapsis, propagate_coast},
    tangential_burn,
};
use crate::{
    dynamics::maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    math::numerics::math::{
        add3, cross3, dot3, join_state, norm3, normalize3, position, rodrigues_rotation, scale3,
        split_pos_vel, sub3,
    },
    mission::objectives::types::{PreparedPlanningContext, StepResult, TransferMetadata},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Tangential burn (vis-viva)
// ---------------------------------------------------------------------------

/// Single tangential burn to change SMA to a target value.
/// Uses vis-viva directly — no optimizer, no propagation, no element singularities.
pub(crate) fn solve_tangential_burn(
    ctx: &PreparedPlanningContext,
    target_sma: f64,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r_mag = norm3(r);
    let v_mag = norm3(v);

    if !r_mag.is_finite() || r_mag < 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "invalid radius: r={r:?}, r_mag={r_mag}"
        )));
    }
    if !v_mag.is_finite() {
        return Err(LeibnizError::validation(format!(
            "invalid velocity: v={v:?}, v_mag={v_mag}"
        )));
    }

    // vis-viva: v² = μ(2/r - 1/a)
    let v_needed_sq = ctx.mu() * (2.0 / r_mag - 1.0 / target_sma);
    if v_needed_sq < 0.0 {
        return Err(LeibnizError::validation(format!(
            "target SMA {target_sma:.1} km unreachable from r = {r_mag:.1} km (hyperbolic)"
        )));
    }
    let v_needed = v_needed_sq.sqrt();
    let dv_mag = v_needed - v_mag;

    let dv = tangential_burn(v, dv_mag)?;
    let burns = vec![ImpulsiveBurnSpec::with_frame(
        ctx.epoch,
        [dv_mag, 0.0, 0.0],
        BurnFrame::Vnb,
    )];

    let v_final = add3(v, dv);

    StepResult::from_impulsive_burns(
        format!("Tangential burn (target SMA = {target_sma:.1} km, Δv = {dv_mag:+.4} km/s)"),
        burns,
        join_state(r, v_final),
        ctx.epoch,
        None,
    )
}

/// Single burn to circularize at the current radius.
pub(crate) fn solve_circularize(ctx: &PreparedPlanningContext) -> LeibnizResult<StepResult> {
    let r = position(&ctx.state);
    let r_mag = norm3(r);
    // Target SMA = current radius (circular orbit at this altitude)
    solve_tangential_burn(ctx, r_mag)
}

// ---------------------------------------------------------------------------
// Hohmann
// ---------------------------------------------------------------------------

/// Solve a Hohmann transfer in the actual inertial frame.
///
/// Computes scalar delta-v magnitudes from vis-viva and applies them along the
/// actual velocity direction at each burn point.
pub(crate) fn solve_hohmann(
    ctx: &PreparedPlanningContext,
    target_radius: f64,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r1 = norm3(r);
    let v_actual = norm3(v);
    let r2 = target_radius;
    let mu = ctx.mu();

    if r1 <= 0.0 || r2 <= 0.0 {
        return Err(LeibnizError::validation("radii must be positive"));
    }

    let a_t = (r1 + r2) / 2.0;

    // Vis-viva: speed needed at r1 for the transfer orbit SMA
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_t)).sqrt();
    // Use ACTUAL velocity, not circular assumption (orbit may be elliptical)
    let dv1_mag = v_t1 - v_actual;

    let tof = PI * (a_t.powi(3) / mu).sqrt();

    // Burn 1: tangential at current state
    let dv1 = tangential_burn(v, dv1_mag)?;
    let burn1 = ImpulsiveBurnSpec::with_frame(ctx.epoch, [dv1_mag, 0.0, 0.0], BurnFrame::Vnb);

    // Propagate to burn 2 epoch (on the transfer orbit, so add dv1 first)
    let v_after_burn1 = add3(v, dv1);
    let (r2_actual, v2_pre) = propagate_coast(r, v_after_burn1, tof, ctx, ctx.epoch)?;

    // Burn 2: circularize at actual arrival radius using actual arrival speed
    let v_c2_actual = (mu / norm3(r2_actual)).sqrt();
    let dv2_mag = v_c2_actual - norm3(v2_pre);
    let dv2 = tangential_burn(v2_pre, dv2_mag)?;
    let burn2 = ImpulsiveBurnSpec::with_frame(ctx.epoch + tof, [dv2_mag, 0.0, 0.0], BurnFrame::Vnb);

    let burns = vec![burn1, burn2];
    let v_final = add3(v2_pre, dv2);

    StepResult::from_impulsive_burns(
        format!("Hohmann transfer to r = {target_radius:.1} km"),
        burns,
        join_state(r2_actual, v_final),
        ctx.epoch + tof,
        None,
    )
}

// ---------------------------------------------------------------------------
// Bi-elliptic
// ---------------------------------------------------------------------------

/// Solve a bi-elliptic transfer in the actual inertial frame.
pub fn solve_bielliptic(
    ctx: &PreparedPlanningContext,
    target_radius: f64,
    intermediate_radius: f64,
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let r1 = norm3(r);
    let v_actual = norm3(v);
    let r2 = target_radius;
    let r_b = intermediate_radius;
    let mu = ctx.mu();

    if r_b <= r1 || r_b <= r2 {
        return Err(LeibnizError::validation(
            "intermediate radius must exceed both initial and target",
        ));
    }

    let a_1 = (r1 + r_b) / 2.0;
    let a_2 = (r_b + r2) / 2.0;

    // Vis-viva: speed needed at r1 for the first transfer ellipse
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_1)).sqrt();

    let tof1 = PI * (a_1.powi(3) / mu).sqrt();
    let tof2 = PI * (a_2.powi(3) / mu).sqrt();

    // Burn 1: use actual velocity, not circular assumption
    let dv1_mag = v_t1 - v_actual;
    let dv1 = tangential_burn(v, dv1_mag)?;
    let burn1 = ImpulsiveBurnSpec::with_frame(ctx.epoch, [dv1_mag, 0.0, 0.0], BurnFrame::Vnb);

    // Propagate to burn 2
    let v_after1 = add3(v, dv1);
    let (r_at_b, v_at_b) = propagate_coast(r, v_after1, tof1, ctx, ctx.epoch)?;

    // Burn 2: transition from first to second transfer ellipse at actual state
    let v_t2_b = (mu * (2.0 / norm3(r_at_b) - 1.0 / a_2)).sqrt();
    let dv2_mag = v_t2_b - norm3(v_at_b);
    let dv2 = tangential_burn(v_at_b, dv2_mag)?;
    let burn2 =
        ImpulsiveBurnSpec::with_frame(ctx.epoch + tof1, [dv2_mag, 0.0, 0.0], BurnFrame::Vnb);

    // Propagate to burn 3
    let v_after2 = add3(v_at_b, dv2);
    let (r_at_r2, v_at_r2) = propagate_coast(r_at_b, v_after2, tof2, ctx, ctx.epoch + tof1)?;

    // Burn 3: circularize at actual arrival radius
    let v_c2_actual = (mu / norm3(r_at_r2)).sqrt();
    let dv3_mag = v_c2_actual - norm3(v_at_r2);
    let dv3 = tangential_burn(v_at_r2, dv3_mag)?;
    let burn3 =
        ImpulsiveBurnSpec::with_frame(ctx.epoch + tof1 + tof2, [dv3_mag, 0.0, 0.0], BurnFrame::Vnb);

    let v_final = add3(v_at_r2, dv3);

    let burns = vec![burn1, burn2, burn3];
    StepResult::from_impulsive_burns(
        format!("Bi-elliptic transfer to r = {target_radius:.1} km"),
        burns,
        join_state(r_at_r2, v_final),
        ctx.epoch + tof1 + tof2,
        None,
    )
}

// ---------------------------------------------------------------------------
// Plane change
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct OrbitalBasis {
    velocity_magnitude: f64,
    velocity_hat: [f64; 3],
    normal_hat: [f64; 3],
    binormal_hat: [f64; 3],
}

fn orbital_basis(
    position: [f64; 3],
    velocity: [f64; 3],
    operation: &str,
) -> LeibnizResult<OrbitalBasis> {
    let velocity_magnitude = norm3(velocity);
    if !velocity_magnitude.is_finite() || velocity_magnitude < 1.0e-15 {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a finite non-zero velocity"
        )));
    }
    let angular_momentum = cross3(position, velocity);
    let angular_momentum_magnitude = norm3(angular_momentum);
    if !angular_momentum_magnitude.is_finite() || angular_momentum_magnitude < 1.0e-15 {
        return Err(LeibnizError::validation(format!(
            "{operation} requires finite non-zero angular momentum"
        )));
    }
    let velocity_hat = scale3(velocity, 1.0 / velocity_magnitude);
    let normal_hat = scale3(angular_momentum, 1.0 / angular_momentum_magnitude);
    let binormal_hat = cross3(velocity_hat, normal_hat);
    Ok(OrbitalBasis {
        velocity_magnitude,
        velocity_hat,
        normal_hat,
        binormal_hat,
    })
}

// ---------------------------------------------------------------------------
// Full plane change (match orbital plane)
// ---------------------------------------------------------------------------

/// Analytical plane change to match a target orbital plane defined by its
/// normal vector.
///
/// Rotates the velocity vector so the resulting orbit normal aligns with the
/// target. Uses Rodrigues' rotation formula: v_new = R(k, θ) · v, where k is
/// the axis from the current to the target orbit normal and θ is the angle
/// between them.
///
/// `target_h_hat`: unit orbit-normal of the target plane.
pub fn solve_match_plane(
    ctx: &PreparedPlanningContext,
    target_h_hat: [f64; 3],
) -> LeibnizResult<StepResult> {
    let (r, v) = split_pos_vel(&ctx.state);
    let basis = orbital_basis(r, v, "plane match")?;
    let target_h_hat = normalize3(target_h_hat).ok_or_else(|| {
        LeibnizError::validation("target orbit normal must be finite and non-zero")
    })?;
    let radial_hat = normalize3(r)
        .ok_or_else(|| LeibnizError::validation("plane matching requires non-zero position"))?;
    if dot3(radial_hat, target_h_hat).abs() > 1.0e-9 {
        return Err(LeibnizError::validation(
            "plane-change burn must occur at the intersection of the current and target planes",
        ));
    }
    let v_mag = basis.velocity_magnitude;
    let h1 = basis.normal_hat;

    // Angle between the two planes
    let cos_theta = dot3(h1, target_h_hat).clamp(-1.0, 1.0);

    // If planes are already aligned, no burn needed
    if (1.0 - cos_theta.abs()) < 1.0e-12 {
        // Check if anti-parallel (180° plane change)
        if cos_theta < 0.0 {
            // Reversing velocity exactly reverses the orbit normal at the
            // current position without choosing an arbitrary rotation axis.
            let dv_mag = 2.0 * v_mag;
            let v_hat = scale3(v, 1.0 / v_mag);
            let dv = scale3(v_hat, -dv_mag);
            let v_final = add3(v, dv);
            return StepResult::from_impulsive_burns(
                "Plane change 180°".to_string(),
                vec![ImpulsiveBurnSpec::with_frame(
                    ctx.epoch,
                    [-dv_mag, 0.0, 0.0],
                    BurnFrame::Vnb,
                )],
                join_state(r, v_final),
                ctx.epoch,
                None,
            );
        }
        return StepResult::from_impulsive_burns(
            "Plane change (already aligned)".to_string(),
            vec![],
            ctx.state,
            ctx.epoch,
            None,
        );
    }

    let theta = cos_theta.acos();

    // Rotation axis: k = h1 × h2 (normalized)
    let k = normalize3(cross3(h1, target_h_hat))
        .ok_or_else(|| LeibnizError::validation("orbit normals are parallel"))?;

    let v_new = rodrigues_rotation(v, k, cos_theta, theta.sin());

    let dv = sub3(v_new, v);
    // Decompose dv into VNB components
    let dv_vnb = [
        dot3(dv, basis.velocity_hat),
        dot3(dv, basis.normal_hat),
        dot3(dv, basis.binormal_hat),
    ];

    StepResult::from_impulsive_burns(
        format!("Match orbital plane (Δθ = {:.2}°)", theta.to_degrees()),
        vec![ImpulsiveBurnSpec::with_frame(
            ctx.epoch,
            dv_vnb,
            BurnFrame::Vnb,
        )],
        join_state(r, v_new),
        ctx.epoch,
        None,
    )
}

// ---------------------------------------------------------------------------
// Escape
// ---------------------------------------------------------------------------

const ASYMPTOTE_GEOMETRY_TOLERANCE: f64 = 1.0e-8;

fn validate_asymptote_direction(direction: [f64; 3]) -> LeibnizResult<[f64; 3]> {
    if direction.iter().any(|component| !component.is_finite()) {
        return Err(LeibnizError::validation(
            "escape asymptote direction must be finite and non-zero",
        ));
    }
    normalize3(direction).ok_or_else(|| {
        LeibnizError::validation("escape asymptote direction must be finite and non-zero")
    })
}

fn requested_periapsis_velocity_direction(
    position_hat: [f64; 3],
    current_normal_hat: [f64; 3],
    requested_asymptote_hat: [f64; 3],
    eccentricity: f64,
) -> LeibnizResult<[f64; 3]> {
    let required_radial_projection = -1.0 / eccentricity;
    let actual_radial_projection = dot3(position_hat, requested_asymptote_hat);
    if (actual_radial_projection - required_radial_projection).abs() > ASYMPTOTE_GEOMETRY_TOLERANCE
    {
        return Err(LeibnizError::validation(format!(
            "requested escape asymptote is incompatible with the periapsis radius and C3: r_hat dot S_hat is {actual_radial_projection:.12}, expected {required_radial_projection:.12}"
        )));
    }

    let transverse_projection =
        (1.0 - required_radial_projection * required_radial_projection).sqrt();
    let target_normal_hat = if transverse_projection <= ASYMPTOTE_GEOMETRY_TOLERANCE {
        current_normal_hat
    } else {
        normalize3(cross3(position_hat, requested_asymptote_hat)).ok_or_else(|| {
            LeibnizError::validation("requested escape asymptote plane is undefined")
        })?
    };
    normalize3(cross3(target_normal_hat, position_hat)).ok_or_else(|| {
        LeibnizError::validation("requested escape periapsis velocity direction is undefined")
    })
}

/// Escape burn to achieve a target C3 (characteristic energy).
///
/// Coasts to periapsis before burning to exploit the Oberth effect. A supplied
/// `asymptote_direction` is the outbound v-infinity direction and must be
/// compatible with the requested C3 and fixed periapsis position. Without a
/// supplied direction, the explicit policy is a tangential burn in the
/// current orbit plane.
///
/// In n-body mode, the coast to periapsis uses event detection under multi-body
/// dynamics. The burn sizing (vis-viva) is the same in both modes.
pub fn solve_escape(
    ctx: &PreparedPlanningContext,
    c3: f64,
    asymptote_direction: Option<[f64; 3]>,
) -> LeibnizResult<StepResult> {
    if !c3.is_finite() || c3 < 0.0 {
        return Err(LeibnizError::validation(
            "escape C3 must be finite and nonnegative",
        ));
    }
    let requested_asymptote = asymptote_direction
        .map(validate_asymptote_direction)
        .transpose()?;
    let (r, v) = split_pos_vel(&ctx.state);
    let mu = ctx.mu();
    orbital_basis(r, v, "escape")?;

    // Check if already at periapsis (|r·v| < threshold).
    let rdot = dot3(r, v);
    let at_periapsis = rdot.abs() < 1.0e-8 * norm3(r);

    // Coast to periapsis for Oberth-optimal burn placement.
    let (r_peri, v_peri, dt_to_peri) = if at_periapsis {
        (r, v, 0.0)
    } else {
        coast_to_periapsis(r, v, ctx)?
    };

    let peri_epoch = ctx.epoch + dt_to_peri;
    let r_peri_mag = norm3(r_peri);
    if !r_peri_mag.is_finite() || r_peri_mag < 1.0e-10 {
        return Err(LeibnizError::validation(
            "escape periapsis radius must be finite and non-zero",
        ));
    }
    let basis = orbital_basis(r_peri, v_peri, "escape periapsis")?;
    let normalized_radial_velocity = dot3(r_peri, v_peri) / (r_peri_mag * basis.velocity_magnitude);
    if !normalized_radial_velocity.is_finite()
        || normalized_radial_velocity.abs() > ASYMPTOTE_GEOMETRY_TOLERANCE
    {
        return Err(LeibnizError::validation(
            "escape burn requires a tangential periapsis velocity",
        ));
    }

    // Vis-viva: v² = 2μ/r + C3
    let v_needed_sq = 2.0 * mu / r_peri_mag + c3;
    if !v_needed_sq.is_finite() || v_needed_sq <= 0.0 {
        return Err(LeibnizError::validation(
            "escape periapsis speed is undefined for the requested state and C3",
        ));
    }

    let v_needed = v_needed_sq.sqrt();
    let dv_mag = v_needed - basis.velocity_magnitude;
    let eccentricity = 1.0 + r_peri_mag * c3 / mu;
    if !eccentricity.is_finite() || eccentricity < 1.0 {
        return Err(LeibnizError::validation(
            "escape hyperbola eccentricity is undefined for the requested state and C3",
        ));
    }

    let dv_inertial = if let Some(asymptote_hat) = requested_asymptote {
        let position_hat = scale3(r_peri, 1.0 / r_peri_mag);
        let target_velocity_hat = requested_periapsis_velocity_direction(
            position_hat,
            basis.normal_hat,
            asymptote_hat,
            eccentricity,
        )?;
        sub3(scale3(target_velocity_hat, v_needed), v_peri)
    } else {
        tangential_burn(v_peri, dv_mag)?
    };

    // Decompose into VNB components so that `burns` and `final_state` derive
    // from the same inertial delta-v vector.
    let dv_vnb = [
        dot3(dv_inertial, basis.velocity_hat),
        dot3(dv_inertial, basis.normal_hat),
        dot3(dv_inertial, basis.binormal_hat),
    ];

    // frame_origin/frame_body set by planner post-solve (planner.rs:117-121).
    let burns = vec![ImpulsiveBurnSpec::with_frame(
        peri_epoch,
        dv_vnb,
        BurnFrame::Vnb,
    )];
    let v_post = add3(v_peri, dv_inertial);

    // Build departure metadata.
    let v_inf_mag = c3.sqrt();
    let v_inf_dep = requested_asymptote.map(|direction| scale3(direction, v_inf_mag));
    let (dla, rla) = if let Some(v_inf) = v_inf_dep {
        dla_rla(v_inf)
    } else {
        (None, None)
    };

    StepResult::from_impulsive_burns(
        format!("Escape burn at periapsis (C3 = {c3:.2} km²/s²)"),
        burns,
        join_state(r_peri, v_post),
        peri_epoch,
        Some(TransferMetadata {
            c3_departure: Some(c3),
            v_inf_departure: v_inf_dep,
            dla,
            rla,
            e_departure: Some(eccentricity),
            ..Default::default()
        }),
    )
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            dynamics::{
                ModelSpec,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            integrators::{IntegratorConfig, IntegratorMethod},
        },
        mission::objectives::types::TimeWindow,
        runtime::units::GravitationalParameterKm3S2,
    };

    const TEST_MU: f64 = 4.282_837_362_069_91e4;

    fn plane_change_context(state: [f64; 6]) -> PreparedPlanningContext {
        let mu = GravitationalParameterKm3S2::new(TEST_MU)
            .expect("test gravitational parameter should be valid");
        let environment: Arc<dyn EnvironmentQuery> = Arc::new(ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu },
            None,
            Vec::new(),
            None,
            None,
            None,
        ));

        PreparedPlanningContext::new(
            state,
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 0,
                rtol: 1.0e-12,
                atol: 1.0e-14,
                max_step: 86_400.0,
                min_step: 1.0e-6,
                max_steps: 100_000,
            },
            TimeWindow::new(0.0, 86_400.0).expect("test planning window should be valid"),
            ModelSpec::TwoBody { mu },
            0.0,
            environment,
        )
        .expect("two-body plane-change context should be internally consistent")
    }

    fn assert_validation_without_maneuver(
        result: LeibnizResult<StepResult>,
        expected_message: &str,
    ) {
        match result {
            Err(LeibnizError::Validation(message)) => {
                assert_eq!(message, expected_message);
            }
            Err(error) => panic!("expected validation error without a maneuver, got {error}"),
            Ok(step) => panic!(
                "invalid plane-change state emitted {} maneuver(s)",
                step.plan.commands().len()
            ),
        }
    }

    #[test]
    fn plane_change_rejects_radial_state_instead_of_inventing_normal() {
        let context = plane_change_context([7_000.0, 0.0, 0.0, 1.0, 0.0, 0.0]);

        assert_validation_without_maneuver(
            solve_match_plane(&context, [0.0, 0.0, 1.0]),
            "plane match requires finite non-zero angular momentum",
        );
    }

    #[test]
    fn plane_change_rejects_zero_velocity_instead_of_emitting_maneuver() {
        let context = plane_change_context([7_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]);

        assert_validation_without_maneuver(
            solve_match_plane(&context, [0.0, 0.0, 1.0]),
            "plane match requires a finite non-zero velocity",
        );
    }
}
