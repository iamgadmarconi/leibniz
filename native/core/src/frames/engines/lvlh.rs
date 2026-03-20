use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::frames::{
    FrameBundle, FrameContext, FrameParamValue, FrameSpec, finite_difference_rotation_rate,
    mul_mat3_vec3, resolve_trajectory_times,
};
use crate::interpolation::{lerp_mat3, lerp_vec3, precompute_brackets};
use crate::math::{add3, cross3, norm3, scale3, sub3};
use crate::spice::SpiceBackend;

use super::super::spec::{
    FrameCapabilities, FrameDescriptor, FrameId, expect_no_frame_params, normalize_body_name,
};
use super::{
    FrameTransformResult, frame_body, require_reference_positions, resolve_reference_velocities,
    validate_body_length,
};

pub(crate) const fn descriptor() -> FrameDescriptor {
    FrameDescriptor {
        id: FrameId::Lvlh,
        id_name: "lvlh",
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: false,
            ground_track: false,
            requires_time_context: true,
        },
        parse_spec,
        transform,
        flat_transform: None,
    }
}

fn parse_spec(
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::Lvlh, frame_params)?;
    Ok(FrameSpec::Lvlh {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

/// Compute RSW rotation matrix from relative position and velocity.
/// Rows are R (radial), S (along-track), W (cross-track) unit vectors.
fn rsw_basis_from_rv(r: [f64; 3], v: [f64; 3]) -> [[f64; 3]; 3] {
    let r_mag = norm3(r);
    if r_mag < 1e-15 || !r_mag.is_finite() {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let r_hat = scale3(r, 1.0 / r_mag);

    let h = cross3(r, v);
    let h_mag = norm3(h);
    if h_mag < 1e-15 || !h_mag.is_finite() {
        return [r_hat, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let w_hat = scale3(h, 1.0 / h_mag);
    let s_hat = cross3(w_hat, r_hat);

    [r_hat, s_hat, w_hat]
}

/// Compute RSW basis matrices at sample times by interpolating trajectory
/// states and computing the basis from relative position/velocity.
/// Returns `(rsw_matrices, spacecraft_positions_at_sample_times)`.
fn compute_rsw_at_sample_times(
    trajectory_states: &[Vec<f64>],
    traj_times: &[f64],
    ref_positions: &[[f64; 3]],
    ref_velocities: &[[f64; 3]],
    sample_times: &[f64],
) -> (Vec<[[f64; 3]; 3]>, Vec<[f64; 3]>) {
    let n_points = sample_times.len();
    let n_traj = trajectory_states.len();
    let brackets = precompute_brackets(traj_times, sample_times);
    let mut rsw_matrices = Vec::with_capacity(n_points);
    let mut sc_positions = Vec::with_capacity(n_points);

    for (i, &(lo, f)) in brackets.iter().enumerate() {
        let hi = (lo + 1).min(n_traj.saturating_sub(1));

        let pos_lo = [
            trajectory_states[lo][0],
            trajectory_states[lo][1],
            trajectory_states[lo][2],
        ];
        let pos_hi = [
            trajectory_states[hi][0],
            trajectory_states[hi][1],
            trajectory_states[hi][2],
        ];
        let traj_pos = lerp_vec3(&pos_lo, &pos_hi, f);

        let has_vel = trajectory_states[lo].len() >= 6 && trajectory_states[hi].len() >= 6;
        let traj_vel = if has_vel {
            let vel_lo = [
                trajectory_states[lo][3],
                trajectory_states[lo][4],
                trajectory_states[lo][5],
            ];
            let vel_hi = [
                trajectory_states[hi][3],
                trajectory_states[hi][4],
                trajectory_states[hi][5],
            ];
            lerp_vec3(&vel_lo, &vel_hi, f)
        } else {
            [0.0, 0.0, 0.0]
        };

        sc_positions.push(traj_pos);
        let rel_pos = sub3(traj_pos, ref_positions[i]);
        let rel_vel = sub3(traj_vel, ref_velocities[i]);
        rsw_matrices.push(rsw_basis_from_rv(rel_pos, rel_vel));
    }

    (rsw_matrices, sc_positions)
}

fn transform(
    _spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let sample_times = ctx
        .sample_times
        .ok_or_else(|| LeibnizError::ValueError("lvlh requires cached sample_times".into()))?;

    let trajectory_states = ctx.trajectory_states.ok_or_else(|| {
        LeibnizError::ValueError("lvlh requires trajectory_states to define the RSW basis".into())
    })?;

    let (reference_body, ref_positions) = require_reference_positions("lvlh", spec, ctx)?;
    let n_points = ref_positions.len();
    validate_body_length("sample_times", sample_times.len(), n_points)?;

    let ref_vel = resolve_reference_velocities(ctx, reference_body, ref_positions, sample_times);

    let n_traj = trajectory_states.len();
    let traj_times = resolve_trajectory_times(n_points, n_traj, sample_times, ctx.trajectory_times)
        .map_err(LeibnizError::ValueError)?;

    // Compute RSW basis + spacecraft inertial positions at sample times.
    let (sample_rsw, sc_positions) = compute_rsw_at_sample_times(
        trajectory_states,
        &traj_times,
        ref_positions,
        &ref_vel,
        sample_times,
    );

    // -----------------------------------------------------------------------
    // Spacecraft-centered LVLH: origin moves with the satellite.
    // Body ephemeris: RSW * (body_pos - sc_pos)
    // Trajectory:     RSW * (traj_pos - sc_pos)   (≈ [0,0,0] for the s/c)
    //
    // This means Earth physically orbits the spacecraft in the output,
    // so the 3D renderer's sidereal texture rotation produces the correct
    // apparent rotation without any JS-side frame-offset hack.
    // -----------------------------------------------------------------------

    let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
    for body in ctx.body_ephemeris.bodies() {
        let positions = body.positions.as_slice();
        validate_body_length(
            &format!("ephemeris body '{}'", body.name),
            positions.len(),
            n_points,
        )?;

        let mut out = vec![[0.0, 0.0, 0.0]; n_points];
        for i in 0..n_points {
            let rel = sub3(positions[i], sc_positions[i]);
            out[i] = mul_mat3_vec3(sample_rsw[i], rel);
        }
        transformed_ephem.push(frame_body(&body.name, out));
    }

    // Compute RSW rate (dRSW/dt) via finite differences for velocity transform
    let has_velocity_states = trajectory_states.iter().any(|s| s.len() >= 6);
    let rsw_rates = if has_velocity_states {
        Some(finite_difference_rotation_rate(&sample_rsw, sample_times))
    } else {
        None
    };

    // Transform trajectory states at trajectory times (also spacecraft-centered)
    let brackets_traj = precompute_brackets(sample_times, &traj_times);
    let mut out_states = Vec::with_capacity(n_traj);

    for (i, state) in trajectory_states.iter().enumerate() {
        if state.len() < 3 {
            out_states.push(state.clone());
            continue;
        }

        let (lo, f) = brackets_traj[i];
        let hi = (lo + 1).min(n_points.saturating_sub(1));

        // Relative to reference body (for RSW basis computation)
        let ref_pos_i = lerp_vec3(&ref_positions[lo], &ref_positions[hi], f);
        let rel_pos_ref = sub3([state[0], state[1], state[2]], ref_pos_i);

        let ref_vel_i = lerp_vec3(&ref_vel[lo], &ref_vel[hi], f);
        let rel_vel_for_basis = if state.len() >= 6 {
            sub3([state[3], state[4], state[5]], ref_vel_i)
        } else {
            [0.0, 0.0, 0.0]
        };
        let rsw = rsw_basis_from_rv(rel_pos_ref, rel_vel_for_basis);

        // Interpolate spacecraft position at this trajectory time for centering.
        // For the spacecraft's own trajectory this gives ≈ [0,0,0].
        let sc_pos_i = lerp_vec3(&sc_positions[lo], &sc_positions[hi], f);
        let rel_pos_sc = sub3([state[0], state[1], state[2]], sc_pos_i);
        let out_pos = mul_mat3_vec3(rsw, rel_pos_sc);

        if state.len() >= 6 {
            // Velocity relative to spacecraft (≈ 0 for the s/c itself)
            let sc_vel_lo = if trajectory_states[lo.min(n_traj - 1)].len() >= 6 {
                [
                    trajectory_states[lo.min(n_traj - 1)][3],
                    trajectory_states[lo.min(n_traj - 1)][4],
                    trajectory_states[lo.min(n_traj - 1)][5],
                ]
            } else {
                [0.0; 3]
            };
            let sc_vel_hi = if trajectory_states[hi.min(n_traj - 1)].len() >= 6 {
                [
                    trajectory_states[hi.min(n_traj - 1)][3],
                    trajectory_states[hi.min(n_traj - 1)][4],
                    trajectory_states[hi.min(n_traj - 1)][5],
                ]
            } else {
                [0.0; 3]
            };
            let sc_vel_i = lerp_vec3(&sc_vel_lo, &sc_vel_hi, f);
            let rel_vel_sc = sub3([state[3], state[4], state[5]], sc_vel_i);
            let rates = rsw_rates
                .as_ref()
                .ok_or_else(|| LeibnizError::Runtime("lvlh: rotation rates not computed".into()))?;
            let rdot = lerp_mat3(&rates[lo], &rates[hi], f);
            let out_vel = add3(
                mul_mat3_vec3(rdot, rel_pos_sc),
                mul_mat3_vec3(rsw, rel_vel_sc),
            );
            out_states.push(vec![
                out_pos[0], out_pos[1], out_pos[2], out_vel[0], out_vel[1], out_vel[2],
            ]);
        } else {
            out_states.push(vec![out_pos[0], out_pos[1], out_pos[2]]);
        }
    }

    Ok((FrameBundle::new(transformed_ephem)?, Some(out_states)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frames::{FrameBody, FrameBundle, FrameContext, FrameSpec};
    use std::collections::HashMap;
    use std::f64::consts::PI;

    const MU: f64 = 398_600.4418;

    /// Build a circular orbit in the x-y plane and verify spacecraft-centered
    /// LVLH output:
    /// 1. Trajectory maps to approximately [0, 0, 0] (spacecraft is the origin)
    /// 2. Earth appears at [-r, 0, 0] (radially below the spacecraft)
    /// 3. Earth position rotates in inertial coords as the orbit progresses,
    ///    visible through the changing LVLH coordinates of a distant body (Sun)
    #[test]
    fn lvlh_spacecraft_centered() {
        let r = 7000.0;
        let v = (MU / r).sqrt();
        let period = 2.0 * PI * (r.powi(3) / MU).sqrt();
        let n = 100;

        let mut states = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * period;
            let theta = v * t / r;
            times.push(t);
            states.push(vec![
                r * theta.cos(),
                r * theta.sin(),
                0.0,
                -v * theta.sin(),
                v * theta.cos(),
                0.0,
            ]);
        }

        // Earth at origin, Sun far along +x
        let sun_dist = 1.5e8;
        let earth_pos: Vec<[f64; 3]> = (0..n).map(|_| [0.0, 0.0, 0.0]).collect();
        let sun_pos: Vec<[f64; 3]> = (0..n).map(|_| [sun_dist, 0.0, 0.0]).collect();

        let bundle = FrameBundle::new(vec![
            FrameBody {
                name: "earth".into(),
                positions: earth_pos,
                velocities: None,
            },
            FrameBody {
                name: "sun".into(),
                positions: sun_pos,
                velocities: None,
            },
        ])
        .unwrap();

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory_states: Some(&states),
            sample_times: Some(&times),
            trajectory_times: Some(&times),
        };

        let spec = FrameSpec::parse("lvlh", "earth", &HashMap::new()).unwrap();
        let (result_bundle, result_states) = transform(None, &spec, &ctx).unwrap();

        // 1. Trajectory ≈ [0, 0, 0] — spacecraft is the origin
        let traj = result_states.unwrap();
        for (i, s) in traj.iter().enumerate() {
            assert!(
                s[0].abs() < 1.0 && s[1].abs() < 1.0 && s[2].abs() < 1.0,
                "traj[{i}] should be ~[0,0,0], got [{}, {}, {}]",
                s[0],
                s[1],
                s[2]
            );
        }

        // 2. Earth at [-r, 0, 0] — radially below spacecraft at all times
        let earth_lvlh = result_bundle
            .body_positions("earth")
            .expect("earth should exist");
        for (i, pos) in earth_lvlh.iter().enumerate() {
            assert!(
                (pos[0] - (-r)).abs() < 1.0,
                "earth[{i}] R should be ~{}, got {}",
                -r,
                pos[0]
            );
            assert!(
                pos[1].abs() < 1.0,
                "earth[{i}] S should be ~0, got {}",
                pos[1]
            );
        }

        // 3. Sun orbits the spacecraft in LVLH (distant body rotation)
        let sun_lvlh = result_bundle
            .body_positions("sun")
            .expect("sun should exist");
        let quarter = n / 4;
        let half = n / 2;

        // t=0: Sun at [sun_dist - r, 0, 0] (to the right of spacecraft)
        let sun_r0 = sun_dist - r;
        assert!(
            sun_lvlh[0][0] > sun_r0 * 0.9,
            "Sun at t=0 R component should be ~{sun_r0}, got {}",
            sun_lvlh[0][0]
        );

        // t=T/4: Sun mostly along -S
        assert!(
            sun_lvlh[quarter][1] < -sun_dist * 0.9,
            "Sun at t=T/4 should be along -S, got {:?}",
            sun_lvlh[quarter]
        );

        // t=T/2: Sun mostly along -R
        assert!(
            sun_lvlh[half][0] < -sun_dist * 0.9,
            "Sun at t=T/2 should be along -R, got {:?}",
            sun_lvlh[half]
        );
    }
}
