use std::collections::HashMap;
use std::sync::LazyLock;

use crate::errors::{LeibnizError, LeibnizResult};

pub mod groundtrack;
pub mod spec;
pub use spec::{FrameId, FrameParamValue, FrameSpec, normalize_frame_type};

pub trait SpiceBackend {
    fn load_kernels(&self) -> LeibnizResult<()>;
    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String>;
    fn pxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]>;
    fn sxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]>;
}

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";
pub const FRAME_BODY_INERTIAL: &str = "body_inertial";
pub const FRAME_BODY_ORBITAL_ROTATING: &str = "body_orbital_rotating";
pub const FRAME_BODY_FIXED_ROTATING: &str = "body_fixed_rotating";
pub const FRAME_CR3BP_ROTATING: &str = "cr3bp_rotating";

#[derive(Clone, Debug, PartialEq)]
pub struct FrameBody {
    pub name: String,
    pub positions: Vec<[f64; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FrameBundle {
    bodies: Vec<FrameBody>,
    index_by_name: HashMap<String, usize>,
}

impl FrameBundle {
    pub fn new(bodies: Vec<FrameBody>) -> LeibnizResult<Self> {
        let mut index_by_name = HashMap::with_capacity(bodies.len());
        for (idx, body) in bodies.iter().enumerate() {
            let normalized = body.name.trim().to_ascii_lowercase();
            if normalized.is_empty() {
                return Err(LeibnizError::ValueError(
                    "frame bundle body names must be non-empty".into(),
                ));
            }
            if index_by_name.insert(normalized, idx).is_some() {
                return Err(LeibnizError::ValueError(format!(
                    "duplicate frame bundle body '{}'",
                    body.name
                )));
            }
        }
        Ok(Self {
            bodies,
            index_by_name,
        })
    }

    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    pub fn bodies(&self) -> &[FrameBody] {
        &self.bodies
    }

    pub fn body_names(&self) -> Vec<String> {
        self.bodies.iter().map(|body| body.name.clone()).collect()
    }

    pub fn body_positions(&self, body_name: &str) -> Option<&[[f64; 3]]> {
        let idx = *self.index_by_name.get(&body_name.to_ascii_lowercase())?;
        Some(self.bodies[idx].positions.as_slice())
    }
}

#[derive(Clone, Debug)]
pub struct FrameContext<'a> {
    pub body_ephemeris: &'a FrameBundle,
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub sample_times_et: Option<&'a [f64]>,
    pub trajectory_times_et: Option<&'a [f64]>,
}

#[derive(Clone, Debug)]
pub struct FrameResult {
    pub body_ephemeris: FrameBundle,
    pub trajectory_states: Option<Vec<Vec<f64>>>,
    pub ground_track_terminator: Option<groundtrack::GroundTrackTerminator>,
}

pub fn supported_frame_ids() -> Vec<&'static str> {
    FrameId::supported_ids()
}

pub(crate) fn resolve_body_positions<'a>(
    body_ephemeris: &'a FrameBundle,
    body_name: &str,
) -> Option<&'a [[f64; 3]]> {
    body_ephemeris.body_positions(body_name)
}

fn mul_mat3_vec3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

fn mul_mat6_vec6(m: [[f64; 6]; 6], v: [f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for i in 0..6 {
        out[i] = m[i][0] * v[0]
            + m[i][1] * v[1]
            + m[i][2] * v[2]
            + m[i][3] * v[3]
            + m[i][4] * v[4]
            + m[i][5] * v[5];
    }
    out
}

fn finite_difference_velocity(positions: &[[f64; 3]], times_et: &[f64]) -> Vec<[f64; 3]> {
    let n = positions.len();
    let mut out = vec![[0.0, 0.0, 0.0]; n];
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times_et[i1] - times_et[i0];
        if dt != 0.0 {
            out[i][0] = (positions[i1][0] - positions[i0][0]) / dt;
            out[i][1] = (positions[i1][1] - positions[i0][1]) / dt;
            out[i][2] = (positions[i1][2] - positions[i0][2]) / dt;
        }
    }
    out
}

fn interp_vectors(
    values: &[[f64; 3]],
    source_times_et: &[f64],
    target_times_et: &[f64],
) -> Vec<[f64; 3]> {
    if values.is_empty() || source_times_et.is_empty() {
        return vec![[0.0, 0.0, 0.0]; target_times_et.len()];
    }
    let mut out = vec![[0.0, 0.0, 0.0]; target_times_et.len()];
    for (i, &t) in target_times_et.iter().enumerate() {
        if t <= source_times_et[0] {
            out[i] = values[0];
            continue;
        }
        let last = source_times_et.len() - 1;
        if t >= source_times_et[last] {
            out[i] = values[last];
            continue;
        }

        let mut lo = 0usize;
        let mut hi = last;
        while hi - lo > 1 {
            let mid = (lo + hi) >> 1;
            if source_times_et[mid] <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t0 = source_times_et[lo];
        let t1 = source_times_et[hi];
        let f = if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) };
        out[i][0] = values[lo][0] * (1.0 - f) + values[hi][0] * f;
        out[i][1] = values[lo][1] * (1.0 - f) + values[hi][1] * f;
        out[i][2] = values[lo][2] * (1.0 - f) + values[hi][2] * f;
    }
    out
}

pub fn interpolate_ref_positions(ref_positions: &[[f64; 3]], n_traj: usize) -> Vec<[f64; 3]> {
    let n_ref = ref_positions.len();
    if n_traj == 0 {
        return Vec::new();
    }
    if n_ref == n_traj {
        return ref_positions.to_vec();
    }
    if n_ref == 0 {
        return vec![[0.0, 0.0, 0.0]; n_traj];
    }
    if n_ref == 1 {
        return vec![ref_positions[0]; n_traj];
    }
    let mut out = vec![[0.0, 0.0, 0.0]; n_traj];
    let denom = (n_traj - 1).max(1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let frac = (i as f64) * ((n_ref - 1) as f64) / denom;
        let lo = (frac.floor() as usize).min(n_ref - 2);
        let f = frac - (lo as f64);
        slot[0] = ref_positions[lo][0] * (1.0 - f) + ref_positions[lo + 1][0] * f;
        slot[1] = ref_positions[lo][1] * (1.0 - f) + ref_positions[lo + 1][1] * f;
        slot[2] = ref_positions[lo][2] * (1.0 - f) + ref_positions[lo + 1][2] * f;
    }
    out
}

fn resolve_trajectory_times_et(
    n_points: usize,
    n_traj: usize,
    sample_times_et: &[f64],
    trajectory_times_et: Option<&[f64]>,
) -> Result<Vec<f64>, String> {
    if let Some(times) = trajectory_times_et {
        if times.len() != n_traj {
            return Err(format!(
                "trajectory_times_et length {} does not match trajectory_states length {}",
                times.len(),
                n_traj
            ));
        }
        return Ok(times.to_vec());
    }
    if n_traj == n_points {
        return Ok(sample_times_et.to_vec());
    }
    if n_traj <= 1 {
        return Ok(vec![sample_times_et[0]]);
    }
    let start = sample_times_et[0];
    let end = sample_times_et[sample_times_et.len() - 1];
    let mut out = vec![0.0; n_traj];
    let denom = (n_traj - 1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let f = (i as f64) / denom;
        *slot = start * (1.0 - f) + end * f;
    }
    Ok(out)
}

pub fn body_inertial(positions: &[f64], ref_positions: &[f64], n_points: usize) -> Vec<f64> {
    let mut out = vec![0.0; n_points * 3];
    for i in 0..n_points {
        let base = i * 3;
        out[base] = positions[base] - ref_positions[base];
        out[base + 1] = positions[base + 1] - ref_positions[base + 1];
        out[base + 2] = positions[base + 2] - ref_positions[base + 2];
    }
    out
}

pub fn body_rotating(positions: &[f64], ref_positions: &[f64], n_points: usize) -> Vec<f64> {
    let mut out = vec![0.0; n_points * 3];
    for i in 0..n_points {
        let base = i * 3;
        let dx = positions[base] - ref_positions[base];
        let dy = positions[base + 1] - ref_positions[base + 1];
        let dz = positions[base + 2] - ref_positions[base + 2];

        let theta = -(ref_positions[base + 1].atan2(ref_positions[base]));
        let (sin_t, cos_t) = theta.sin_cos();

        out[base] = dx * cos_t - dy * sin_t;
        out[base + 1] = dx * sin_t + dy * cos_t;
        out[base + 2] = dz;
    }
    out
}

trait FrameEngine: Send + Sync {
    fn transform(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)>;
}

struct SunInertialEngine;
struct BodyInertialEngine;
struct BodyOrbitalRotatingEngine;
struct BodyFixedRotatingEngine;
struct Cr3bpRotatingEngine;

impl FrameEngine for SunInertialEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        _spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
        Ok((
            ctx.body_ephemeris.clone(),
            ctx.trajectory_states.map(|states| states.to_vec()),
        ))
    }
}

impl FrameEngine for BodyInertialEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
        let reference_body = spec.reference_body().ok_or_else(|| {
            LeibnizError::ValueError("body_inertial requires a reference body".into())
        })?;
        let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body)
            .ok_or_else(|| {
                LeibnizError::ValueError(format!(
                    "reference body '{}' not in cached data",
                    reference_body
                ))
            })?;
        let n_points = ref_positions.len();

        let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
        for body in ctx.body_ephemeris.bodies() {
            let name = &body.name;
            let positions = body.positions.as_slice();
            if positions.len() != n_points {
                return Err(LeibnizError::ValueError(format!(
                    "ephemeris body '{}' length {} does not match reference body length {}",
                    name,
                    positions.len(),
                    n_points
                )));
            }
            let mut out = vec![[0.0, 0.0, 0.0]; n_points];
            for i in 0..n_points {
                out[i][0] = positions[i][0] - ref_positions[i][0];
                out[i][1] = positions[i][1] - ref_positions[i][1];
                out[i][2] = positions[i][2] - ref_positions[i][2];
            }
            transformed_ephem.push(FrameBody {
                name: name.clone(),
                positions: out,
            });
        }

        let transformed_states = if let Some(states) = ctx.trajectory_states {
            let n_traj = states.len();
            let traj_ref = if n_traj == n_points {
                ref_positions.to_vec()
            } else {
                interpolate_ref_positions(ref_positions, n_traj)
            };
            let mut out_states = Vec::with_capacity(n_traj);
            for (i, s) in states.iter().enumerate() {
                let mut new_s = s.clone();
                if new_s.len() >= 3 {
                    new_s[0] -= traj_ref[i][0];
                    new_s[1] -= traj_ref[i][1];
                    new_s[2] -= traj_ref[i][2];
                }
                out_states.push(new_s);
            }
            Some(out_states)
        } else {
            None
        };

        Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
    }
}

impl FrameEngine for BodyOrbitalRotatingEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
        let reference_body = spec.reference_body().ok_or_else(|| {
            LeibnizError::ValueError("body_orbital_rotating requires a reference body".into())
        })?;
        let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body)
            .ok_or_else(|| {
                LeibnizError::ValueError(format!(
                    "reference body '{}' not in cached data",
                    reference_body
                ))
            })?;
        let n_points = ref_positions.len();

        let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
        for body in ctx.body_ephemeris.bodies() {
            let name = &body.name;
            let positions = body.positions.as_slice();
            if positions.len() != n_points {
                return Err(LeibnizError::ValueError(format!(
                    "ephemeris body '{}' length {} does not match reference body length {}",
                    name,
                    positions.len(),
                    n_points
                )));
            }
            let mut out = vec![[0.0, 0.0, 0.0]; n_points];
            for i in 0..n_points {
                let dx = positions[i][0] - ref_positions[i][0];
                let dy = positions[i][1] - ref_positions[i][1];
                let dz = positions[i][2] - ref_positions[i][2];
                let theta = -ref_positions[i][1].atan2(ref_positions[i][0]);
                let (sin_t, cos_t) = theta.sin_cos();
                out[i][0] = dx * cos_t - dy * sin_t;
                out[i][1] = dx * sin_t + dy * cos_t;
                out[i][2] = dz;
            }
            transformed_ephem.push(FrameBody {
                name: name.clone(),
                positions: out,
            });
        }

        let transformed_states = if let Some(states) = ctx.trajectory_states {
            let n_traj = states.len();
            let traj_ref = if n_traj == n_points {
                ref_positions.to_vec()
            } else {
                interpolate_ref_positions(ref_positions, n_traj)
            };
            let mut out_states = Vec::with_capacity(n_traj);
            for (i, s) in states.iter().enumerate() {
                let mut new_s = s.clone();
                if new_s.len() >= 3 {
                    let dx = new_s[0] - traj_ref[i][0];
                    let dy = new_s[1] - traj_ref[i][1];
                    let dz = new_s[2] - traj_ref[i][2];
                    let theta = -traj_ref[i][1].atan2(traj_ref[i][0]);
                    let (sin_t, cos_t) = theta.sin_cos();
                    new_s[0] = dx * cos_t - dy * sin_t;
                    new_s[1] = dx * sin_t + dy * cos_t;
                    new_s[2] = dz;
                }
                out_states.push(new_s);
            }
            Some(out_states)
        } else {
            None
        };

        Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
    }
}

impl FrameEngine for BodyFixedRotatingEngine {
    fn transform(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
        let sample_times = ctx.sample_times_et.ok_or_else(|| {
            LeibnizError::ValueError(
                "body_fixed_rotating requires cached sample_times_et; rerun simulation/ephemeris with time-context cache".into(),
            )
        })?;

        let reference_body = spec.reference_body().ok_or_else(|| {
            LeibnizError::ValueError("body_fixed_rotating requires a reference body".into())
        })?;
        let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body)
            .ok_or_else(|| {
                LeibnizError::ValueError(format!(
                    "reference body '{}' not in cached data",
                    reference_body
                ))
            })?;
        let n_points = ref_positions.len();
        if sample_times.len() != n_points {
            return Err(LeibnizError::ValueError(format!(
                "sample_times_et length {} does not match ephemeris length {}",
                sample_times.len(),
                n_points
            )));
        }

        let spice = spice.ok_or_else(|| {
            LeibnizError::Runtime("body_fixed_rotating requires a SPICE backend".into())
        })?;
        spice.load_kernels()?;
        let fixed_frame = spice.validate_body_fixed_frame(reference_body)?;

        let ref_vel = finite_difference_velocity(ref_positions, sample_times);
        let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
        for body in ctx.body_ephemeris.bodies() {
            let name = &body.name;
            let positions = body.positions.as_slice();
            if positions.len() != n_points {
                return Err(LeibnizError::ValueError(format!(
                    "ephemeris body '{}' length {} does not match reference body length {}",
                    name,
                    positions.len(),
                    n_points
                )));
            }
            let mut out = vec![[0.0, 0.0, 0.0]; n_points];
            for i in 0..n_points {
                let rel = [
                    positions[i][0] - ref_positions[i][0],
                    positions[i][1] - ref_positions[i][1],
                    positions[i][2] - ref_positions[i][2],
                ];
                let rot = spice.pxform("ECLIPJ2000", &fixed_frame, sample_times[i])?;
                out[i] = mul_mat3_vec3(rot, rel);
            }
            transformed_ephem.push(FrameBody {
                name: name.clone(),
                positions: out,
            });
        }

        let transformed_states = if let Some(states) = ctx.trajectory_states {
            let n_traj = states.len();
            let traj_times = resolve_trajectory_times_et(
                n_points,
                n_traj,
                sample_times,
                ctx.trajectory_times_et,
            )
            .map_err(LeibnizError::ValueError)?;
            let ref_pos_traj = interp_vectors(ref_positions, sample_times, &traj_times);
            let ref_vel_traj = interp_vectors(&ref_vel, sample_times, &traj_times);

            let mut out_states = Vec::with_capacity(n_traj);
            for (i, s) in states.iter().enumerate() {
                let mut new_s = s.clone();
                if new_s.len() < 3 {
                    out_states.push(new_s);
                    continue;
                }

                let rel_pos = [
                    new_s[0] - ref_pos_traj[i][0],
                    new_s[1] - ref_pos_traj[i][1],
                    new_s[2] - ref_pos_traj[i][2],
                ];
                if new_s.len() >= 6 {
                    let rel_vel = [
                        new_s[3] - ref_vel_traj[i][0],
                        new_s[4] - ref_vel_traj[i][1],
                        new_s[5] - ref_vel_traj[i][2],
                    ];
                    let rel_state = [
                        rel_pos[0], rel_pos[1], rel_pos[2], rel_vel[0], rel_vel[1], rel_vel[2],
                    ];
                    let xform = spice.sxform("ECLIPJ2000", &fixed_frame, traj_times[i])?;
                    let out_state = mul_mat6_vec6(xform, rel_state);
                    new_s[0] = out_state[0];
                    new_s[1] = out_state[1];
                    new_s[2] = out_state[2];
                    new_s[3] = out_state[3];
                    new_s[4] = out_state[4];
                    new_s[5] = out_state[5];
                } else {
                    let rot = spice.pxform("ECLIPJ2000", &fixed_frame, traj_times[i])?;
                    let out_pos = mul_mat3_vec3(rot, rel_pos);
                    new_s[0] = out_pos[0];
                    new_s[1] = out_pos[1];
                    new_s[2] = out_pos[2];
                }
                out_states.push(new_s);
            }
            Some(out_states)
        } else {
            None
        };

        Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
    }
}

fn unwrap_angles(angles: &[f64]) -> Vec<f64> {
    if angles.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(angles.len());
    out.push(angles[0]);
    for i in 1..angles.len() {
        let mut a = angles[i];
        let prev = out[i - 1];
        let mut da = a - prev;
        while da > std::f64::consts::PI {
            a -= 2.0 * std::f64::consts::PI;
            da = a - prev;
        }
        while da < -std::f64::consts::PI {
            a += 2.0 * std::f64::consts::PI;
            da = a - prev;
        }
        out.push(a);
    }
    out
}

fn finite_difference_rates(values: &[f64], times: &[f64]) -> Vec<f64> {
    let n = values.len();
    let mut out = vec![0.0; n];
    if n == 0 || times.len() != n {
        return out;
    }
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times[i1] - times[i0];
        if dt.is_finite() && dt != 0.0 {
            out[i] = (values[i1] - values[i0]) / dt;
        }
    }
    out
}

fn interp_scalars(values: &[f64], source_times: &[f64], target_times: &[f64]) -> Vec<f64> {
    if values.is_empty() || source_times.is_empty() {
        return vec![0.0; target_times.len()];
    }
    let mut out = vec![0.0; target_times.len()];
    for (i, &t) in target_times.iter().enumerate() {
        if t <= source_times[0] {
            out[i] = values[0];
            continue;
        }
        let last = source_times.len() - 1;
        if t >= source_times[last] {
            out[i] = values[last];
            continue;
        }
        let mut lo = 0usize;
        let mut hi = last;
        while hi - lo > 1 {
            let mid = (lo + hi) >> 1;
            if source_times[mid] <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t0 = source_times[lo];
        let t1 = source_times[hi];
        let f = if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) };
        out[i] = values[lo] * (1.0 - f) + values[hi] * f;
    }
    out
}

impl FrameEngine for Cr3bpRotatingEngine {
    fn transform(
        &self,
        _spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
    ) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
        if ctx.body_ephemeris.len() < 2 {
            return Err(LeibnizError::ValueError(
                "cr3bp_rotating requires at least two bodies in ephemeris".into(),
            ));
        }
        let (primary_name, secondary_name) = spec.cr3bp_bodies().ok_or_else(|| {
            LeibnizError::ValueError(
                "cr3bp_rotating requires explicit 'primary_body' and 'secondary_body'".into(),
            )
        })?;
        let primary_positions = resolve_body_positions(ctx.body_ephemeris, primary_name)
            .ok_or_else(|| {
                LeibnizError::ValueError("missing primary body ephemeris for cr3bp_rotating".into())
            })?;
        let secondary_positions = resolve_body_positions(ctx.body_ephemeris, secondary_name)
            .ok_or_else(|| {
                LeibnizError::ValueError(
                    "missing secondary body ephemeris for cr3bp_rotating".into(),
                )
            })?;
        let n_points = primary_positions.len();
        if secondary_positions.len() != n_points {
            return Err(LeibnizError::ValueError(
                "primary and secondary ephemeris lengths do not match".into(),
            ));
        }
        if n_points == 0 {
            return Ok((
                ctx.body_ephemeris.clone(),
                ctx.trajectory_states.map(|states| states.to_vec()),
            ));
        }

        let mut theta = vec![0.0; n_points];
        for i in 0..n_points {
            let dx = secondary_positions[i][0] - primary_positions[i][0];
            let dy = secondary_positions[i][1] - primary_positions[i][1];
            theta[i] = dy.atan2(dx);
        }
        let theta_unwrapped = unwrap_angles(&theta);

        let sample_times = ctx.sample_times_et.map_or_else(
            || (0..n_points).map(|i| i as f64).collect(),
            |times| times.to_vec(),
        );
        if sample_times.len() != n_points {
            return Err(LeibnizError::ValueError(format!(
                "sample_times_et length {} does not match ephemeris length {}",
                sample_times.len(),
                n_points
            )));
        }
        let omega = finite_difference_rates(&theta_unwrapped, &sample_times);

        let mut transformed_ephem = Vec::with_capacity(ctx.body_ephemeris.len());
        for body in ctx.body_ephemeris.bodies() {
            let name = &body.name;
            let positions = body.positions.as_slice();
            if positions.len() != n_points {
                return Err(LeibnizError::ValueError(format!(
                    "ephemeris body '{}' length {} does not match reference length {}",
                    name,
                    positions.len(),
                    n_points
                )));
            }
            let mut out = vec![[0.0, 0.0, 0.0]; n_points];
            for i in 0..n_points {
                let c = theta[i].cos();
                let s = theta[i].sin();
                out[i][0] = c * positions[i][0] + s * positions[i][1];
                out[i][1] = -s * positions[i][0] + c * positions[i][1];
                out[i][2] = positions[i][2];
            }
            transformed_ephem.push(FrameBody {
                name: name.clone(),
                positions: out,
            });
        }

        let transformed_states = if let Some(states) = ctx.trajectory_states {
            let n_traj = states.len();
            let traj_times = if let Some(times) = ctx.trajectory_times_et {
                if times.len() != n_traj {
                    return Err(LeibnizError::ValueError(format!(
                        "trajectory_times_et length {} does not match trajectory length {}",
                        times.len(),
                        n_traj
                    )));
                }
                times.to_vec()
            } else if n_traj == n_points {
                sample_times.clone()
            } else if n_traj > 1 {
                let t0 = sample_times[0];
                let tf = sample_times[n_points - 1];
                let denom = (n_traj - 1) as f64;
                (0..n_traj)
                    .map(|i| t0 * (1.0 - (i as f64) / denom) + tf * ((i as f64) / denom))
                    .collect()
            } else {
                vec![sample_times[0]]
            };

            let theta_traj = interp_scalars(&theta, &sample_times, &traj_times);
            let omega_traj = interp_scalars(&omega, &sample_times, &traj_times);

            let mut out_states = Vec::with_capacity(n_traj);
            for (i, s) in states.iter().enumerate() {
                let mut new_s = s.clone();
                if new_s.len() >= 3 {
                    let c = theta_traj[i].cos();
                    let sin_t = theta_traj[i].sin();
                    let x = new_s[0];
                    let y = new_s[1];
                    let z = new_s[2];
                    let xr = c * x + sin_t * y;
                    let yr = -sin_t * x + c * y;
                    new_s[0] = xr;
                    new_s[1] = yr;
                    new_s[2] = z;
                }
                if new_s.len() >= 6 {
                    let c = theta_traj[i].cos();
                    let sin_t = theta_traj[i].sin();
                    let x = s[0];
                    let y = s[1];
                    let vx = s[3];
                    let vy = s[4];
                    let vz = s[5];
                    let oxr_x = -omega_traj[i] * y;
                    let oxr_y = omega_traj[i] * x;
                    let u = vx - oxr_x;
                    let v = vy - oxr_y;
                    new_s[3] = c * u - sin_t * v;
                    new_s[4] = sin_t * u + c * v;
                    new_s[5] = vz;
                }
                out_states.push(new_s);
            }
            Some(out_states)
        } else {
            None
        };

        Ok((FrameBundle::new(transformed_ephem)?, transformed_states))
    }
}

pub struct FrameRegistry {
    engines: HashMap<&'static str, Box<dyn FrameEngine>>,
}

impl Default for FrameRegistry {
    fn default() -> Self {
        let mut engines: HashMap<&'static str, Box<dyn FrameEngine>> = HashMap::new();
        engines.insert(FRAME_SUN_INERTIAL, Box::new(SunInertialEngine));
        engines.insert(FRAME_BODY_INERTIAL, Box::new(BodyInertialEngine));
        engines.insert(
            FRAME_BODY_ORBITAL_ROTATING,
            Box::new(BodyOrbitalRotatingEngine),
        );
        engines.insert(FRAME_BODY_FIXED_ROTATING, Box::new(BodyFixedRotatingEngine));
        engines.insert(FRAME_CR3BP_ROTATING, Box::new(Cr3bpRotatingEngine));
        Self { engines }
    }
}

impl FrameRegistry {
    fn resolve(&self, frame_id: FrameId) -> Option<&dyn FrameEngine> {
        self.engines.get(frame_id.as_str()).map(|e| e.as_ref())
    }
}

pub fn execute_frame(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
    n_curve_points: usize,
) -> LeibnizResult<FrameResult> {
    let (body_ephemeris, trajectory_states) = transform_frame_data(spice, spec, ctx)?;
    let ground_track_terminator = trajectory_states.as_ref().and_then(|states| {
        compute_ground_track(&body_ephemeris, spec, states.len(), n_curve_points)
    });

    Ok(FrameResult {
        body_ephemeris,
        trajectory_states,
        ground_track_terminator,
    })
}

pub fn transform_frame_data(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
    static REGISTRY: LazyLock<FrameRegistry> = LazyLock::new(FrameRegistry::default);

    let frame_type = spec.frame_type();
    let engine = REGISTRY.resolve(spec.frame_id()).ok_or_else(|| {
        let supported = supported_frame_ids().join("|");
        LeibnizError::ValueError(format!(
            "unknown frame_type '{}', expected {}",
            frame_type, supported
        ))
    })?;

    engine.transform(spice, spec, ctx)
}

pub fn compute_ground_track(
    body_ephemeris: &FrameBundle,
    spec: &FrameSpec,
    n_times: usize,
    n_curve_points: usize,
) -> Option<groundtrack::GroundTrackTerminator> {
    if n_times == 0 {
        return None;
    }
    groundtrack::compute_ground_track_terminator(
        body_ephemeris,
        spec,
        n_times,
        n_curve_points,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("{}_fixed", body_name))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }
    }

    fn sample_ephemeris() -> FrameBundle {
        FrameBundle::new(vec![
            FrameBody {
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            },
            FrameBody {
                name: "sun".to_string(),
                positions: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            },
            FrameBody {
                name: "moon".to_string(),
                positions: vec![[2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
            },
        ])
        .expect("sample ephemeris should be valid")
    }

    #[test]
    fn execute_body_inertial_offsets_ephemeris_and_states() {
        let body_ephemeris = sample_ephemeris();
        let trajectory_states = vec![vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let spec = FrameSpec::parse("body_inertial", "earth", HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: Some(&trajectory_states),
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let result = execute_frame(None, &spec, &ctx, 16).expect("frame transform should work");
        assert_eq!(
            result
                .body_ephemeris
                .body_positions("moon")
                .expect("moon ephemeris should exist")[0],
            [1.0, 0.0, 0.0]
        );
        assert_eq!(
            result.trajectory_states.as_ref().unwrap()[0][0..3],
            [1.0, 0.0, 0.0]
        );
    }

    #[test]
    fn execute_body_orbital_rotating_rotates_into_reference_frame() {
        let body_ephemeris = sample_ephemeris();
        let spec = FrameSpec::parse("body_orbital_rotating", "earth", HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let result = execute_frame(None, &spec, &ctx, 16).expect("frame transform should work");
        let moon_positions = result
            .body_ephemeris
            .body_positions("moon")
            .expect("moon ephemeris should exist");
        assert!((moon_positions[1][0] - 1.0).abs() < 1e-12);
        assert!(moon_positions[1][1].abs() < 1e-12);
    }

    #[test]
    fn body_fixed_requires_time_context() {
        let body_ephemeris = sample_ephemeris();
        let spec = FrameSpec::parse("body_fixed_rotating", "earth", HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let err = execute_frame(Some(&MockSpice), &spec, &ctx, 16)
            .expect_err("missing time context should fail");
        assert!(err.to_string().contains("sample_times_et"));
    }

    #[test]
    fn cr3bp_rotating_uses_explicit_primary_and_secondary_bodies() {
        let body_ephemeris = FrameBundle::new(vec![
            FrameBody {
                name: "alpha".to_string(),
                positions: vec![[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            },
            FrameBody {
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            },
            FrameBody {
                name: "moon".to_string(),
                positions: vec![[2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
            },
        ])
        .expect("bundle should be valid");
        let spec = FrameSpec::parse(
            "cr3bp_rotating",
            "",
            HashMap::from([
                (
                    "primary_body".to_string(),
                    FrameParamValue::String("earth".to_string()),
                ),
                (
                    "secondary_body".to_string(),
                    FrameParamValue::String("moon".to_string()),
                ),
            ]),
        )
        .expect("cr3bp frame should parse");
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let result = execute_frame(None, &spec, &ctx, 16).expect("frame transform should work");
        let moon_positions = result
            .body_ephemeris
            .body_positions("moon")
            .expect("moon ephemeris should exist");
        assert!((moon_positions[1][0] - 2.0).abs() < 1e-12);
        assert!(moon_positions[1][1].abs() < 1e-12);
    }
}
