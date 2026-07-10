/// Analytical utilities for the Circular Restricted Three-Body Problem.
///
/// All functions are purely analytical (no SPICE, no ephemeris) and operate
/// on the standard 6-D state vector `[x, y, z, vx, vy, vz]`.
///
/// Contents:
///
/// - **System parameters** — mass parameter μ, angular velocity.
/// - **Frame rotations** — synodic (rotating) ↔ inertial conversions.
/// - **Unit conversions** — SI ↔ nondimensional CR3BP units.
/// - **Energy / potential** — gravitational potential, effective potential,
///   Hamiltonian energy, Jacobi constant, and integration health checks.
///
/// For ephemeris-backed transforms (real body positions, variable θ(t))
/// see `crate::environment::frames::Cr3bpRotatingEngine`.
///
/// # References
/// Szebehely, V. (1967). *Theory of Orbits*. Academic Press.
use crate::{
    dynamics::dynamics::sampled::SampledSeries,
    math::numerics::math::{join_state, norm3, position, scale3, velocity},
    runtime::errors::{LeibnizError, LeibnizResult},
};
/// SI gravitational constant (m³ kg⁻¹ s⁻²). Used only when SI-unit
/// functions are called with physical masses and distances.
const G_SI: f64 = 6.674e-11;

// ---------------------------------------------------------------------------
// System parameters
// ---------------------------------------------------------------------------

/// Dimensionless mass parameter μ = m₂ / (m₁ + m₂).
#[inline]
pub fn get_mass_parameter(m1: f64, m2: f64) -> f64 {
    m2 / (m1 + m2)
}

/// Mean motion (angular velocity) of the binary system.
///
/// n = √(G (m₁+m₂) / d³)  [rad s⁻¹]
///
/// Pass SI masses (kg) and distance (m) to get rad/s.
#[inline]
pub fn get_angular_velocity(m1: f64, m2: f64, distance: f64) -> f64 {
    (G_SI * (m1 + m2) / (distance * distance * distance)).sqrt()
}

// ---------------------------------------------------------------------------
// Frame rotations (nondimensional)
// ---------------------------------------------------------------------------

/// Convert a state vector from the **synodic (rotating)** frame to the
/// **inertial** frame.
///
/// In the nondimensional CR3BP the rotating frame turns at unit angular
/// velocity, so at nondimensional time `t` the rotation angle is `θ = t`.
///
/// The forward rotation matrix is:
/// ```text
/// R(t) = [[cos t, -sin t, 0],
///          [sin t,  cos t, 0],
///          [0,      0,     1]]
/// ```
///
/// - Positions: `r_i = R(t) · r_r`
/// - Velocities: `v_i = R(t) · (v_r + Ω × r_r)`, where `Ω × [x,y,z] = [-y, x, 0]`
pub fn rotating_to_inertial(state: &[f64; 6], t: f64) -> [f64; 6] {
    let [x, y, z, vx, vy, vz] = *state;
    let ct = t.cos();
    let st = t.sin();

    // Position: r_i = R · r_r
    let px = ct * x - st * y;
    let py = st * x + ct * y;
    let pz = z;

    // Velocity: v_i = R · (v_r + Ω × r_r),  Ω × r_r = (-y, x, 0)
    // so v_r + Ω × r_r = [vx - y, vy + x, vz]
    let ax = vx - y;
    let ay = vy + x;
    let az = vz;

    let vel_x = ct * ax - st * ay;
    let vel_y = st * ax + ct * ay;
    let vel_z = az;

    [px, py, pz, vel_x, vel_y, vel_z]
}

/// Convert a state vector from the **inertial** frame to the **synodic
/// (rotating)** frame.
///
/// Inverse of [`rotating_to_inertial`].
///
/// - Positions: `r_r = R(t)ᵀ · r_i`
/// - Velocities: `v_r = R(t)ᵀ · (v_i − Ω × r_i)`, where `Ω × [x,y,z] = [-y, x, 0]`
///   (using the *inertial* coordinates x, y).
pub fn inertial_to_rotating(state: &[f64; 6], t: f64) -> [f64; 6] {
    let [x, y, z, vx, vy, vz] = *state;
    let ct = t.cos();
    let st = t.sin();

    // Position: r_r = Rᵀ · r_i
    let px = ct * x + st * y;
    let py = -st * x + ct * y;
    let pz = z;

    // Velocity: v_r = Rᵀ · (v_i − Ω × r_i),  Ω × r_i = (-y, x, 0)
    // v_i - Ω × r_i = [vx - (-y), vy - x, vz] = [vx + y, vy - x, vz]
    let ax = vx + y;
    let ay = vy - x;
    let az = vz;

    let vel_x = ct * ax + st * ay;
    let vel_y = -st * ax + ct * ay;
    let vel_z = az;

    [px, py, pz, vel_x, vel_y, vel_z]
}

// ---------------------------------------------------------------------------
// Unit conversions
// ---------------------------------------------------------------------------

/// Convert an SI state `[m, m/s]` to nondimensional CR3BP units.
///
/// Also returns the dimensionless mass parameter μ.
///
/// Nondimensionalisation:
/// - Length unit: `d` (primary-secondary distance)
/// - Time unit: `1/n` (mean motion period / 2π)
/// - Velocity unit: `d · n`
pub fn to_crtbp_units(state_si: &[f64; 6], m1: f64, m2: f64, distance: f64) -> ([f64; 6], f64) {
    let n = get_angular_velocity(m1, m2, distance);
    let mu = get_mass_parameter(m1, m2);
    let v_scale = distance * n;

    let pos = scale3(position(state_si), 1.0 / distance);
    let vel = scale3(velocity(state_si), 1.0 / v_scale);
    let state = join_state(pos, vel);
    (state, mu)
}

/// Convert a nondimensional CR3BP state to SI units `[m, m/s]`.
pub fn to_si_units(state: &[f64; 6], m1: f64, m2: f64, distance: f64) -> [f64; 6] {
    let n = get_angular_velocity(m1, m2, distance);
    let v_scale = distance * n;

    let pos = scale3(position(state), distance);
    let vel = scale3(velocity(state), v_scale);
    join_state(pos, vel)
}

/// Convert time from SI seconds to nondimensional CR3BP time units.
///
/// `t_dimless = t_si · n`
#[inline]
pub fn dimless_time(t_si: f64, m1: f64, m2: f64, distance: f64) -> f64 {
    t_si * get_angular_velocity(m1, m2, distance)
}

/// Convert nondimensional CR3BP time to SI seconds.
///
/// `t_si = t_dimless / n`
#[inline]
pub fn si_time(t_dimless: f64, m1: f64, m2: f64, distance: f64) -> f64 {
    t_dimless / get_angular_velocity(m1, m2, distance)
}

// ---------------------------------------------------------------------------
// Energy and potential functions
// ---------------------------------------------------------------------------

/// Distance from the test particle to the **primary** body.
///
/// The primary is located at `(-μ, 0, 0)` in the rotating frame.
/// r₁ = ‖(x + μ, y, z)‖
#[inline]
pub fn primary_distance(state: &[f64; 6], mu: f64) -> f64 {
    let [x, y, z] = position(state);
    norm3([x + mu, y, z])
}

/// Distance from the test particle to the **secondary** body.
///
/// The secondary is located at `(1 − μ, 0, 0)` in the rotating frame.
/// r₂ = ‖(x − (1−μ), y, z)‖
#[inline]
pub fn secondary_distance(state: &[f64; 6], mu: f64) -> f64 {
    let [x, y, z] = position(state);
    let mu1 = 1.0 - mu;
    norm3([x - mu1, y, z])
}

/// Gravitational potential energy of the test particle.
///
/// U = −(1−μ)/r₁ − μ/r₂ − ½ μ(1−μ)
#[inline]
pub fn gravitational_potential(state: &[f64; 6], mu: f64) -> f64 {
    let mu1 = 1.0 - mu;
    let r1 = primary_distance(state, mu);
    let r2 = secondary_distance(state, mu);
    -mu1 / r1 - mu / r2 - 0.5 * mu1 * mu
}

/// Effective potential in the rotating frame (gravitational + centrifugal).
///
/// U_eff = −½(x² + y² + z²) + U_grav
#[inline]
pub fn effective_potential(state: &[f64; 6], mu: f64) -> f64 {
    let [x, y, z] = position(state);
    -0.5 * (x * x + y * y + z * z) + gravitational_potential(state, mu)
}

/// Hamiltonian energy of a CR3BP state in nondimensional rotating-frame units.
///
/// E = ½(vx² + vy² + vz²) + U_eff
///
/// The Jacobi constant is C = −2E.
#[inline]
pub fn crtbp_energy(state: &[f64; 6], mu: f64) -> f64 {
    let [vx, vy, vz] = velocity(state);
    0.5 * (vx * vx + vy * vy + vz * vz) + effective_potential(state, mu)
}

/// Convert Hamiltonian energy to Jacobi constant: C = −2E.
#[inline]
pub fn energy_to_jacobi(energy: f64) -> f64 {
    -2.0 * energy
}

/// Convert Jacobi constant to Hamiltonian energy: E = −C/2.
#[inline]
pub fn jacobi_to_energy(c: f64) -> f64 {
    -c / 2.0
}

/// Convert a CR3BP trajectory from nondimensional rotating-frame coordinates
/// to dimensional barycentric inertial coordinates (km, km/s, seconds).
///
/// Each state is first rotated to the nondimensional inertial frame via
/// [`rotating_to_inertial`], then scaled by the system's characteristic
/// length and velocity.  Times are rescaled from nondimensional to seconds.
///
/// Returns `(dimensional_states, dimensional_times)`.
///
/// # Errors
///
/// Returns an error when the state/time counts differ, the series is empty,
/// non-finite, or not strictly time-ordered, a scale is not positive and
/// finite, or conversion overflows to a non-finite value.
pub fn dimensionalize_trajectory(
    states: &[[f64; 6]],
    times: &[f64],
    distance_km: f64,
    velocity_km_s: f64,
    time_scale_s: f64,
) -> LeibnizResult<(Vec<[f64; 6]>, Vec<f64>)> {
    validate_dimensionalization_scales(distance_km, velocity_km_s, time_scale_s)?;
    let series = SampledSeries::new(times.to_vec(), states.to_vec(), "CR3BP trajectory")?;
    let mut out_states = Vec::with_capacity(series.len());
    let mut out_times = Vec::with_capacity(series.len());

    for index in 0..series.len() {
        let state = series
            .samples()
            .get(index)
            .ok_or_else(|| LeibnizError::runtime("validated CR3BP state series lost a sample"))?;
        let t = *series
            .times()
            .get(index)
            .ok_or_else(|| LeibnizError::runtime("validated CR3BP time series lost a sample"))?;
        let inertial = rotating_to_inertial(state, t);
        let dimensional_state = [
            inertial[0] * distance_km,
            inertial[1] * distance_km,
            inertial[2] * distance_km,
            inertial[3] * velocity_km_s,
            inertial[4] * velocity_km_s,
            inertial[5] * velocity_km_s,
        ];
        let dimensional_time = t * time_scale_s;
        if dimensional_state.iter().any(|value| !value.is_finite()) || !dimensional_time.is_finite()
        {
            return Err(LeibnizError::runtime(format!(
                "CR3BP dimensionalization produced a non-finite sample at index {index}"
            )));
        }
        out_states.push(dimensional_state);
        out_times.push(dimensional_time);
    }

    Ok((out_states, out_times))
}

/// Convert a nondimensional CR3BP synodic trajectory to dimensional synodic
/// coordinates (km, km/s, seconds), preserving rotating-frame axes.
///
/// This is used when the target frame is still the CR3BP rotating frame. It
/// intentionally does not apply [`rotating_to_inertial`]; it only changes the
/// unit system.
///
/// # Errors
///
/// Returns an error when the state/time counts differ, the series is empty,
/// non-finite, or not strictly time-ordered, a scale is not positive and
/// finite, or conversion overflows to a non-finite value.
pub fn dimensionalize_synodic_trajectory(
    states: &[[f64; 6]],
    times: &[f64],
    distance_km: f64,
    velocity_km_s: f64,
    time_scale_s: f64,
) -> LeibnizResult<(Vec<[f64; 6]>, Vec<f64>)> {
    validate_dimensionalization_scales(distance_km, velocity_km_s, time_scale_s)?;
    let series = SampledSeries::new(times.to_vec(), states.to_vec(), "CR3BP synodic trajectory")?;
    let mut out_states = Vec::with_capacity(series.len());
    let mut out_times = Vec::with_capacity(series.len());

    for index in 0..series.len() {
        let state = series.samples().get(index).ok_or_else(|| {
            LeibnizError::runtime("validated CR3BP synodic state series lost a sample")
        })?;
        let t = *series.times().get(index).ok_or_else(|| {
            LeibnizError::runtime("validated CR3BP synodic time series lost a sample")
        })?;
        let dimensional_state = [
            state[0] * distance_km,
            state[1] * distance_km,
            state[2] * distance_km,
            state[3] * velocity_km_s,
            state[4] * velocity_km_s,
            state[5] * velocity_km_s,
        ];
        let dimensional_time = t * time_scale_s;
        if dimensional_state.iter().any(|value| !value.is_finite()) || !dimensional_time.is_finite()
        {
            return Err(LeibnizError::runtime(format!(
                "CR3BP synodic dimensionalization produced a non-finite sample at index {index}"
            )));
        }
        out_states.push(dimensional_state);
        out_times.push(dimensional_time);
    }

    Ok((out_states, out_times))
}

fn validate_dimensionalization_scales(
    distance_km: f64,
    velocity_km_s: f64,
    time_scale_s: f64,
) -> LeibnizResult<()> {
    for (label, value) in [
        ("distance_km", distance_km),
        ("velocity_km_s", velocity_km_s),
        ("time_scale_s", time_scale_s),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "CR3BP dimensionalization {label} must be finite and greater than zero"
            )));
        }
    }
    Ok(())
}

/// Maximum relative deviation of the Jacobi constant along a trajectory.
///
/// Computes C at every row of `states` and returns
/// `max_i |C_i − C_0| / |C_0|`.  For near-zero `|C_0| < 1e-14` the
/// absolute error is returned instead.  Used as a numerical integration
/// health check.
pub fn max_rel_energy_error(states: &[[f64; 6]], mu: f64) -> f64 {
    if states.is_empty() {
        return 0.0;
    }
    let c0 = energy_to_jacobi(crtbp_energy(&states[0], mu));
    let abs_c0 = c0.abs();

    states[1..].iter().fold(0.0_f64, |max_err, s| {
        let ci = energy_to_jacobi(crtbp_energy(s, mu));
        let err = if abs_c0 > 1e-14 {
            (ci - c0).abs() / abs_c0
        } else {
            (ci - c0).abs()
        };
        max_err.max(err)
    })
}
