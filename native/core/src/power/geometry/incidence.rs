//! Incidence math single home (P4).
//!
//! FROZEN convention 9: incidence = max(0, dot of `R(q_bi)` applied to
//! the body-frame unit panel normal with the inertial sun direction).
//! Quaternions ONLY via `math/numerics/quaternion.rs` (scalar-first
//! Hamilton, body-to-inertial). The LVLH branch is the single home of
//! the `SolarArrayPointing::BodyFixedLvlh` incidence math —
//! `power/energy.rs` `solar_input_w` delegates its LVLH branch here
//! BIT-IDENTICALLY. Fully deterministic, no RNG.

use crate::{
    environment::frames::rsw_basis_from_rv,
    math::numerics::{
        math::{cross3, dot3, is_finite_vec3, norm3},
        quaternion::{Quat, quat_rotate},
    },
};

/// Per-sample geometry inputs for incidence evaluation.
#[derive(Debug, Clone, Copy)]
pub struct IncidenceGeometry {
    /// Unit spacecraft-to-sun direction, inertial J2000.
    pub sun_dir_i: [f64; 3],
    /// Spacecraft position minus occulting-body position, km.
    pub sc_pos_rel_body_km: [f64; 3],
    /// Spacecraft inertial velocity, km/s.
    pub sc_vel_i_km_s: [f64; 3],
}

/// Attitude-first incidence — this IS frozen convention 9:
/// `incidence = max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))`,
/// where `q_bi` is the scalar-first Hamilton BODY-TO-INERTIAL quaternion
/// (rotated through [`quat_rotate`], the single quaternion home) and
/// `sun_dir_i` is the unit spacecraft-to-sun direction in J2000.
///
/// Fail-soft hot-path contract (the mirror of
/// [`crate::power::solar_input_w`] — never panics, never returns NaN):
/// if any quaternion component or any component of `normal_b` /
/// `sun_dir_i` is non-finite, returns `0.0`.
pub fn attitude_incidence(q_bi: Quat, normal_b: [f64; 3], sun_dir_i: [f64; 3]) -> f64 {
    if !q_bi[0].is_finite()
        || !q_bi[1].is_finite()
        || !q_bi[2].is_finite()
        || !q_bi[3].is_finite()
        || !is_finite_vec3(normal_b)
        || !is_finite_vec3(sun_dir_i)
    {
        return 0.0;
    }
    let normal_i = quat_rotate(q_bi, normal_b);
    f64::max(0.0, dot3(normal_i, sun_dir_i))
}

/// LVLH-fixed-normal incidence (frozen M4 RSW triad: rows R radial,
/// S along-track, W orbit-normal) — the analytic fallback branch.
///
/// This is the VERBATIM relocation of the
/// `SolarArrayPointing::BodyFixedLvlh` branch of `solar_input_w`
/// (previously inlined in `power/energy.rs`), with identical float
/// operation order — the goldens (`comms_power_c7`, `comms_golden_c10`,
/// `comms_network_power_n4`) replay the delegated path bit-identically.
///
/// Fail-soft hot-path contract (never panics, never returns NaN):
/// - Non-finite input in any of the four vectors returns `0.0`. (Inside
///   `solar_input_w` the inputs were already finite-guarded upstream, so
///   this leading guard changes nothing for finite inputs and preserves
///   bit-identity.)
/// - Degenerate orbit geometry (radial or angular-momentum norm at most
///   `1e-12`) returns `0.0`, guarded FIRST per the
///   `adcs/guidance/modes.rs` idiom — `rsw_basis_from_rv` silently
///   returns identity on degenerate input, which would fabricate an
///   incidence.
pub fn lvlh_incidence(
    normal_lvlh: [f64; 3],
    sc_pos_rel_body_km: [f64; 3],
    sc_vel_i_km_s: [f64; 3],
    sun_dir_i: [f64; 3],
) -> f64 {
    // (a) Leading fail-soft guard (new relative to the inlined branch;
    // a no-op for finite inputs, so bit-identity is preserved).
    if !is_finite_vec3(normal_lvlh)
        || !is_finite_vec3(sc_pos_rel_body_km)
        || !is_finite_vec3(sc_vel_i_km_s)
        || !is_finite_vec3(sun_dir_i)
    {
        return 0.0;
    }
    // (b) Guard degenerate geometry FIRST (the adcs/guidance/modes.rs
    // idiom): `rsw_basis_from_rv` silently returns identity on
    // degenerate input, which would fabricate an incidence.
    if norm3(sc_pos_rel_body_km) <= 1e-12
        || norm3(cross3(sc_pos_rel_body_km, sc_vel_i_km_s)) <= 1e-12
    {
        return 0.0;
    }
    // (c) Rows are R (radial), S (along-track), W (orbit-normal) — the
    // frozen M4 LVLH triad.
    let [r_hat, s_hat, w_hat] = rsw_basis_from_rv(sc_pos_rel_body_km, sc_vel_i_km_s);
    // (d) LVLH normal into the inertial frame — the EXACT nine-term
    // expansion relocated verbatim from `solar_input_w` (frozen float
    // operation order).
    let normal_i = [
        normal_lvlh[0] * r_hat[0] + normal_lvlh[1] * s_hat[0] + normal_lvlh[2] * w_hat[0],
        normal_lvlh[0] * r_hat[1] + normal_lvlh[1] * s_hat[1] + normal_lvlh[2] * w_hat[1],
        normal_lvlh[0] * r_hat[2] + normal_lvlh[1] * s_hat[2] + normal_lvlh[2] * w_hat[2],
    ];
    // (e) Clamped incidence per frozen convention 9.
    f64::max(0.0, dot3(normal_i, sun_dir_i))
}
