//! Control-moment-gyro truth runtime (M6): single-gimbal CMG kinematics,
//! gimbal-rate realization, and the per-CMG torque / momentum terms
//! consumed by `ActuatorSuite::evaluate`.
//!
//! For CMG `j` with unit gimbal axis `g_j`, unit rotor axis at zero gimbal
//! angle `w_j` (validated unit and mutually orthogonal by
//! `mission::attitude::CmgSpec`), and gimbal angle `delta_j` (rad, stored in
//! the canonical flat-state gimbal block at `RigidBodyLayout::gimbal_offset`,
//! read only through `attitude/state.rs`):
//!
//! - spin direction     `s_j(delta) = w_j cos(delta) + (g_j x w_j) sin(delta)`
//! - transverse direction `t_j(delta) = d s_j / d delta
//!                        = -w_j sin(delta) + (g_j x w_j) cos(delta)`
//! - CMG internal momentum `h_cmg = sum_j h_rj s_j(delta_j)` (N*m*s, body)
//! - platform torque from gimbal motion
//!   `tau_cmg = -sum_j h_rj deltadot_j t_j(delta_j)`.
//!
//! FROZEN SIGN CONTRACT: `tau_cmg` is an INTERNAL torque — the total
//! inertial angular momentum is conserved through gimbal motion
//! (`d h_cmg/dt = sum_j h_rj deltadot_j t_j = -tau_cmg`). The SR steering
//! allocator (`adcs/allocation/cmg.rs`) cross-references this contract:
//! realizing a commanded platform torque `tau` solves `A deltadot = -tau`
//! with `A` the 3xM matrix of columns `h_rj t_j(delta_j)`.
//!
//! Gimbal-rate realization (shared with the allocator via
//! [`CmgRuntime::realized_gimbal_rate`]): the commanded rate (zero when
//! commands are `None`) is clamped symmetrically to
//! `+/- max_gimbal_rate_rad_s`; when `gimbal_limits_rad` is `Some((min,
//! max))`, a rate INTO a stop is zeroed when `delta_j` is at or beyond that
//! stop (`>=` / `<=`, exactly the wheel momentum-saturation rule in
//! `actuators/mod.rs`), while motion away from the stop stays allowed.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial, home `math/numerics/quaternion.rs`; SI rotational
//! units (rad, rad/s, N*m, N*m*s).

use crate::{
    math::numerics::math::{add3, cross3, scale3, sub3},
    mission::attitude::CmgSpec,
};

/// Precomputed per-CMG runtime data (from [`CmgSpec`]).
///
/// `transverse_axis_b_at_zero` caches `g x w` (the transverse direction at
/// zero gimbal angle), so the per-evaluation kinematics reduce to one
/// sin/cos pair plus scaled adds.
#[derive(Debug, Clone)]
pub(crate) struct CmgRuntime {
    /// Unit rotor spin axis at zero gimbal angle, body axes (`w_j`).
    wheel_axis_b_at_zero: [f64; 3],
    /// Precomputed `g_j x w_j` (unit by orthonormality of `g_j`, `w_j`).
    transverse_axis_b_at_zero: [f64; 3],
    /// Constant rotor angular momentum magnitude, N*m*s (`h_rj`).
    rotor_momentum_nms: f64,
    /// Symmetric gimbal rate limit, rad/s.
    max_gimbal_rate_rad_s: f64,
    /// Optional (min, max) gimbal angle stops, rad.
    gimbal_limits_rad: Option<(f64, f64)>,
}

impl CmgRuntime {
    /// Build the runtime from a (validated) spec.
    pub(crate) fn from_spec(spec: &CmgSpec) -> Self {
        Self {
            wheel_axis_b_at_zero: spec.wheel_axis_b_at_zero(),
            transverse_axis_b_at_zero: cross3(spec.gimbal_axis_b(), spec.wheel_axis_b_at_zero()),
            rotor_momentum_nms: spec.rotor_momentum_nms(),
            max_gimbal_rate_rad_s: spec.max_gimbal_rate_rad_s(),
            gimbal_limits_rad: spec.gimbal_limits_rad(),
        }
    }

    /// Constant rotor angular momentum magnitude, N*m*s.
    pub(crate) fn rotor_momentum_nms(&self) -> f64 {
        self.rotor_momentum_nms
    }

    /// Unit rotor spin direction at gimbal angle `delta_rad`:
    /// `s(delta) = w cos(delta) + (g x w) sin(delta)`.
    pub(crate) fn spin_direction_b(&self, delta_rad: f64) -> [f64; 3] {
        let (sin_d, cos_d) = delta_rad.sin_cos();
        add3(
            scale3(self.wheel_axis_b_at_zero, cos_d),
            scale3(self.transverse_axis_b_at_zero, sin_d),
        )
    }

    /// Unit transverse (output-torque) direction at gimbal angle
    /// `delta_rad`: `t(delta) = d s / d delta = -w sin(delta) +
    /// (g x w) cos(delta)`.
    pub(crate) fn transverse_direction_b(&self, delta_rad: f64) -> [f64; 3] {
        let (sin_d, cos_d) = delta_rad.sin_cos();
        sub3(
            scale3(self.transverse_axis_b_at_zero, cos_d),
            scale3(self.wheel_axis_b_at_zero, sin_d),
        )
    }

    /// Realized gimbal rate for a commanded rate at gimbal angle
    /// `delta_rad` (rad/s).
    ///
    /// The command is clamped symmetrically to `+/- max_gimbal_rate_rad_s`;
    /// with configured stops, a rate INTO a stop is zeroed when the angle
    /// is at or beyond that stop (`>=` / `<=` — the same at-or-beyond rule
    /// as the wheel momentum-saturation clamp in `actuators/mod.rs`, which
    /// also absorbs slight within-segment integration overshoot), while
    /// motion away from the stop stays allowed.
    pub(crate) fn realized_gimbal_rate(&self, commanded_rad_s: f64, delta_rad: f64) -> f64 {
        let mut rate =
            commanded_rad_s.clamp(-self.max_gimbal_rate_rad_s, self.max_gimbal_rate_rad_s);
        if let Some((min_rad, max_rad)) = self.gimbal_limits_rad
            && ((delta_rad >= max_rad && rate > 0.0) || (delta_rad <= min_rad && rate < 0.0))
        {
            rate = 0.0;
        }
        rate
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::math::{dot3, norm3, normalize3, rodrigues_rotation};

    /// Non-axis-aligned orthonormal (g, w) pair for the kinematics oracle.
    fn skew_cmg() -> CmgSpec {
        let g = normalize3([1.0, 2.0, -2.0]).expect("gimbal axis normalizes");
        // Any vector orthogonal to g: w = normalize(g x [0, 0, 1]).
        let w = normalize3(cross3(g, [0.0, 0.0, 1.0])).expect("wheel axis normalizes");
        CmgSpec::new("cmg-skew", g, w, 5.0, 1.5, None).expect("cmg spec builds")
    }

    /// (a) CMG kinematics closed form: `s(delta)` must equal the Rodrigues
    /// rotation of `w` about `g` by `delta` (absolute 1e-15), `t(delta)`
    /// must equal the Rodrigues rotation of `g x w` (the analytic
    /// derivative), `dot(s, t) <= 1e-15`, and both stay unit within 1e-15.
    #[test]
    fn cmg_kinematics_match_rodrigues_oracle() {
        let spec = skew_cmg();
        let runtime = CmgRuntime::from_spec(&spec);
        let g = spec.gimbal_axis_b();
        let w = spec.wheel_axis_b_at_zero();
        let gxw = cross3(g, w);

        for k in 0..48 {
            let delta = -6.0 + 0.25 * k as f64;
            let s = runtime.spin_direction_b(delta);
            let t = runtime.transverse_direction_b(delta);

            // Rodrigues oracle: rotate w (and its derivative direction
            // g x w) about the unit gimbal axis g by delta.
            let s_oracle = rodrigues_rotation(w, g, delta.cos(), delta.sin());
            let t_oracle = rodrigues_rotation(gxw, g, delta.cos(), delta.sin());
            for i in 0..3 {
                assert!(
                    (s[i] - s_oracle[i]).abs() <= 1.0e-15,
                    "delta {delta}: s[{i}] = {} vs oracle {} (> 1e-15)",
                    s[i],
                    s_oracle[i]
                );
                assert!(
                    (t[i] - t_oracle[i]).abs() <= 1.0e-15,
                    "delta {delta}: t[{i}] = {} vs oracle {} (> 1e-15)",
                    t[i],
                    t_oracle[i]
                );
            }

            // Orthogonality and unit norms.
            assert!(
                dot3(s, t).abs() <= 1.0e-15,
                "delta {delta}: |s . t| = {:e} > 1e-15",
                dot3(s, t).abs()
            );
            assert!(
                (norm3(s) - 1.0).abs() <= 1.0e-15,
                "delta {delta}: |s| off unit by {:e}",
                (norm3(s) - 1.0).abs()
            );
            assert!(
                (norm3(t) - 1.0).abs() <= 1.0e-15,
                "delta {delta}: |t| off unit by {:e}",
                (norm3(t) - 1.0).abs()
            );
        }
    }

    /// Gimbal-rate realization: symmetric clamp, at-or-beyond stop rule
    /// (rate INTO a stop zeroed, motion away allowed), no stops = clamp
    /// only.
    #[test]
    fn realized_gimbal_rate_clamps_and_respects_stops() {
        let g = [0.0, 0.0, 1.0];
        let w = [1.0, 0.0, 0.0];
        let limited = CmgRuntime::from_spec(
            &CmgSpec::new("cmg-lim", g, w, 5.0, 1.5, Some((-0.5, 0.5))).expect("spec builds"),
        );

        // Symmetric clamp: a 2x command realizes exactly the limit.
        assert_eq!(limited.realized_gimbal_rate(3.0, 0.0), 1.5);
        assert_eq!(limited.realized_gimbal_rate(-3.0, 0.0), -1.5);
        // In-range commands pass through bitwise.
        assert_eq!(limited.realized_gimbal_rate(0.7, 0.0), 0.7);

        // At the max stop: positive (into) zeroed, negative (away) allowed.
        assert_eq!(limited.realized_gimbal_rate(0.7, 0.5), 0.0);
        assert_eq!(limited.realized_gimbal_rate(-0.7, 0.5), -0.7);
        // Beyond the max stop (integration overshoot): same rule.
        assert_eq!(limited.realized_gimbal_rate(0.7, 0.5001), 0.0);
        // Symmetric at the min stop.
        assert_eq!(limited.realized_gimbal_rate(-0.7, -0.5), 0.0);
        assert_eq!(limited.realized_gimbal_rate(0.7, -0.5), 0.7);
        assert_eq!(limited.realized_gimbal_rate(-0.7, -0.5001), 0.0);

        // No configured stops: only the rate clamp applies.
        let free = CmgRuntime::from_spec(
            &CmgSpec::new("cmg-free", g, w, 5.0, 1.5, None).expect("spec builds"),
        );
        assert_eq!(free.realized_gimbal_rate(0.7, 100.0), 0.7);
        assert_eq!(free.realized_gimbal_rate(-3.0, -100.0), -1.5);
    }
}
