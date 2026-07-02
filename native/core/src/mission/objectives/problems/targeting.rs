/// Differential correction operators for n-body transfer targeting.
///
/// Two operators drive the Newton corrector from `correctors::newton`:
///
/// - [`TransferShootingOperator`]: position-matching single shooting (3×3 system).
/// - [`BPlaneTargetingOperator`]: B-plane targeting for hyperbolic arrivals (2×3 system).
///
/// Both use finite-difference Jacobians (no analytic STM required).
use crate::{
    dynamics::correctors::{
        operators::CorrectionOperator,
        types::{ConvergenceOptions, LineSearchOptions},
    },
    dynamics::dynamics::DynamicsModel,
    dynamics::events::SectionHit,
    dynamics::integrators::{self, IntegratorConfig},
    dynamics::propagation::EventOptions,
    dynamics::transfers::flyby::{bplane_frame, types::BPlane},
    math::numerics::math::{cross3, dot3, join_state, norm3, normalize3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Convergence defaults
// ---------------------------------------------------------------------------

/// Convergence options for transfer position-matching (1 km tolerance).
pub(crate) fn shooting_convergence() -> ConvergenceOptions {
    ConvergenceOptions {
        max_attempts: 30,
        tol: 1.0,             // 1 km position — GMAT/STK standard for preliminary design
        max_delta: Some(1.0), // 1 km/s per iteration
        fd_step: 1.0e-5,      // ~10 m/s perturbation — stable FD signal
    }
}

/// Line-search options for transfer correction.
pub(crate) fn shooting_line_search() -> LineSearchOptions {
    LineSearchOptions {
        enabled: true,
        alpha_reduction: 0.5,
        min_alpha: 1.0e-4,
        armijo_c: 0.1,
    }
}

/// Convergence options for B-plane targeting (1 km B-plane tolerance).
pub(crate) fn bplane_convergence() -> ConvergenceOptions {
    ConvergenceOptions {
        max_attempts: 20,
        tol: 1.0,             // 1 km B-plane
        max_delta: Some(0.5), // 500 m/s per iteration
        fd_step: 1.0e-5,      // ~10 m/s perturbation — consistent with shooting
    }
}

// ---------------------------------------------------------------------------
// B-plane computation from state vector
// ---------------------------------------------------------------------------

/// Compute B-plane coordinates from a body-relative hyperbolic state.
///
/// Given position `r` and velocity `v` (both body-centered inertial, km and
/// km/s) and the body gravitational parameter `mu` (km³/s²), returns the
/// B-plane projections (B·T, B·R) and the incoming v-infinity vector.
///
/// The formulation follows the GMAT/Kizner approach: the asymptote direction
/// is derived from the eccentricity and angular momentum vectors, then
/// projected onto the standard B-plane frame (ecliptic north reference).
pub(crate) fn bplane_from_state(
    r: [f64; 3],
    v: [f64; 3],
    mu: f64,
) -> LeibnizResult<(BPlane, [f64; 3])> {
    let r_mag = norm3(r);
    let v_mag = norm3(v);

    if r_mag < 1.0e-10 {
        return Err(LeibnizError::validation(
            "radius too small for B-plane computation",
        ));
    }

    // Specific orbital energy
    let energy = v_mag * v_mag / 2.0 - mu / r_mag;
    if energy <= 0.0 {
        return Err(LeibnizError::validation(
            "orbit is not hyperbolic (energy <= 0) for B-plane computation",
        ));
    }

    let v_inf = (2.0 * energy).sqrt();

    // Angular momentum
    let h = cross3(r, v);
    let h_mag = norm3(h);
    let h_hat = normalize3(h)
        .ok_or_else(|| LeibnizError::validation("zero angular momentum in B-plane computation"))?;

    // Eccentricity vector: e = (v × h)/μ − r̂
    let vxh = cross3(v, h);
    let r_hat = scale3(r, 1.0 / r_mag);
    let e_vec = [
        vxh[0] / mu - r_hat[0],
        vxh[1] / mu - r_hat[1],
        vxh[2] / mu - r_hat[2],
    ];
    let e = norm3(e_vec);

    if e < 1.0 + 1.0e-10 {
        return Err(LeibnizError::validation(format!(
            "eccentricity {e:.6} is not hyperbolic (must be > 1)"
        )));
    }

    let e_hat =
        normalize3(e_vec).ok_or_else(|| LeibnizError::validation("zero eccentricity vector"))?;

    // In-plane perpendicular: p̂ = ĥ × ê
    let p_hat = cross3(h_hat, e_hat);

    // Asymptote direction: S = ê cos(ν∞) + p̂ sin(ν∞)
    // where ν∞ = acos(−1/e) is the true anomaly at infinity.
    let cos_nu_inf = (-1.0 / e).clamp(-1.0, 1.0);
    let sin_nu_inf = (1.0 - cos_nu_inf * cos_nu_inf).max(0.0).sqrt();

    let s_hat = [
        e_hat[0] * cos_nu_inf + p_hat[0] * sin_nu_inf,
        e_hat[1] * cos_nu_inf + p_hat[1] * sin_nu_inf,
        e_hat[2] * cos_nu_inf + p_hat[2] * sin_nu_inf,
    ];

    // Incoming v∞ is opposite the outgoing asymptote
    let v_inf_in = scale3(s_hat, -v_inf);

    // B-plane frame from incoming v∞
    let (_, t_hat, r_hat_bp) = bplane_frame(v_inf_in)?;

    // B-vector: magnitude = |a| √(e² − 1), direction = (Ŝ × h) / |Ŝ × h|
    let a_abs = mu / (v_inf * v_inf);
    let b_mag = a_abs * (e * e - 1.0).max(0.0).sqrt();

    // B perpendicular to S in the orbital plane: B̂ = (Ŝ × ĥ) normalized,
    // then scaled. But we also need the sign: B points from the focus toward
    // the asymptote's closest-approach point. Using the cross product of the
    // *outgoing* asymptote with h gives the correct orientation.
    let sxh = cross3(s_hat, h);
    let sxh_hat = normalize3(sxh).ok_or_else(|| {
        LeibnizError::validation("S and h are parallel — degenerate B-plane geometry")
    })?;
    let b_vec = scale3(sxh_hat, b_mag);

    let b_t = dot3(b_vec, t_hat);
    let b_r = dot3(b_vec, r_hat_bp);
    let beta = b_r.atan2(b_t);

    // Cross-check: h_mag = r_p * v_p = |a| * v_inf * sqrt(e^2 - 1),
    // so b_mag should also equal h_mag / v_inf. Verify within tolerance.
    let b_mag_check = h_mag / v_inf;
    debug_assert!(
        (b_mag - b_mag_check).abs() < 1.0e-6 * b_mag.max(1.0),
        "B-magnitude inconsistency: {b_mag} vs {b_mag_check}"
    );

    Ok((
        BPlane {
            b_t,
            b_r,
            b_mag,
            beta,
        },
        v_inf_in,
    ))
}

// ---------------------------------------------------------------------------
// Transfer shooting operator (position matching)
// ---------------------------------------------------------------------------

/// Single-shooting differential corrector for heliocentric transfer arcs.
///
/// Free variables: departure velocity `[vx, vy, vz]` (3 components).
/// Constraints: arrival position error `[dx, dy, dz]` (3 components).
///
/// The Jacobian is computed by finite differences (no STM needed).
/// For a standard Earth–Mars transfer the corrector converges in 3–8 iterations.
pub(crate) struct TransferShootingOperator<'a> {
    /// Departure position (km), held fixed.
    pub r0: [f64; 3],
    /// Initial guess for departure velocity (km/s), from Lambert.
    pub v0_guess: [f64; 3],
    /// Target arrival position (km).
    pub r_target: [f64; 3],
    /// Time of flight (seconds).
    pub tof: f64,
    /// Dynamics model (two-body or n-body).
    pub model: &'a dyn DynamicsModel,
    /// Integrator configuration.
    pub integrator: IntegratorConfig,
}

impl CorrectionOperator for TransferShootingOperator<'_> {
    fn initial_guess(&self) -> Vec<f64> {
        self.v0_guess.to_vec()
    }

    fn residual(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
        let v0 = [params[0], params[1], params[2]];
        let y0 = join_state(self.r0, v0);

        let t_eval = [0.0, self.tof];
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| self.model.rhs(t, y, out);
        let result = integrators::dispatch(
            self.integrator,
            &mut rhs,
            &y0,
            &t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;

        let n = result.times.len();
        let dim = self.model.dim();
        let Some(last) = n.checked_sub(1) else {
            return Err(LeibnizError::runtime(
                "transfer shooting propagation returned no integration steps",
            ));
        };
        let idx = last * dim;
        let final_state = result.states_flat.get(idx..idx + 3).ok_or_else(|| {
            LeibnizError::runtime(
                "transfer shooting propagation state buffer is shorter than the reported step count",
            )
        })?;
        let r_final = [final_state[0], final_state[1], final_state[2]];

        Ok(vec![
            r_final[0] - self.r_target[0],
            r_final[1] - self.r_target[1],
            r_final[2] - self.r_target[2],
        ])
    }

    fn reconstruct_state(&self, params: &[f64]) -> Vec<f64> {
        vec![
            self.r0[0], self.r0[1], self.r0[2], params[0], params[1], params[2],
        ]
    }

    fn event_hit(&self, params: &[f64]) -> LeibnizResult<SectionHit> {
        Ok(SectionHit {
            time: self.tof,
            state: self.reconstruct_state(params),
            point2d: [0.0, 0.0],
            trajectory_index: 0,
        })
    }
}

// ---------------------------------------------------------------------------
// B-plane targeting operator
// ---------------------------------------------------------------------------

/// Differential corrector for B-plane targeting at a hyperbolic arrival.
///
/// Free variables: approach velocity `[vx, vy, vz]` (3 components).
/// Constraints: B-plane error `[ΔB·T, ΔB·R]` (2 components).
///
/// The 2×3 underdetermined system is solved via pseudo-inverse (minimum-norm
/// correction), matching the standard B-plane targeting formulation.
///
/// The operator propagates the approach trajectory under the provided dynamics
/// model before evaluating the B-plane from the osculating orbit at the
/// propagated state. This follows the GMAT `DifferentialCorrector` pattern:
/// perturb departure velocity → re-propagate full arc → evaluate B-plane.
pub(crate) struct BPlaneTargetingOperator<'a> {
    /// Current position relative to body (km).
    pub r0: [f64; 3],
    /// Initial guess for body-relative velocity (km/s).
    pub v0_guess: [f64; 3],
    /// Target B-plane coordinates.
    pub b_target: BPlane,
    /// Body gravitational parameter (km³/s²).
    pub mu_body: f64,
    /// Dynamics model for propagating the approach arc.
    pub model: &'a dyn DynamicsModel,
    /// Integrator configuration.
    pub integrator: IntegratorConfig,
    /// Time to propagate (seconds) — typically the Kepler estimate of
    /// time-to-periapsis from the initial state.
    pub propagation_time: f64,
}

impl CorrectionOperator for BPlaneTargetingOperator<'_> {
    fn initial_guess(&self) -> Vec<f64> {
        self.v0_guess.to_vec()
    }

    fn residual(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
        let v0 = [params[0], params[1], params[2]];
        let y0 = join_state(self.r0, v0);

        // Propagate the approach arc under the provided dynamics model.
        let t_eval = [0.0, self.propagation_time];
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| self.model.rhs(t, y, out);
        let result = integrators::dispatch(
            self.integrator,
            &mut rhs,
            &y0,
            &t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;

        // Extract the propagated state and compute B-plane from the
        // osculating hyperbolic orbit there.
        let n = result.times.len();
        let dim = self.model.dim();
        let Some(last) = n.checked_sub(1) else {
            return Err(LeibnizError::runtime(
                "B-plane targeting propagation returned no integration steps",
            ));
        };
        let idx = last * dim;
        let final_state = result.states_flat.get(idx..idx + 6).ok_or_else(|| {
            LeibnizError::runtime(
                "B-plane targeting propagation state buffer is shorter than the reported step count",
            )
        })?;
        let r_f = [final_state[0], final_state[1], final_state[2]];
        let v_f = [final_state[3], final_state[4], final_state[5]];

        let (bp, _) = bplane_from_state(r_f, v_f, self.mu_body)?;

        Ok(vec![bp.b_t - self.b_target.b_t, bp.b_r - self.b_target.b_r])
    }

    fn reconstruct_state(&self, params: &[f64]) -> Vec<f64> {
        vec![
            self.r0[0], self.r0[1], self.r0[2], params[0], params[1], params[2],
        ]
    }

    fn event_hit(&self, params: &[f64]) -> LeibnizResult<SectionHit> {
        Ok(SectionHit {
            time: self.propagation_time,
            state: self.reconstruct_state(params),
            point2d: [0.0, 0.0],
            trajectory_index: 0,
        })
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
            correctors::{newton, types::ConvergenceOptions},
            dynamics::two_body::TwoBody,
            transfers::{
                LambertRequest, LambertService, MultiRevBranch, TransferPath,
                flyby::{bplane_from_rp_beta, rp_beta_from_bplane},
                kepler::propagate_kep,
            },
        },
        math::numerics::math::{norm3, sub3},
    };

    const MU_SUN: f64 = 1.327_124_400_18e11;
    const MU_MARS: f64 = 4.282_837_362_069_91e4;

    /// Build an `IntegratorConfig` suitable for tests.
    fn test_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: crate::dynamics::integrators::IntegratorMethod::Rk45,
            order: 0,
            rtol: 1.0e-12,
            atol: 1.0e-14,
            max_step: 86400.0,
            min_step: 1.0e-6,
            max_steps: 100_000,
        }
    }

    // -----------------------------------------------------------------------
    // bplane_from_state
    // -----------------------------------------------------------------------

    /// Build a body-relative state on a hyperbolic approach by starting at
    /// periapsis and propagating backward.
    fn hyperbolic_state(
        v_inf_mag: f64,
        r_p: f64,
        mu: f64,
        coast_back: f64,
    ) -> ([f64; 3], [f64; 3]) {
        let v_p = (v_inf_mag * v_inf_mag + 2.0 * mu / r_p).sqrt();
        let r_peri = [r_p, 0.0, 0.0];
        let v_peri = [0.0, v_p, 0.0];
        propagate_kep(r_peri, v_peri, -coast_back, mu)
    }

    #[test]
    fn bplane_from_state_matches_analytical() {
        let v_inf_mag = 3.0; // km/s
        let r_p = 3_600.0; // km
        let mu = MU_MARS;

        // Build state on the incoming leg (coast backward 50 000 s from periapsis)
        let (r, v) = hyperbolic_state(v_inf_mag, r_p, mu, 50_000.0);

        let (bp_computed, _) = bplane_from_state(r, v, mu).unwrap();

        // Analytical B magnitude: |a| * sqrt(e^2 - 1)
        let a_abs = mu / (v_inf_mag * v_inf_mag);
        let e = 1.0 + r_p * v_inf_mag * v_inf_mag / mu;
        let b_expected = a_abs * (e * e - 1.0).sqrt();

        assert!(
            (bp_computed.b_mag - b_expected).abs() < 1.0,
            "B magnitude mismatch: computed={:.3}, expected={:.3}",
            bp_computed.b_mag,
            b_expected,
        );
    }

    #[test]
    fn bplane_from_state_roundtrip() {
        let v_inf_mag = 5.0;
        let r_p = 7_000.0;
        let mu = MU_MARS;

        let (r, v) = hyperbolic_state(v_inf_mag, r_p, mu, 30_000.0);

        let (bp, _) = bplane_from_state(r, v, mu).unwrap();

        // Recover r_p from B-plane coordinates
        let (r_p_recovered, _) = rp_beta_from_bplane(bp.b_t, bp.b_r, v_inf_mag, mu).unwrap();

        assert!(
            (r_p_recovered - r_p).abs() < 1.0,
            "r_p roundtrip: expected {r_p}, got {r_p_recovered}"
        );
    }

    #[test]
    fn bplane_from_state_rejects_elliptic() {
        // Circular orbit — not hyperbolic
        let r = [7000.0, 0.0, 0.0];
        let v = [0.0, (MU_MARS / 7000.0_f64).sqrt(), 0.0];
        let result = bplane_from_state(r, v, MU_MARS);
        assert!(result.is_err());
    }

    // -----------------------------------------------------------------------
    // TransferShootingOperator
    // -----------------------------------------------------------------------

    #[test]
    fn shooting_operator_converges_on_exact_guess() {
        // Lambert arc from r1 to r2 with known TOF under two-body Sun gravity.
        // The Lambert solution gives the exact departure velocity, so the
        // corrector should converge in ~1 iteration.
        let r1 = [1.496e8, 0.0, 0.0]; // ~1 AU
        let r2 = [0.0, 2.279e8, 0.0]; // ~1.52 AU (simplified Mars)
        let tof = 200.0 * 86400.0; // 200 days

        let lambert = LambertService::solve(LambertRequest {
            r1,
            r2,
            tof_seconds: tof,
            revolutions: 0,
            mu: MU_SUN,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        })
        .unwrap();

        let model = TwoBody::new(MU_SUN);
        let operator = TransferShootingOperator {
            r0: r1,
            v0_guess: lambert.v1,
            r_target: r2,
            tof,
            model: &model,
            integrator: test_integrator(),
        };

        let result =
            newton::solve(&operator, shooting_convergence(), shooting_line_search()).unwrap();

        // Should converge immediately (exact initial guess)
        assert!(
            result.residual_norm < 1.0e-3,
            "residual too large: {:.6e}",
            result.residual_norm,
        );
        assert!(
            result.iterations <= 3,
            "too many iterations: {}",
            result.iterations,
        );
    }

    #[test]
    fn shooting_operator_converges_from_perturbed_guess() {
        let r1 = [1.496e8, 0.0, 0.0];
        let r2 = [0.0, 2.279e8, 0.0];
        let tof = 200.0 * 86400.0;

        let lambert = LambertService::solve(LambertRequest {
            r1,
            r2,
            tof_seconds: tof,
            revolutions: 0,
            mu: MU_SUN,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        })
        .unwrap();

        // Perturb by 10 m/s in each component
        let v_perturbed = [
            lambert.v1[0] + 0.01,
            lambert.v1[1] + 0.01,
            lambert.v1[2] + 0.01,
        ];

        let model = TwoBody::new(MU_SUN);
        let operator = TransferShootingOperator {
            r0: r1,
            v0_guess: v_perturbed,
            r_target: r2,
            tof,
            model: &model,
            integrator: test_integrator(),
        };

        let result =
            newton::solve(&operator, shooting_convergence(), shooting_line_search()).unwrap();

        assert!(
            result.residual_norm < 1.0e-3,
            "did not converge: residual={:.6e}",
            result.residual_norm,
        );

        // Corrected velocity should be close to the Lambert solution
        let dv = sub3(
            [result.params[0], result.params[1], result.params[2]],
            lambert.v1,
        );
        assert!(
            norm3(dv) < 0.001,
            "corrected v0 drifted from Lambert: dv={:.6e} km/s",
            norm3(dv),
        );
    }

    // -----------------------------------------------------------------------
    // BPlaneTargetingOperator
    // -----------------------------------------------------------------------

    #[test]
    fn bplane_operator_converges() {
        let v_inf_mag = 3.0;
        let r_p = 3_600.0;
        let mu = MU_MARS;
        let coast_back = 50_000.0;

        // Build state on incoming leg
        let (r, v) = hyperbolic_state(v_inf_mag, r_p, mu, coast_back);

        // Compute the current B-plane, then target a slightly different one
        let (bp_current, _) = bplane_from_state(r, v, mu).unwrap();
        let b_target = BPlane {
            b_t: bp_current.b_t + 50.0,
            b_r: bp_current.b_r - 30.0,
            b_mag: 0.0, // recomputed internally
            beta: 0.0,
        };

        let twobody = TwoBody::new(mu);
        let operator = BPlaneTargetingOperator {
            r0: r,
            v0_guess: v,
            b_target,
            mu_body: mu,
            model: &twobody,
            integrator: test_integrator(),
            propagation_time: coast_back,
        };

        let conv = ConvergenceOptions {
            max_attempts: 20,
            tol: 0.1,
            max_delta: Some(0.5),
            fd_step: 1.0e-5,
        };

        let result = newton::solve(&operator, conv, shooting_line_search()).unwrap();

        assert!(
            result.residual_norm < 1.0,
            "B-plane targeting did not converge: residual={:.3e}",
            result.residual_norm,
        );
    }
}
