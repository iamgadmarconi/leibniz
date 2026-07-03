//! Clohessy–Wiltshire (CW) linearized relative-motion model — M8.
//!
//! Frame convention (frozen, see `rpo/mod.rs`): target-centered RSW/LVLH
//! matching `rsw_basis_from_rv` (`environment/frames/math.rs:189`) — x radial
//! (R), y along-track (S), z cross-track (W). Relative state vector order is
//! `[x, y, z, vx, vy, vz]`, units km and km/s.
//!
//! This is a guidance/planning model ONLY; truth is always full nonlinear
//! propagation.

use crate::math::numerics::math::{
    add3, is_finite_vec3, mul_mat3_vec3, mul_mat6_vec6_2d, norm3, sub3,
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Rejection threshold on `|det(Ntilde)|` (nondimensionalized position-from-
/// velocity STM block) in [`CwModel::solve_two_impulse`]; catches the
/// `n * tof = k * pi` singularities where `sin(n t)` vanishes.
///
/// The required departure velocity scales as `1 / |det(Ntilde)|`, so this
/// threshold caps the delta-v amplification near the singularities at about
/// 20x the well-conditioned scale (`|det|` is O(1) away from them, e.g.
/// ~3.3 at a quarter period). Near odd multiples of pi the determinant
/// behaves as `16 * eps` (`eps` = offset in rad), so this rejects TOFs
/// within ~3e-3 rad — seconds-scale windows at LEO, where the solution is
/// already km/s-scale delta-v for km-scale transfers. Near even multiples
/// it behaves as `6 * pi * eps^2`, rejecting within ~5e-2 rad. A
/// machine-epsilon-scale threshold here would only reject sub-microsecond
/// TOF windows and hand absurd delta-vs to guidance consumers with no error.
const CW_TWO_IMPULSE_MIN_ABS_DET: f64 = 5e-2;

/// Defensive floor for the dimensional 3x3 solve; unreachable once the
/// nondimensional determinant guard above has passed.
const CW_SOLVE_MIN_ABS_DET: f64 = 1e-300;

/// Linearized relative-motion model over the target LVLH frame.
///
/// State vectors are `[x, y, z, vx, vy, vz]` in km and km/s (x radial,
/// y along-track, z cross-track).
///
/// The Yamanaka–Ankersen elliptical-orbit STM is a documented v2 drop-in
/// replacement behind this trait (same LVLH frame and state ordering).
pub trait RelativeMotionModel: Send + Sync {
    /// Stable model identifier.
    fn name(&self) -> &'static str;

    /// 6x6 state-transition matrix over `dt_s` seconds.
    fn stm(&self, dt_s: f64) -> LeibnizResult<[[f64; 6]; 6]>;

    /// Propagate an LVLH relative state by `dt_s` seconds.
    fn propagate(&self, state_lvlh: &[f64; 6], dt_s: f64) -> LeibnizResult<[f64; 6]>;
}

/// Clohessy–Wiltshire model parameterized by the target mean motion (rad/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CwModel {
    n_rad_s: f64,
}

impl CwModel {
    /// Build a CW model from the target mean motion (rad/s).
    pub fn new(n_rad_s: f64) -> LeibnizResult<Self> {
        let model = Self { n_rad_s };
        model.validate()?;
        Ok(model)
    }

    /// Build a CW model from a gravitational parameter (km^3/s^2) and a
    /// circular reference orbit radius (km).
    pub fn from_mu_and_radius(mu_km3_s2: f64, a_km: f64) -> LeibnizResult<Self> {
        if !mu_km3_s2.is_finite() || mu_km3_s2 <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "CW model requires a finite positive gravitational parameter; got mu_km3_s2 = {mu_km3_s2}"
            )));
        }
        if !a_km.is_finite() || a_km <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "CW model requires a finite positive circular orbit radius; got a_km = {a_km}"
            )));
        }
        Self::new((mu_km3_s2 / (a_km * a_km * a_km)).sqrt())
    }

    fn validate(&self) -> LeibnizResult<()> {
        if !self.n_rad_s.is_finite() || self.n_rad_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "CW model requires a finite positive mean motion; got n_rad_s = {}",
                self.n_rad_s
            )));
        }
        Ok(())
    }

    /// Target mean motion (rad/s).
    pub fn mean_motion_rad_s(&self) -> f64 {
        self.n_rad_s
    }

    /// Solve the two-impulse CW rendezvous problem between an initial and a
    /// final LVLH relative state over a fixed time of flight.
    ///
    /// Positions in km, velocities in km/s, LVLH axes per the frozen frame
    /// convention (x radial, y along-track, z cross-track).
    pub fn solve_two_impulse(
        &self,
        r0_lvlh_km: [f64; 3],
        v0_lvlh_km_s: [f64; 3],
        rf_lvlh_km: [f64; 3],
        vf_lvlh_km_s: [f64; 3],
        tof_s: f64,
    ) -> LeibnizResult<CwTwoImpulseSolution> {
        if !tof_s.is_finite() || tof_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "CW two-impulse transfer requires a finite positive time of flight; got tof_s = {tof_s}"
            )));
        }
        for (label, vec) in [
            ("r0_lvlh_km", r0_lvlh_km),
            ("v0_lvlh_km_s", v0_lvlh_km_s),
            ("rf_lvlh_km", rf_lvlh_km),
            ("vf_lvlh_km_s", vf_lvlh_km_s),
        ] {
            if !is_finite_vec3(vec) {
                return Err(LeibnizError::validation(format!(
                    "CW two-impulse transfer requires finite inputs; {label} = {vec:?}"
                )));
            }
        }

        let phi = self.stm(tof_s)?;
        // Partition Phi into 3x3 blocks: [r_f; v_f] = [M N; S T] [r_0; v_0].
        let mut m_rr = [[0.0; 3]; 3];
        let mut n_rv = [[0.0; 3]; 3];
        let mut s_vr = [[0.0; 3]; 3];
        let mut t_vv = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m_rr[i][j] = phi[i][j];
                n_rv[i][j] = phi[i][j + 3];
                s_vr[i][j] = phi[i + 3][j];
                t_vv[i][j] = phi[i + 3][j + 3];
            }
        }

        // Near-singular-TOF guard on the nondimensionalized N block
        // (Ntilde = n * N is dimensionless): catches n*tof = k*pi where
        // sin(n t) vanishes and the classic in-plane singularities.
        let n = self.n_rad_s;
        let mut n_tilde = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                n_tilde[i][j] = n * n_rv[i][j];
            }
        }
        let det_tilde = det3(&n_tilde);
        if !det_tilde.is_finite() || det_tilde.abs() <= CW_TWO_IMPULSE_MIN_ABS_DET {
            return Err(LeibnizError::validation(format!(
                "CW two-impulse transfer is near-singular at n*tof = {} rad \
                 (|det(n*N)| = {:e} <= {CW_TWO_IMPULSE_MIN_ABS_DET:e}); \
                 choose a time of flight away from multiples of half the orbit period",
                n * tof_s,
                det_tilde.abs()
            )));
        }

        // Solve N v_req = rf - M r0 for the required departure velocity.
        let rhs = sub3(rf_lvlh_km, mul_mat3_vec3(m_rr, r0_lvlh_km));
        let n_inv = invert3(&n_rv)?;
        let v_req = mul_mat3_vec3(n_inv, rhs);

        let dv1 = sub3(v_req, v0_lvlh_km_s);
        let v_arr = add3(
            mul_mat3_vec3(s_vr, r0_lvlh_km),
            mul_mat3_vec3(t_vv, v_req),
        );
        let dv2 = sub3(vf_lvlh_km_s, v_arr);

        Ok(CwTwoImpulseSolution {
            dv1_lvlh_km_s: dv1,
            dv2_lvlh_km_s: dv2,
            transfer_departure_velocity_lvlh_km_s: v_req,
            arrival_velocity_lvlh_km_s: v_arr,
            total_dv_km_s: norm3(dv1) + norm3(dv2),
        })
    }
}

/// Determinant of a 3x3 matrix by cofactor expansion along the first row.
fn det3(m: &[[f64; 3]; 3]) -> f64 {
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02
}

/// 3x3 adjugate/cofactor inverse, private to this module (mirrors the
/// `invert3` pattern in `dynamics/attitude/rigid_body.rs`). Defensive only:
/// the caller's nondimensional determinant guard already rejects
/// near-singular systems.
fn invert3(m: &[[f64; 3]; 3]) -> LeibnizResult<[[f64; 3]; 3]> {
    let det = det3(m);
    // `<=` plus an explicit NaN arm: a NaN determinant must error rather
    // than propagate.
    if det.abs() <= CW_SOLVE_MIN_ABS_DET || det.is_nan() {
        return Err(LeibnizError::validation(format!(
            "CW two-impulse velocity solve is numerically singular \
             (|det(N)| = {:e} <= {CW_SOLVE_MIN_ABS_DET:e})",
            det.abs()
        )));
    }
    let inv = 1.0 / det;
    Ok([
        [
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv,
        ],
        [
            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv,
        ],
        [
            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv,
        ],
    ])
}

impl RelativeMotionModel for CwModel {
    fn name(&self) -> &'static str {
        "cw"
    }

    fn stm(&self, dt_s: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        if !dt_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "CW STM requires a finite time step; got dt_s = {dt_s}"
            )));
        }
        let n = self.n_rad_s;
        let t = dt_s;
        let s = (n * t).sin();
        let c = (n * t).cos();
        Ok([
            [4.0 - 3.0 * c, 0.0, 0.0, s / n, 2.0 * (1.0 - c) / n, 0.0],
            [
                6.0 * (s - n * t),
                1.0,
                0.0,
                2.0 * (c - 1.0) / n,
                (4.0 * s - 3.0 * n * t) / n,
                0.0,
            ],
            [0.0, 0.0, c, 0.0, 0.0, s / n],
            [3.0 * n * s, 0.0, 0.0, c, 2.0 * s, 0.0],
            [6.0 * n * (c - 1.0), 0.0, 0.0, -2.0 * s, 4.0 * c - 3.0, 0.0],
            [0.0, 0.0, -n * s, 0.0, 0.0, c],
        ])
    }

    fn propagate(&self, state_lvlh: &[f64; 6], dt_s: f64) -> LeibnizResult<[f64; 6]> {
        if state_lvlh.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(format!(
                "CW propagation requires a finite LVLH state; got {state_lvlh:?}"
            )));
        }
        let phi = self.stm(dt_s)?;
        Ok(mul_mat6_vec6_2d(phi, *state_lvlh))
    }
}

/// Two-impulse CW transfer solution (LVLH frame, km/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CwTwoImpulseSolution {
    /// First impulse (departure) delta-v in LVLH (km/s).
    pub dv1_lvlh_km_s: [f64; 3],
    /// Second impulse (arrival) delta-v in LVLH (km/s).
    pub dv2_lvlh_km_s: [f64; 3],
    /// Post-first-impulse transfer departure velocity in LVLH (km/s).
    pub transfer_departure_velocity_lvlh_km_s: [f64; 3],
    /// Pre-second-impulse arrival velocity in LVLH (km/s).
    pub arrival_velocity_lvlh_km_s: [f64; 3],
    /// Total delta-v magnitude (km/s).
    pub total_dv_km_s: f64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::errors::LeibnizError;

    const MU_KM3_S2: f64 = 398600.4418;
    const A_KM: f64 = 7000.0;

    fn test_model() -> CwModel {
        CwModel::from_mu_and_radius(MU_KM3_S2, A_KM).expect("valid CW model")
    }

    fn period_s(model: &CwModel) -> f64 {
        2.0 * std::f64::consts::PI / model.mean_motion_rad_s()
    }

    fn mul_mat6(a: &[[f64; 6]; 6], b: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
        let mut out = [[0.0; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                let mut acc = 0.0;
                for (k, b_row) in b.iter().enumerate() {
                    acc += a[i][k] * b_row[j];
                }
                out[i][j] = acc;
            }
        }
        out
    }

    /// 6x6 determinant via Gaussian elimination with partial pivoting.
    fn det6(m: &[[f64; 6]; 6]) -> f64 {
        let mut a = *m;
        let mut det = 1.0;
        for col in 0..6 {
            let mut pivot = col;
            for row in (col + 1)..6 {
                if a[row][col].abs() > a[pivot][col].abs() {
                    pivot = row;
                }
            }
            if a[pivot][col] == 0.0 {
                return 0.0;
            }
            if pivot != col {
                a.swap(pivot, col);
                det = -det;
            }
            det *= a[col][col];
            for row in (col + 1)..6 {
                let factor = a[row][col] / a[col][col];
                for k in col..6 {
                    a[row][k] -= factor * a[col][k];
                }
            }
        }
        det
    }

    #[test]
    fn stm_at_zero_dt_is_exact_identity() {
        let model = test_model();
        let phi = model.stm(0.0).expect("stm(0)");
        for (i, row) in phi.iter().enumerate() {
            for (j, value) in row.iter().enumerate() {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert_eq!(
                    (value - expected).abs(),
                    0.0,
                    "stm(0)[{i}][{j}] = {value}, expected exact {expected}"
                );
            }
        }
    }

    #[test]
    fn stm_satisfies_semigroup_property() {
        let model = test_model();
        let t1 = 400.0;
        let t2 = 700.0;
        let phi_sum = model.stm(t1 + t2).expect("stm(t1+t2)");
        let phi_product = mul_mat6(
            &model.stm(t2).expect("stm(t2)"),
            &model.stm(t1).expect("stm(t1)"),
        );
        for i in 0..6 {
            for j in 0..6 {
                assert!(
                    (phi_sum[i][j] - phi_product[i][j]).abs() < 1e-10,
                    "semigroup mismatch at [{i}][{j}]: {} vs {}",
                    phi_sum[i][j],
                    phi_product[i][j]
                );
            }
        }
    }

    #[test]
    fn stm_determinant_is_unity_volume_preserving() {
        let model = test_model();
        let quarter_period = period_s(&model) / 4.0;
        let phi = model.stm(quarter_period).expect("stm(P/4)");
        let det = det6(&phi);
        assert!(
            (det - 1.0).abs() < 1e-9,
            "det(stm(P/4)) = {det}, expected 1 within 1e-9"
        );
    }

    #[test]
    fn constructors_reject_invalid_inputs() {
        assert!(matches!(
            CwModel::new(0.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::new(-1.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::new(f64::NAN),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::from_mu_and_radius(0.0, A_KM),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::from_mu_and_radius(-MU_KM3_S2, A_KM),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::from_mu_and_radius(f64::NAN, A_KM),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::from_mu_and_radius(MU_KM3_S2, 0.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::from_mu_and_radius(MU_KM3_S2, -A_KM),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            CwModel::from_mu_and_radius(MU_KM3_S2, f64::NAN),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn two_impulse_rejects_singular_and_invalid_tof() {
        let model = test_model();
        let period = period_s(&model);
        let r0 = [0.0, -2.0, 0.0];
        let rf = [0.0, -0.5, 0.0];
        let zero = [0.0; 3];
        // n*tof = pi and 2*pi: sin vanishes, det(N) = 0.
        for tof in [period / 2.0, period] {
            assert!(
                matches!(
                    model.solve_two_impulse(r0, zero, rf, zero, tof),
                    Err(LeibnizError::Validation(_))
                ),
                "expected singular-TOF rejection at tof = {tof}"
            );
        }
        // Zero and negative TOF are invalid.
        for tof in [0.0, -100.0] {
            assert!(
                matches!(
                    model.solve_two_impulse(r0, zero, rf, zero, tof),
                    Err(LeibnizError::Validation(_))
                ),
                "expected invalid-TOF rejection at tof = {tof}"
            );
        }
    }

    #[test]
    fn two_impulse_rejects_nearly_singular_tof_windows() {
        let model = test_model();
        let period = period_s(&model);
        let r0 = [0.0, -2.0, 0.0];
        let rf = [0.0, -0.5, 0.0];
        let zero = [0.0; 3];
        // Seconds-scale offsets from the k*pi singularities: |det(n*N)| is
        // ~16*eps near odd k and ~6*pi*eps^2 near even k, so these TOFs are
        // severely ill-conditioned (km/s-scale delta-v for a km-scale hop)
        // and must be rejected, not silently returned to a guidance planner.
        for tof in [period / 2.0 + 1.0, period / 2.0 - 1.0, period + 10.0] {
            assert!(
                matches!(
                    model.solve_two_impulse(r0, zero, rf, zero, tof),
                    Err(LeibnizError::Validation(_))
                ),
                "expected near-singular-TOF rejection at tof = {tof} \
                 (period = {period})"
            );
        }
        // Well-conditioned TOFs clear of the singular windows stay accepted.
        for tof in [
            period / 4.0,
            period / 3.0,
            0.4 * period,
            period / 2.0 + 60.0,
        ] {
            assert!(
                model.solve_two_impulse(r0, zero, rf, zero, tof).is_ok(),
                "expected well-conditioned tof = {tof} to be accepted \
                 (period = {period})"
            );
        }
    }

    #[test]
    fn two_impulse_vbar_hop_is_self_consistent() {
        let model = test_model();
        let tof = period_s(&model) / 4.0;
        let r0 = [0.0, -2.0, 0.0];
        let v0 = [0.0; 3];
        let rf = [0.0, -0.5, 0.0];
        let vf = [0.0; 3];
        let solution = model
            .solve_two_impulse(r0, v0, rf, vf, tof)
            .expect("v-bar two-impulse solution");

        // Applying dv1 and coasting for tof must reach rf.
        let departure = [
            r0[0],
            r0[1],
            r0[2],
            v0[0] + solution.dv1_lvlh_km_s[0],
            v0[1] + solution.dv1_lvlh_km_s[1],
            v0[2] + solution.dv1_lvlh_km_s[2],
        ];
        let arrival = model.propagate(&departure, tof).expect("coast to rf");
        for axis in 0..3 {
            assert!(
                (arrival[axis] - rf[axis]).abs() < 1e-12,
                "arrival miss on axis {axis}: {} vs {}",
                arrival[axis],
                rf[axis]
            );
        }
        for axis in 0..3 {
            assert!(
                (arrival[axis + 3] - solution.arrival_velocity_lvlh_km_s[axis]).abs() < 1e-12,
                "arrival velocity mismatch on axis {axis}"
            );
        }

        // After dv2 the state is a CW equilibrium: a further 1000 s coast
        // stays put.
        let post_dv2 = [
            rf[0],
            rf[1],
            rf[2],
            arrival[3] + solution.dv2_lvlh_km_s[0],
            arrival[4] + solution.dv2_lvlh_km_s[1],
            arrival[5] + solution.dv2_lvlh_km_s[2],
        ];
        let later = model.propagate(&post_dv2, 1000.0).expect("post-dv2 coast");
        for axis in 0..3 {
            assert!(
                (later[axis] - rf[axis]).abs() < 1e-9,
                "post-dv2 drift on axis {axis}: {} vs {}",
                later[axis],
                rf[axis]
            );
        }
    }

    #[test]
    fn propagate_and_stm_reject_non_finite_inputs() {
        let model = test_model();
        assert!(matches!(
            model.stm(f64::NAN),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            model.stm(f64::INFINITY),
            Err(LeibnizError::Validation(_))
        ));
        let bad_state = [0.0, f64::NAN, 0.0, 0.0, 0.0, 0.0];
        assert!(matches!(
            model.propagate(&bad_state, 10.0),
            Err(LeibnizError::Validation(_))
        ));
        // Negative dt is allowed for the STM (backwards mapping).
        assert!(model.stm(-100.0).is_ok());
    }
}
