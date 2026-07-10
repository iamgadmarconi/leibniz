use nalgebra::Matrix6;

use crate::{
    dynamics::hamiltonian::point::{CollinearPointData, LibrationPoint, TriangularPointData},
    environment::coordinates::cr3bp::{crtbp_energy, energy_to_jacobi},
    math::{
        linalg::eigenvalue_decomposition,
        numerics::rootfinding::{brent, expand_bracket},
        polynomial::algebra::C64,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpLibrationPointId {
    L1,
    L2,
    L3,
    L4,
    L5,
}

impl Cr3bpLibrationPointId {
    pub fn index(self) -> usize {
        match self {
            Self::L1 => 1,
            Self::L2 => 2,
            Self::L3 => 3,
            Self::L4 => 4,
            Self::L5 => 5,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::L1 => "L1",
            Self::L2 => "L2",
            Self::L3 => "L3",
            Self::L4 => "L4",
            Self::L5 => "L5",
        }
    }

    pub fn parse(value: usize) -> LeibnizResult<Self> {
        match value {
            1 => Ok(Self::L1),
            2 => Ok(Self::L2),
            3 => Ok(Self::L3),
            4 => Ok(Self::L4),
            5 => Ok(Self::L5),
            _ => Err(LeibnizError::validation(format!(
                "libration point must be one of 1, 2, 3, 4, 5; got {value}"
            ))),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cr3bpLinearModes {
    real: Option<f64>,
    oscillatory: [f64; 2],
}

impl Cr3bpLinearModes {
    fn new(real: Option<f64>, oscillatory: [f64; 2]) -> LeibnizResult<Self> {
        if real.is_some_and(|value| !value.is_finite())
            || oscillatory.iter().any(|value| !value.is_finite())
        {
            return Err(LeibnizError::Runtime(
                "CR3BP linear modes must be finite when available".into(),
            ));
        }
        Ok(Self { real, oscillatory })
    }

    /// Real growth/decay rate for a hyperbolic mode, when one exists.
    pub fn real(self) -> Option<f64> {
        self.real
    }

    /// Two signed oscillatory modal frequencies.
    pub fn oscillatory(self) -> [f64; 2] {
        self.oscillatory
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cr3bpEquilibriumPoint {
    pub id: Cr3bpLibrationPointId,
    pub position_rot_nd: [f64; 3],
    pub jacobi: f64,
    pub energy: f64,
    pub gamma: Option<f64>,
    /// Locally linearized modes, or `None` when the position remains valid but
    /// the mode solve is numerically unavailable for the requested mass ratio.
    pub linear_modes: Option<Cr3bpLinearModes>,
}

impl Cr3bpEquilibriumPoint {
    /// Dimensionalized position in the rotating frame [km].
    pub fn position_rot_km(&self, distance_scale_km: f64) -> [f64; 3] {
        [
            self.position_rot_nd[0] * distance_scale_km,
            self.position_rot_nd[1] * distance_scale_km,
            self.position_rot_nd[2] * distance_scale_km,
        ]
    }
}

pub(crate) fn libration_point(
    mu: f64,
    id: Cr3bpLibrationPointId,
) -> LeibnizResult<Cr3bpEquilibriumPoint> {
    validate_mu(mu)?;
    match id {
        Cr3bpLibrationPointId::L1 | Cr3bpLibrationPointId::L2 | Cr3bpLibrationPointId::L3 => {
            let gamma = solve_gamma(mu, id)?;
            let position_x = collinear_position_x(mu, id, gamma)?;
            // The equilibrium position is independently well-defined at mass
            // ratios where the eigen solve becomes ill-conditioned. Preserve
            // that position while representing unavailable modes explicitly.
            let linear_modes = match collinear_equilibrium_modes(mu, id, gamma) {
                Ok(modes) => Some(modes),
                Err(_) => None,
            };
            let state = [position_x, 0.0, 0.0, 0.0, 0.0, 0.0];
            let energy = crtbp_energy(&state, mu);
            Ok(Cr3bpEquilibriumPoint {
                id,
                position_rot_nd: [state[0], 0.0, 0.0],
                jacobi: energy_to_jacobi(energy),
                energy,
                gamma: Some(gamma),
                linear_modes,
            })
        }
        Cr3bpLibrationPointId::L4 | Cr3bpLibrationPointId::L5 => {
            let point = triangular_point_data(mu, id)?;
            let sign = point.sign;
            let position = [0.5 - mu, sign * (3.0_f64).sqrt() / 2.0, 0.0];
            let state = [position[0], position[1], position[2], 0.0, 0.0, 0.0];
            let energy = crtbp_energy(&state, mu);
            Ok(Cr3bpEquilibriumPoint {
                id,
                position_rot_nd: position,
                jacobi: energy_to_jacobi(energy),
                energy,
                gamma: None,
                linear_modes: Some(Cr3bpLinearModes::new(
                    None,
                    [point.linear_modes.0, point.linear_modes.1],
                )?),
            })
        }
    }
}

fn collinear_equilibrium_modes(
    mu: f64,
    id: Cr3bpLibrationPointId,
    gamma: f64,
) -> LeibnizResult<Cr3bpLinearModes> {
    let cn_coeffs = (0..=2)
        .map(|n| collinear_cn(mu, id, gamma, n))
        .collect::<LeibnizResult<Vec<_>>>()?;
    let (real, oscillatory_1, oscillatory_2) = collinear_linear_modes(&cn_coeffs)?;
    Cr3bpLinearModes::new(Some(real), [oscillatory_1, oscillatory_2])
}

pub(crate) fn libration_points(mu: f64) -> LeibnizResult<Vec<Cr3bpEquilibriumPoint>> {
    [
        Cr3bpLibrationPointId::L1,
        Cr3bpLibrationPointId::L2,
        Cr3bpLibrationPointId::L3,
        Cr3bpLibrationPointId::L4,
        Cr3bpLibrationPointId::L5,
    ]
    .into_iter()
    .map(|id| libration_point(mu, id))
    .collect()
}

pub(crate) fn collinear_point_data(
    mu: f64,
    id: Cr3bpLibrationPointId,
    max_deg: usize,
) -> LeibnizResult<CollinearPointData> {
    validate_mu(mu)?;
    let gamma = solve_gamma(mu, id)?;
    let sign = collinear_sign(id)?;
    let a = collinear_a(id, gamma)?;
    let cn_coeffs = (0..=max_deg + 1)
        .map(|n| collinear_cn(mu, id, gamma, n))
        .collect::<LeibnizResult<Vec<_>>>()?;
    let linear_modes = collinear_linear_modes(&cn_coeffs)?;
    let (nf_transform, nf_transform_inv) =
        collinear_normal_form_transform(cn_coeffs[2], linear_modes)?;
    Ok(CollinearPointData {
        mu,
        gamma,
        sign,
        a,
        cn_coeffs,
        linear_modes,
        nf_transform,
        nf_transform_inv,
    })
}

pub(crate) fn triangular_point_data(
    mu: f64,
    id: Cr3bpLibrationPointId,
) -> LeibnizResult<TriangularPointData> {
    validate_mu(mu)?;
    let sign = triangular_sign(id)?;
    let linear_modes = triangular_linear_modes(mu, sign)?;
    let (nf_transform, nf_transform_inv) =
        triangular_normal_form_transform(mu, sign, linear_modes)?;
    Ok(TriangularPointData {
        mu,
        sign,
        linear_modes,
        nf_transform,
        nf_transform_inv,
    })
}

pub(crate) fn collinear_won_primary(
    id: Cr3bpLibrationPointId,
    mu: f64,
) -> LeibnizResult<(f64, f64)> {
    Ok(match id {
        Cr3bpLibrationPointId::L1 => (1.0, 1.0 - mu),
        Cr3bpLibrationPointId::L2 => (-1.0, 1.0 - mu),
        Cr3bpLibrationPointId::L3 => (1.0, -mu),
        _ => {
            return Err(LeibnizError::validation(
                "orbit-family seeds are only defined for collinear libration points",
            ));
        }
    })
}

pub(crate) fn point_data(
    mu: f64,
    id: Cr3bpLibrationPointId,
    max_deg: usize,
) -> LeibnizResult<LibrationPoint> {
    Ok(match id {
        Cr3bpLibrationPointId::L1 | Cr3bpLibrationPointId::L2 | Cr3bpLibrationPointId::L3 => {
            LibrationPoint::Collinear(collinear_point_data(mu, id, max_deg)?)
        }
        Cr3bpLibrationPointId::L4 | Cr3bpLibrationPointId::L5 => {
            LibrationPoint::Triangular(triangular_point_data(mu, id)?)
        }
    })
}

fn validate_mu(mu: f64) -> LeibnizResult<()> {
    if !mu.is_finite() || !(0.0..0.5).contains(&mu) {
        return Err(LeibnizError::validation(format!(
            "mu must be finite and in (0, 0.5), got {mu}"
        )));
    }
    Ok(())
}

fn collinear_position_x(mu: f64, id: Cr3bpLibrationPointId, gamma: f64) -> LeibnizResult<f64> {
    Ok(-(mu + collinear_a(id, gamma)?))
}

fn solve_gamma(mu: f64, id: Cr3bpLibrationPointId) -> LeibnizResult<f64> {
    let (coeffs, range) = gamma_poly_def(mu, id)?;
    let mut poly = |x: f64| {
        coeffs.iter().enumerate().fold(0.0, |acc, (i, coeff)| {
            acc + coeff * x.powi((coeffs.len() - 1 - i) as i32)
        })
    };
    for i in 0..50 {
        let x0 = range.0 + (range.1 - range.0) * (i as f64 + 1.0) / 51.0;
        if let Some((a, b)) =
            expand_bracket(&mut poly, x0, 0.01, 1.5, 10, |fa, fb| fa * fb < 0.0, true)
            && let Some(root) = brent(&mut poly, a, b, 1.0e-12, 200)
            && root > range.0
            && root < range.1
        {
            return Ok(root);
        }
    }
    Err(LeibnizError::Runtime(format!(
        "failed to solve gamma polynomial for {}",
        id.label()
    )))
}

fn gamma_poly_def(mu: f64, id: Cr3bpLibrationPointId) -> LeibnizResult<([f64; 6], (f64, f64))> {
    Ok(match id {
        Cr3bpLibrationPointId::L1 => (
            [1.0, -(3.0 - mu), 3.0 - 2.0 * mu, -mu, 2.0 * mu, -mu],
            (0.0, 1.0),
        ),
        Cr3bpLibrationPointId::L2 => (
            [1.0, 3.0 - mu, 3.0 - 2.0 * mu, -mu, -2.0 * mu, -mu],
            (0.0, 1.0),
        ),
        Cr3bpLibrationPointId::L3 => (
            [
                1.0,
                2.0 + mu,
                1.0 + 2.0 * mu,
                -(1.0 - mu),
                -2.0 * (1.0 - mu),
                -(1.0 - mu),
            ],
            (0.5, 1.5),
        ),
        _ => {
            return Err(LeibnizError::validation(
                "gamma is only defined for collinear libration points",
            ));
        }
    })
}

fn collinear_sign(id: Cr3bpLibrationPointId) -> LeibnizResult<f64> {
    Ok(match id {
        Cr3bpLibrationPointId::L1 | Cr3bpLibrationPointId::L2 => -1.0,
        Cr3bpLibrationPointId::L3 => 1.0,
        _ => {
            return Err(LeibnizError::validation(
                "sign is only defined for collinear libration points",
            ));
        }
    })
}

fn collinear_a(id: Cr3bpLibrationPointId, gamma: f64) -> LeibnizResult<f64> {
    Ok(match id {
        Cr3bpLibrationPointId::L1 => -1.0 + gamma,
        Cr3bpLibrationPointId::L2 => -1.0 - gamma,
        Cr3bpLibrationPointId::L3 => gamma,
        _ => {
            return Err(LeibnizError::validation(
                "a is only defined for collinear libration points",
            ));
        }
    })
}

fn collinear_cn(mu: f64, id: Cr3bpLibrationPointId, gamma: f64, n: usize) -> LeibnizResult<f64> {
    let sign_n = if n.is_multiple_of(2) { 1.0 } else { -1.0 };
    Ok(match id {
        Cr3bpLibrationPointId::L1 => {
            (mu + sign_n * (1.0 - mu) * gamma.powi((n + 1) as i32)
                / (1.0 - gamma).powi((n + 1) as i32))
                / gamma.powi(3)
        }
        Cr3bpLibrationPointId::L2 => {
            (sign_n * mu
                + sign_n * (1.0 - mu) * gamma.powi((n + 1) as i32)
                    / (1.0 + gamma).powi((n + 1) as i32))
                / gamma.powi(3)
        }
        Cr3bpLibrationPointId::L3 => {
            sign_n
                * ((1.0 - mu)
                    + mu * gamma.powi((n + 1) as i32) / (1.0 + gamma).powi((n + 1) as i32))
                / gamma.powi(3)
        }
        _ => {
            return Err(LeibnizError::validation(
                "c_n is only defined for collinear libration points",
            ));
        }
    })
}

fn collinear_linear_modes(cn_coeffs: &[f64]) -> LeibnizResult<(f64, f64, f64)> {
    let c2 = cn_coeffs
        .get(2)
        .copied()
        .ok_or_else(|| LeibnizError::Runtime("missing c2 coefficient".into()))?;
    let omega2_expected = c2.sqrt();
    let mut a = [0.0; 36];
    set_block4(
        &mut a,
        [
            [0.0, 1.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0, 1.0],
            [2.0 * c2, 0.0, 0.0, 1.0],
            [0.0, -c2, -1.0, 0.0],
        ],
    );
    a[4 * 6 + 5] = omega2_expected;
    a[5 * 6 + 4] = -omega2_expected;
    let eig = eigenvalue_decomposition(&a, 1.0e-12, false)?;
    let mut reals = Vec::new();
    let mut imags = Vec::new();
    for value in eig.eigenvalues {
        if value.im.abs() < 1.0e-10 {
            reals.push(value.re.abs());
        } else {
            imags.push(value.im.abs());
        }
    }
    if reals.is_empty() || imags.len() < 2 {
        return Err(LeibnizError::Runtime(
            "failed to classify collinear linear modes".into(),
        ));
    }
    reals.sort_by(|a, b| a.total_cmp(b));
    imags.sort_by(|a, b| a.total_cmp(b));
    imags.dedup_by(|a, b| (*a - *b).abs() < 1.0e-8);
    if imags.len() < 2 {
        return Err(LeibnizError::Runtime(
            "expected two distinct imaginary frequencies for collinear point".into(),
        ));
    }
    let idx_vert = imags
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            (*a - omega2_expected)
                .abs()
                .total_cmp(&(*b - omega2_expected).abs())
        })
        .map(|(idx, _)| idx)
        .unwrap_or(0);
    let omega2 = imags[idx_vert];
    let omega1 = imags[1 - idx_vert];
    Ok((
        reals[reals.len() - 1],
        omega1.max(omega2),
        omega1.min(omega2),
    ))
}

fn collinear_normal_form_transform(
    c2: f64,
    linear_modes: (f64, f64, f64),
) -> LeibnizResult<([[C64; 6]; 6], [[C64; 6]; 6])> {
    let (lambda1, omega1, omega2) = linear_modes;
    let term_lambda = (4.0 + 3.0 * c2) * lambda1.powi(2);
    let term_omega = (4.0 + 3.0 * c2) * omega1.powi(2);
    let base_term = 4.0 + 5.0 * c2 - 6.0 * c2.powi(2);
    let expr1 = 2.0 * lambda1 * (term_lambda + base_term);
    let expr2 = omega1 * (term_omega - base_term);
    if expr1 <= 0.0 || expr2 <= 0.0 {
        return Err(LeibnizError::Runtime(
            "invalid collinear normal-form scale factor".into(),
        ));
    }
    let s1 = expr1.sqrt();
    let s2 = expr2.sqrt();
    let sqrt_omega2 = if omega2.abs() < 1.0e-12 {
        1.0e-6
    } else {
        omega2.sqrt()
    };
    let mut c = Matrix6::<f64>::zeros();
    c[(0, 0)] = 2.0 * lambda1 / s1;
    c[(0, 3)] = -2.0 * lambda1 / s1;
    c[(0, 4)] = 2.0 * omega1 / s2;
    c[(1, 0)] = (lambda1.powi(2) - 2.0 * c2 - 1.0) / s1;
    c[(1, 1)] = (-omega1.powi(2) - 2.0 * c2 - 1.0) / s2;
    c[(1, 3)] = (lambda1.powi(2) - 2.0 * c2 - 1.0) / s1;
    c[(2, 2)] = 1.0 / sqrt_omega2;
    c[(3, 0)] = (lambda1.powi(2) + 2.0 * c2 + 1.0) / s1;
    c[(3, 1)] = (-omega1.powi(2) + 2.0 * c2 + 1.0) / s2;
    c[(3, 3)] = (lambda1.powi(2) + 2.0 * c2 + 1.0) / s1;
    c[(4, 0)] = (lambda1.powi(3) + (1.0 - 2.0 * c2) * lambda1) / s1;
    c[(4, 3)] = (-lambda1.powi(3) - (1.0 - 2.0 * c2) * lambda1) / s1;
    c[(4, 4)] = (-omega1.powi(3) + (1.0 - 2.0 * c2) * omega1) / s2;
    c[(5, 5)] = sqrt_omega2;
    let c_inv = c.try_inverse().ok_or_else(|| {
        LeibnizError::Runtime("failed to invert collinear normal-form transform".into())
    })?;
    Ok((matrix_to_complex(&c), matrix_to_complex(&c_inv)))
}

fn triangular_sign(id: Cr3bpLibrationPointId) -> LeibnizResult<f64> {
    Ok(match id {
        Cr3bpLibrationPointId::L4 => 1.0,
        Cr3bpLibrationPointId::L5 => -1.0,
        _ => {
            return Err(LeibnizError::validation(
                "triangular sign is only defined for L4/L5",
            ));
        }
    })
}

fn triangular_a(mu: f64, sign: f64) -> f64 {
    sign * 3.0 * (3.0_f64).sqrt() / 4.0 * (1.0 - 2.0 * mu)
}

fn triangular_linear_modes(mu: f64, _sign: f64) -> LeibnizResult<(f64, f64, f64)> {
    let disc = 1.0 - 27.0 * mu * (1.0 - mu);
    if disc <= 0.0 {
        return Err(LeibnizError::Runtime(
            "triangular points are linearly unstable for this mass ratio".into(),
        ));
    }
    let root = disc.sqrt();
    let omega1 = ((1.0 + root) * 0.5).sqrt();
    let omega2 = -((1.0 - root) * 0.5).sqrt();
    let omega_z = 1.0;
    if !(omega1.powi(2) > 0.5 && omega2.powi(2) < 0.5) {
        return Err(LeibnizError::Runtime(format!(
            "triangular planar frequencies violate ordering: omega1={omega1}, omega2={omega2}"
        )));
    }
    Ok((omega1, omega2, omega_z))
}

fn triangular_normal_form_transform(
    mu: f64,
    sign: f64,
    linear_modes: (f64, f64, f64),
) -> LeibnizResult<([[C64; 6]; 6], [[C64; 6]; 6])> {
    let a_term = triangular_a(mu, sign);
    let (omega1, omega2, omega_z) = linear_modes;
    let u1_planar = [
        a_term,
        -omega1.powi(2) - 0.75,
        -omega1.powi(2) + 0.75,
        a_term,
    ];
    let u2_planar = [
        a_term,
        -omega2.powi(2) - 0.75,
        -omega2.powi(2) + 0.75,
        a_term,
    ];
    let v1_planar = [
        2.0 * omega1,
        0.0,
        a_term * omega1,
        -omega1.powi(3) + 1.25 * omega1,
    ];
    let v2_planar = [
        2.0 * omega2,
        0.0,
        a_term * omega2,
        -omega2.powi(3) + 1.25 * omega2,
    ];
    let mut eigvs = Matrix6::<f64>::zeros();
    assign_planar(&mut eigvs, 0, &u1_planar);
    assign_planar(&mut eigvs, 1, &u2_planar);
    eigvs[(2, 2)] = 1.0 / omega_z.abs().sqrt();
    assign_planar(&mut eigvs, 3, &v1_planar);
    assign_planar(&mut eigvs, 4, &v2_planar);
    eigvs[(5, 5)] = omega_z.abs().sqrt();
    let scales = [
        d_omega(omega1).sqrt(),
        d_omega(omega2).sqrt(),
        1.0,
        d_omega(omega1).sqrt(),
        d_omega(omega2).sqrt(),
        1.0,
    ];
    let s_inv = Matrix6::from_diagonal(&nalgebra::SVector::<f64, 6>::from_iterator(
        scales.into_iter().map(|value| 1.0 / value),
    ));
    let c = eigvs.transpose() * s_inv;
    let c_inv = c.try_inverse().ok_or_else(|| {
        LeibnizError::Runtime("failed to invert triangular normal-form transform".into())
    })?;
    Ok((matrix_to_complex(&c), matrix_to_complex(&c_inv)))
}

fn d_omega(omega: f64) -> f64 {
    omega * (2.0 * omega.powi(4) + 0.5 * omega.powi(2) - 0.75)
}

fn assign_planar(matrix: &mut Matrix6<f64>, row: usize, values: &[f64; 4]) {
    for (idx, col) in [0usize, 1, 3, 4].into_iter().enumerate() {
        matrix[(row, col)] = values[idx];
    }
}

fn matrix_to_complex(matrix: &Matrix6<f64>) -> [[C64; 6]; 6] {
    let mut out = [[C64::new(0.0, 0.0); 6]; 6];
    for row in 0..6 {
        for col in 0..6 {
            out[row][col] = C64::new(matrix[(row, col)], 0.0);
        }
    }
    out
}

fn set_block4(target: &mut [f64; 36], block: [[f64; 4]; 4]) {
    for row in 0..4 {
        for col in 0..4 {
            target[row * 6 + col] = block[row][col];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU: f64 = 0.012150585609624;

    #[test]
    fn earth_moon_l1_position_matches_reference() {
        let point = libration_point(MU, Cr3bpLibrationPointId::L1).unwrap();
        assert!((point.position_rot_nd[0] - 0.8369151258197125).abs() < 1.0e-10);
    }

    #[test]
    fn collinear_point_data_builds_normal_form_inputs() {
        let point = collinear_point_data(MU, Cr3bpLibrationPointId::L1, 6).unwrap();
        assert!(point.gamma > 0.0);
        assert!(point.cn(2) > 0.0);
    }

    #[test]
    fn triangular_point_data_uses_expected_planar_frequencies() {
        let point = triangular_point_data(MU, Cr3bpLibrationPointId::L4).unwrap();
        assert!((point.linear_modes.2 - 1.0).abs() < 1.0e-12);
        assert!(point.linear_modes.0 > 0.0);
        assert!(point.linear_modes.1 < 0.0);
    }

    #[test]
    fn tiny_mu_libration_points_still_compute_positions() {
        let points = libration_points(6.552617160741009e-9).unwrap();
        assert_eq!(points.len(), 5);
        assert!(points.iter().all(|point| {
            point.position_rot_nd.iter().all(|value| value.is_finite()) && point.jacobi.is_finite()
        }));
    }

    #[test]
    fn libration_point_mode_failure_is_typed_absence_or_error_never_nan_success() {
        assert!(
            Cr3bpLinearModes::new(Some(f64::NAN), [1.0, 2.0]).is_err(),
            "invalid available modes must be a typed error"
        );

        let points = libration_points(6.552617160741009e-9)
            .expect("tiny-mu positions remain valid even when a mode solve is unavailable");
        for point in points {
            let Some(modes) = point.linear_modes else {
                continue;
            };
            assert!(modes.real().is_none_or(f64::is_finite));
            assert!(modes.oscillatory().into_iter().all(f64::is_finite));
        }
    }
}
