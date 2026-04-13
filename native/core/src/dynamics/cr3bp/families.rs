use super::equilibria::{Cr3bpLibrationPointId, collinear_point_data, collinear_won_primary};
use crate::{
    dynamics::{
        correctors::{
            CorrectionRequest, CorrectionService,
            types::{CorrectionSpec, Cr3bpPeriodicOrbitCorrectionSpec},
        },
        dynamics::{Cr3bpScaling, DynamicsModel, cr3bp::Cr3bp},
        events::SurfaceEvent,
        integrators::{IntegratorConfig, IntegratorMethod},
        poincare::singlehit::{SingleHitSearchSpec, find_crossing_in_window},
        propagation::EventOptions,
    },
    environment::coordinates::cr3bp::{crtbp_energy, energy_to_jacobi},
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpPeriodicOrbitFamily {
    Halo,
    Lyapunov,
    Vertical,
}

impl Cr3bpPeriodicOrbitFamily {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Halo => "halo",
            Self::Lyapunov => "lyapunov",
            Self::Vertical => "vertical",
        }
    }

    pub fn parse(value: &str) -> LeibnizResult<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "halo" => Ok(Self::Halo),
            "lyapunov" => Ok(Self::Lyapunov),
            "vertical" => Ok(Self::Vertical),
            other => Err(LeibnizError::validation(format!(
                "unsupported CR3BP family '{other}'"
            ))),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpZenith {
    Northern,
    Southern,
}

impl Cr3bpZenith {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Northern => "northern",
            Self::Southern => "southern",
        }
    }

    pub fn sign(self) -> f64 {
        match self {
            Self::Northern => 1.0,
            Self::Southern => -1.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct OrbitFamilySeedRequest {
    pub mu: f64,
    pub family: Cr3bpPeriodicOrbitFamily,
    pub libration_point: Cr3bpLibrationPointId,
    pub amplitude_x: Option<f64>,
    pub amplitude_y: Option<f64>,
    pub amplitude_z: Option<f64>,
    pub zenith: Cr3bpZenith,
    pub target_jacobi: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
pub struct CorrectedInitialCondition {
    pub initial_state: [f64; 6],
    pub half_period: f64,
    pub period_nd: f64,
    pub jacobi: f64,
}

pub(crate) fn lyapunov_seed(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    amplitude_x: f64,
) -> LeibnizResult<[f64; 6]> {
    if !amplitude_x.is_finite() || amplitude_x <= 0.0 {
        return Err(LeibnizError::validation(
            "amplitude_x must be finite and > 0",
        ));
    }
    let point = collinear_point_data(mu, libration_point, 4)?;
    let x_li =
        crate::dynamics::hamiltonian::transforms::local_to_synodic_collinear(&point, &[0.0; 6])[0];
    let c2 = point.cn(2);
    let nu_1 = point.linear_modes.1;
    let a = 2.0 * c2 + 1.0;
    let tau = -(nu_1.powi(2) + a) / (2.0 * nu_1);
    let displacement = [amplitude_x, 0.0, 0.0, 0.0, amplitude_x * nu_1 * tau, 0.0];
    Ok([
        x_li + displacement[0],
        0.0,
        0.0,
        displacement[3],
        displacement[4],
        0.0,
    ])
}

pub(crate) fn halo_seed(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    amplitude_z: f64,
    zenith: Cr3bpZenith,
) -> LeibnizResult<[f64; 6]> {
    if !amplitude_z.is_finite() || amplitude_z <= 0.0 {
        return Err(LeibnizError::validation(
            "amplitude_z must be finite and > 0",
        ));
    }
    let point = collinear_point_data(mu, libration_point, 4)?;
    let (won, primary) = collinear_won_primary(libration_point, mu)?;
    let coeffs = collinear_third_order_coefficients(&point)?;
    let lam = point.linear_modes.1;
    let delta = lam.powi(2) - point.cn(2);
    let amplitude_x = ((-delta - coeffs.l2 * amplitude_z.powi(2)) / coeffs.l1).sqrt();
    let tau1: f64 = 0.0;
    let deltan = -zenith.sign();
    let x = coeffs.a21 * amplitude_x.powi(2) + coeffs.a22 * amplitude_z.powi(2)
        - amplitude_x * tau1.cos()
        + (coeffs.a23 * amplitude_x.powi(2) - coeffs.a24 * amplitude_z.powi(2))
            * (2.0 * tau1).cos()
        + (coeffs.a31 * amplitude_x.powi(3) - coeffs.a32 * amplitude_x * amplitude_z.powi(2))
            * (3.0 * tau1).cos();
    let y = coeffs.k * amplitude_x * tau1.sin()
        + (coeffs.b21 * amplitude_x.powi(2) - coeffs.b22 * amplitude_z.powi(2))
            * (2.0 * tau1).sin()
        + (coeffs.b31 * amplitude_x.powi(3) - coeffs.b32 * amplitude_x * amplitude_z.powi(2))
            * (3.0 * tau1).sin();
    let z = deltan * amplitude_z * tau1.cos()
        + deltan * coeffs.d21 * amplitude_x * amplitude_z * ((2.0 * tau1).cos() - 3.0)
        + deltan
            * (coeffs.d32 * amplitude_z * amplitude_x.powi(2) - coeffs.d31 * amplitude_z.powi(3))
            * (3.0 * tau1).cos();
    let xdot = lam * amplitude_x * tau1.sin()
        - 2.0
            * lam
            * (coeffs.a23 * amplitude_x.powi(2) - coeffs.a24 * amplitude_z.powi(2))
            * (2.0 * tau1).sin()
        - 3.0
            * lam
            * (coeffs.a31 * amplitude_x.powi(3) - coeffs.a32 * amplitude_x * amplitude_z.powi(2))
            * (3.0 * tau1).sin();
    let ydot = lam
        * (coeffs.k * amplitude_x * tau1.cos()
            + 2.0
                * (coeffs.b21 * amplitude_x.powi(2) - coeffs.b22 * amplitude_z.powi(2))
                * (2.0 * tau1).cos()
            + 3.0
                * (coeffs.b31 * amplitude_x.powi(3)
                    - coeffs.b32 * amplitude_x * amplitude_z.powi(2))
                * (3.0 * tau1).cos());
    let zdot = -lam * deltan * amplitude_z * tau1.sin()
        - 2.0 * lam * deltan * coeffs.d21 * amplitude_x * amplitude_z * (2.0 * tau1).sin()
        - 3.0
            * lam
            * deltan
            * (coeffs.d32 * amplitude_z * amplitude_x.powi(2) - coeffs.d31 * amplitude_z.powi(3))
            * (3.0 * tau1).sin();
    Ok([
        primary + point.gamma * (-won + x),
        -point.gamma * y,
        point.gamma * z,
        point.gamma * xdot,
        point.gamma * ydot,
        point.gamma * zdot,
    ])
}

pub(crate) fn vertical_seed(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    amplitude_z: f64,
) -> LeibnizResult<[f64; 6]> {
    if !amplitude_z.is_finite() || amplitude_z <= 0.0 {
        return Err(LeibnizError::validation(
            "amplitude_z must be finite and > 0",
        ));
    }
    let point = collinear_point_data(mu, libration_point, 4)?;
    let (won, primary) = collinear_won_primary(libration_point, mu)?;
    let coeffs = collinear_third_order_coefficients(&point)?;
    let lam = point.linear_modes.1;
    let amplitude_x: f64 = 0.0;
    let amplitude_z_norm = amplitude_z / point.gamma;
    let tau1: f64 = 0.0;
    let sigma = -won;
    let omega = 1.0 + coeffs.s2 * amplitude_z_norm.powi(2);
    let x = coeffs.a21 * amplitude_x.powi(2) + coeffs.a22 * amplitude_z_norm.powi(2)
        - amplitude_x * tau1.cos()
        + (coeffs.a23 * amplitude_x.powi(2) - coeffs.a24 * amplitude_z_norm.powi(2))
            * (2.0 * tau1).cos()
        + (coeffs.a31 * amplitude_x.powi(3) - coeffs.a32 * amplitude_x * amplitude_z_norm.powi(2))
            * (3.0 * tau1).cos();
    let y = coeffs.k * amplitude_x * tau1.sin()
        + (coeffs.b21 * amplitude_x.powi(2) - coeffs.b22 * amplitude_z_norm.powi(2))
            * (2.0 * tau1).sin()
        + (coeffs.b31 * amplitude_x.powi(3) - coeffs.b32 * amplitude_x * amplitude_z_norm.powi(2))
            * (3.0 * tau1).sin();
    let z = sigma
        * (amplitude_z_norm * tau1.cos()
            + coeffs.d21 * amplitude_x * amplitude_z_norm * ((2.0 * tau1).cos() - 3.0)
            + (coeffs.d32 * amplitude_x.powi(2) * amplitude_z_norm
                - coeffs.d31 * amplitude_z_norm.powi(3))
                * (3.0 * tau1).cos());
    let xdot = (lam * amplitude_x * tau1.sin()
        - 2.0
            * lam
            * (coeffs.a23 * amplitude_x.powi(2) - coeffs.a24 * amplitude_z_norm.powi(2))
            * (2.0 * tau1).sin()
        - 3.0
            * lam
            * (coeffs.a31 * amplitude_x.powi(3)
                - coeffs.a32 * amplitude_x * amplitude_z_norm.powi(2))
            * (3.0 * tau1).sin())
        * omega;
    let ydot = (lam
        * (coeffs.k * amplitude_x * tau1.cos()
            + 2.0
                * (coeffs.b21 * amplitude_x.powi(2) - coeffs.b22 * amplitude_z_norm.powi(2))
                * (2.0 * tau1).cos()
            + 3.0
                * (coeffs.b31 * amplitude_x.powi(3)
                    - coeffs.b32 * amplitude_x * amplitude_z_norm.powi(2))
                * (3.0 * tau1).cos()))
        * omega;
    let zdot = (sigma
        * (-lam * amplitude_z_norm * tau1.sin()
            - 2.0 * lam * coeffs.d21 * amplitude_x * amplitude_z_norm * (2.0 * tau1).sin()
            - 3.0
                * lam
                * (coeffs.d32 * amplitude_x.powi(2) * amplitude_z_norm
                    - coeffs.d31 * amplitude_z_norm.powi(3))
                * (3.0 * tau1).sin()))
        * omega;
    Ok([
        primary + point.gamma * (-won + x),
        -point.gamma * y,
        point.gamma * z,
        point.gamma * xdot,
        point.gamma * ydot,
        point.gamma * zdot,
    ])
}

pub fn lissajous_seed(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    amplitude_y: f64,
    amplitude_z: f64,
    phi: f64,
    psi: f64,
) -> LeibnizResult<[f64; 6]> {
    if !amplitude_y.is_finite() || amplitude_y <= 0.0 {
        return Err(LeibnizError::validation(
            "amplitude_y must be finite and > 0",
        ));
    }
    if !amplitude_z.is_finite() || amplitude_z <= 0.0 {
        return Err(LeibnizError::validation(
            "amplitude_z must be finite and > 0",
        ));
    }
    if !phi.is_finite() || !psi.is_finite() {
        return Err(LeibnizError::validation("phi and psi must be finite"));
    }

    let point = collinear_point_data(mu, libration_point, 4)?;
    let (won, primary) = collinear_won_primary(libration_point, mu)?;
    let coeffs = collinear_third_order_coefficients(&point)?;
    let lam = point.linear_modes.1;
    let nu = point.cn(2).sqrt();
    let ay = amplitude_y / point.gamma;
    let az = amplitude_z / point.gamma;
    let ax = ay / coeffs.k;
    let tau1 = phi;
    let tau2 = psi;

    let x = coeffs.a21 * ax.powi(2) + coeffs.a22 * az.powi(2) - ax * tau1.cos()
        + (coeffs.a23 * ax.powi(2) - coeffs.a24 * az.powi(2)) * (2.0 * tau1).cos()
        + (coeffs.a31 * ax.powi(3) - coeffs.a32 * ax * az.powi(2)) * (3.0 * tau1).cos();
    let y = coeffs.k * ax * tau1.sin()
        + (coeffs.b21 * ax.powi(2) - coeffs.b22 * az.powi(2)) * (2.0 * tau1).sin()
        + (coeffs.b31 * ax.powi(3) - coeffs.b32 * ax * az.powi(2)) * (3.0 * tau1).sin();
    let z = won
        * (az * tau2.cos()
            + coeffs.d21 * ax * az * ((2.0 * tau2).cos() - 3.0)
            + (coeffs.d32 * ax.powi(2) * az - coeffs.d31 * az.powi(3)) * (3.0 * tau2).cos());
    let xdot = (ax * tau1.sin()
        - 2.0 * (coeffs.a23 * ax.powi(2) - coeffs.a24 * az.powi(2)) * (2.0 * tau1).sin()
        - 3.0 * (coeffs.a31 * ax.powi(3) - coeffs.a32 * ax * az.powi(2)) * (3.0 * tau1).sin())
        * lam;
    let ydot = (coeffs.k * ax * tau1.cos()
        + 2.0 * (coeffs.b21 * ax.powi(2) - coeffs.b22 * az.powi(2)) * (2.0 * tau1).cos()
        + 3.0 * (coeffs.b31 * ax.powi(3) - coeffs.b32 * ax * az.powi(2)) * (3.0 * tau1).cos())
        * lam;
    let zdot = won
        * (-az * tau2.sin()
            - 2.0 * coeffs.d21 * ax * az * (2.0 * tau2).sin()
            - 3.0 * (coeffs.d32 * ax.powi(2) * az - coeffs.d31 * az.powi(3)) * (3.0 * tau2).sin())
        * nu;

    Ok([
        primary + point.gamma * (-won + x),
        -point.gamma * y,
        point.gamma * z,
        point.gamma * xdot,
        point.gamma * ydot,
        point.gamma * zdot,
    ])
}

fn estimate_half_period(
    mu: f64,
    family: Cr3bpPeriodicOrbitFamily,
    initial_state: [f64; 6],
) -> LeibnizResult<Option<f64>> {
    let surface = match family {
        Cr3bpPeriodicOrbitFamily::Halo | Cr3bpPeriodicOrbitFamily::Lyapunov => {
            SurfaceEvent::Plane {
                component: 1,
                value: 0.0,
                direction: None,
            }
        }
        Cr3bpPeriodicOrbitFamily::Vertical => SurfaceEvent::Plane {
            component: 2,
            value: 0.0,
            direction: None,
        },
    };
    let model = Cr3bp::new(mu, Option::<Cr3bpScaling>::None);
    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let mut spec = SingleHitSearchSpec::default();
    spec.t0_offset = 1.0e-3;
    find_crossing_in_window(
        &mut rhs,
        &initial_state,
        surface,
        1.0e-3,
        2.0 * std::f64::consts::PI,
        spec,
    )
    .map(|hit| hit.map(|row| row.time))
}

pub(crate) fn corrected_initial_condition(
    request: OrbitFamilySeedRequest,
) -> LeibnizResult<CorrectedInitialCondition> {
    let initial_state = initial_seed(request)?;
    let spec = correction_spec(request, initial_state)?;
    let correction_request =
        CorrectionRequest::from_spec(CorrectionSpec::Cr3bpPeriodicOrbit(spec))?;
    let result = CorrectionService::run(correction_request)?;
    let mut corrected = [0.0; 6];
    corrected.copy_from_slice(&result.corrected_state);
    let period_nd = 2.0 * result.half_period;
    let jacobi = energy_to_jacobi(crtbp_energy(&corrected, request.mu));
    Ok(CorrectedInitialCondition {
        initial_state: corrected,
        half_period: result.half_period,
        period_nd,
        jacobi,
    })
}

pub(crate) fn propagate_periodic_orbit(
    mu: f64,
    initial_state: [f64; 6],
    period: f64,
    propagation_steps: usize,
) -> LeibnizResult<Vec<[f64; 6]>> {
    if propagation_steps == 0 {
        return Err(LeibnizError::validation(
            "propagation_steps must be greater than zero",
        ));
    }

    let t_eval: Vec<f64> = (0..=propagation_steps)
        .map(|idx| period * idx as f64 / propagation_steps as f64)
        .collect();
    let prepared = crate::dynamics::dynamics::cr3bp::prepare_runtime(mu, None)?;
    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
    let result = crate::dynamics::integrators::dispatch(
        periodic_orbit_integrator_config(),
        &mut rhs,
        &initial_state,
        &t_eval,
        false,
        None,
        &EventOptions::default(),
    )?;
    unpack_periodic_orbit_states(&result.states_flat)
}

pub(crate) fn initial_seed(request: OrbitFamilySeedRequest) -> LeibnizResult<[f64; 6]> {
    match request.family {
        Cr3bpPeriodicOrbitFamily::Halo => halo_seed(
            request.mu,
            request.libration_point,
            request
                .amplitude_z
                .ok_or_else(|| LeibnizError::validation("halo seeds require amplitude_z"))?,
            request.zenith,
        ),
        Cr3bpPeriodicOrbitFamily::Lyapunov => lyapunov_seed(
            request.mu,
            request.libration_point,
            request
                .amplitude_x
                .ok_or_else(|| LeibnizError::validation("lyapunov seeds require amplitude_x"))?,
        ),
        Cr3bpPeriodicOrbitFamily::Vertical => vertical_seed(
            request.mu,
            request.libration_point,
            request
                .amplitude_z
                .ok_or_else(|| LeibnizError::validation("vertical seeds require amplitude_z"))?,
        ),
    }
}

pub(crate) fn correction_spec(
    request: OrbitFamilySeedRequest,
    initial_state: [f64; 6],
) -> LeibnizResult<Cr3bpPeriodicOrbitCorrectionSpec> {
    let mut spec = match request.family {
        Cr3bpPeriodicOrbitFamily::Halo => {
            Cr3bpPeriodicOrbitCorrectionSpec::halo(request.mu, initial_state)
        }
        Cr3bpPeriodicOrbitFamily::Lyapunov => {
            Cr3bpPeriodicOrbitCorrectionSpec::lyapunov(request.mu, initial_state)
        }
        Cr3bpPeriodicOrbitFamily::Vertical => {
            Cr3bpPeriodicOrbitCorrectionSpec::vertical(request.mu, initial_state)
        }
    };
    spec.target_jacobi = request.target_jacobi;
    if let Some(guess) = estimate_half_period(request.mu, request.family, initial_state)? {
        spec.half_period_guess = Some(guess);
        spec.half_period_window = Some((0.5 * guess).clamp(0.5, 2.0));
    }
    if matches!(request.family, Cr3bpPeriodicOrbitFamily::Lyapunov) {
        spec.line_search.enabled = false;
    }
    Ok(spec)
}

fn periodic_orbit_integrator_config() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 8,
        rtol: 1.0e-10,
        atol: 1.0e-10,
        max_step: 1.0e-2,
        min_step: 1.0e-12,
        max_steps: crate::dynamics::propagation::MAX_INTEGRATOR_STEPS,
    }
}

fn unpack_periodic_orbit_states(flat: &[f64]) -> LeibnizResult<Vec<[f64; 6]>> {
    if flat.len() % 6 != 0 {
        return Err(LeibnizError::Runtime("state history is not 6D".into()));
    }
    Ok(flat
        .chunks_exact(6)
        .map(|chunk| {
            let mut out = [0.0; 6];
            out.copy_from_slice(chunk);
            out
        })
        .collect())
}

struct CollinearThirdOrderCoefficients {
    k: f64,
    a21: f64,
    a22: f64,
    a23: f64,
    a24: f64,
    b21: f64,
    b22: f64,
    d21: f64,
    a31: f64,
    a32: f64,
    b31: f64,
    b32: f64,
    d31: f64,
    d32: f64,
    s2: f64,
    l1: f64,
    l2: f64,
}

fn collinear_third_order_coefficients(
    point: &crate::dynamics::hamiltonian::point::CollinearPointData,
) -> LeibnizResult<CollinearThirdOrderCoefficients> {
    let c2 = point.cn(2);
    let c3 = point.cn(3);
    let c4 = point.cn(4);
    let lam = point.linear_modes.1;
    let k = 2.0 * lam / (lam.powi(2) + 1.0 - c2);
    let d1 = (3.0 * lam.powi(2) / k) * (k * (6.0 * lam.powi(2) - 1.0) - 2.0 * lam);
    let d2 = (8.0 * lam.powi(2) / k) * (k * (11.0 * lam.powi(2) - 1.0) - 2.0 * lam);
    if d1.abs() < 1.0e-14 || d2.abs() < 1.0e-14 {
        return Err(LeibnizError::Runtime(
            "degenerate Richardson seed coefficients".into(),
        ));
    }
    let a21 = 3.0 * c3 * (k.powi(2) - 2.0) / (4.0 * (1.0 + 2.0 * c2));
    let a22 = 3.0 * c3 / (4.0 * (1.0 + 2.0 * c2));
    let a23 =
        -(3.0 * c3 * lam / (4.0 * k * d1)) * (3.0 * k.powi(3) * lam - 6.0 * k * (k - lam) + 4.0);
    let a24 = -(3.0 * c3 * lam / (4.0 * k * d1)) * (2.0 + 3.0 * k * lam);
    let b21 = -(3.0 * c3 * lam / (2.0 * d1)) * (3.0 * k * lam - 4.0);
    let b22 = 3.0 * c3 * lam / d1;
    let d21 = -c3 / (2.0 * lam.powi(2));
    let a31 = -(9.0 * lam / (4.0 * d2)) * (4.0 * c3 * (k * a23 - b21) + k * c4 * (4.0 + k.powi(2)))
        + ((9.0 * lam.powi(2) + 1.0 - c2) / (2.0 * d2))
            * (3.0 * c3 * (2.0 * a23 - k * b21) + c4 * (2.0 + 3.0 * k.powi(2)));
    let a32 = -(1.0 / d2)
        * ((9.0 * lam / 4.0) * (4.0 * c3 * (k * a24 - b22) + k * c4)
            + 1.5 * (9.0 * lam.powi(2) + 1.0 - c2) * (c3 * (k * b22 + d21 - 2.0 * a24) - c4));
    let b31 = 0.375 / d2
        * (8.0 * lam * (3.0 * c3 * (k * b21 - 2.0 * a23) - c4 * (2.0 + 3.0 * k.powi(2)))
            + (9.0 * lam.powi(2) + 1.0 + 2.0 * c2)
                * (4.0 * c3 * (k * a23 - b21) + k * c4 * (4.0 + k.powi(2))));
    let b32 = (1.0 / d2)
        * (9.0 * lam * (c3 * (k * b22 + d21 - 2.0 * a24) - c4)
            + 0.375 * (9.0 * lam.powi(2) + 1.0 + 2.0 * c2) * (4.0 * c3 * (k * a24 - b22) + k * c4));
    let d31 = 3.0 / (64.0 * lam.powi(2)) * (4.0 * c3 * a24 + c4);
    let d32 = 3.0 / (64.0 * lam.powi(2)) * (4.0 * c3 * (a23 - d21) + c4 * (4.0 + k.powi(2)));
    let s1 = (1.0 / (2.0 * lam * (lam * (1.0 + k.powi(2)) - 2.0 * k)))
        * (1.5 * c3 * (2.0 * a21 * (k.powi(2) - 2.0) - a23 * (k.powi(2) + 2.0) - 2.0 * k * b21)
            - 0.375 * c4 * (3.0 * k.powi(4) - 8.0 * k.powi(2) + 8.0));
    let s2 = (1.0 / (2.0 * lam * (lam * (1.0 + k.powi(2)) - 2.0 * k)))
        * (1.5
            * c3
            * (2.0 * a22 * (k.powi(2) - 2.0)
                + a24 * (k.powi(2) + 2.0)
                + 2.0 * k * b22
                + 5.0 * d21)
            + 0.375 * c4 * (12.0 - k.powi(2)));
    let a1 = -1.5 * c3 * (2.0 * a21 + a23 + 5.0 * d21) - 0.375 * c4 * (12.0 - k.powi(2));
    let a2 = 1.5 * c3 * (a24 - 2.0 * a22) + 1.125 * c4;
    let l1 = a1 + 2.0 * lam.powi(2) * s1;
    let l2 = a2 + 2.0 * lam.powi(2) * s2;
    Ok(CollinearThirdOrderCoefficients {
        k,
        a21,
        a22,
        a23,
        a24,
        b21,
        b22,
        d21,
        a31,
        a32,
        b31,
        b32,
        d31,
        d32,
        s2,
        l1,
        l2,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU: f64 = 0.012150585609624;

    #[test]
    fn lyapunov_seed_is_finite() {
        let seed = lyapunov_seed(MU, Cr3bpLibrationPointId::L1, 0.01).unwrap();
        assert!(seed.into_iter().all(f64::is_finite));
    }

    #[test]
    fn halo_seed_is_finite() {
        let seed = halo_seed(MU, Cr3bpLibrationPointId::L1, 0.01, Cr3bpZenith::Northern).unwrap();
        assert!(seed.into_iter().all(f64::is_finite));
    }

    #[test]
    fn lissajous_seed_is_finite() {
        let seed = lissajous_seed(MU, Cr3bpLibrationPointId::L1, 0.01, 0.01, 0.0, 0.0).unwrap();
        assert!(seed.into_iter().all(f64::is_finite));
    }
}
