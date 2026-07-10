use super::{
    operators::DenseJacobian,
    request::Cr3bpPeriodicOrbitCorrectionRequest,
    types::{CorrectionResult, Cr3bpPeriodicOrbitFamily},
};
use crate::{
    dynamics::{
        dynamics::{
            Cr3bpScaling, DynamicsModel,
            cr3bp::{Cr3bp, Cr3bpVariational},
        },
        events::{SectionHit, SurfaceEvent},
        poincare::singlehit::find_crossing_with_guess,
    },
    environment::coordinates::cr3bp::{crtbp_energy, energy_to_jacobi},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) const X: usize = 0;
pub(crate) const Y: usize = 1;
pub(crate) const Z: usize = 2;
pub(crate) const VX: usize = 3;
pub(crate) const VY: usize = 4;
pub(crate) const VZ: usize = 5;
pub(crate) const TARGET_JACOBI_INDEX: usize = 6;

#[derive(Clone)]
pub(crate) struct FamilyDefinition {
    pub control_indices: Vec<usize>,
    pub residual_indices: Vec<usize>,
    pub target: Vec<f64>,
    pub surface: SurfaceEvent,
    pub finite_difference_jacobian: bool,
    extra_jacobian: Option<ExtraJacobianKind>,
}

#[derive(Clone, Copy)]
enum ExtraJacobianKind {
    HaloQuadratic,
}

pub(crate) fn family_definition(
    family: Cr3bpPeriodicOrbitFamily,
    target_jacobi: Option<f64>,
) -> LeibnizResult<FamilyDefinition> {
    let (
        mut control_indices,
        residual_indices,
        target,
        surface,
        finite_difference_jacobian,
        extra_jacobian,
        continuation_index,
    ) = match family {
        Cr3bpPeriodicOrbitFamily::Halo => (
            vec![X, VY],
            vec![VX, VZ],
            vec![0.0, 0.0],
            SurfaceEvent::plane(6, Y, 0.0)?,
            false,
            Some(ExtraJacobianKind::HaloQuadratic),
            Z,
        ),
        Cr3bpPeriodicOrbitFamily::Lyapunov => (
            vec![VY, VZ],
            vec![VX, Z],
            vec![0.0, 0.0],
            SurfaceEvent::plane(6, Y, 0.0)?,
            false,
            None,
            X,
        ),
        Cr3bpPeriodicOrbitFamily::Vertical => (
            vec![VZ, VY],
            vec![VX, Y],
            vec![0.0, 0.0],
            SurfaceEvent::plane(6, Z, 0.0)?,
            true,
            None,
            Z,
        ),
    };
    if target_jacobi.is_some() {
        control_indices.push(continuation_index);
    }
    Ok(FamilyDefinition {
        control_indices,
        residual_indices,
        target,
        surface,
        finite_difference_jacobian: finite_difference_jacobian || target_jacobi.is_some(),
        extra_jacobian,
    })
}

pub(crate) struct Cr3bpPeriodicOrbitOperator {
    mu: f64,
    base_state: [f64; 6],
    family: FamilyDefinition,
    target_jacobi: Option<f64>,
    half_period_guess: Option<f64>,
    half_period_window: Option<f64>,
    event_search: crate::dynamics::poincare::singlehit::SingleHitSearchSpec,
    stm_options: crate::dynamics::dynamics::StmPropagationOptions,
}

impl Cr3bpPeriodicOrbitOperator {
    pub(crate) fn new(request: &Cr3bpPeriodicOrbitCorrectionRequest) -> LeibnizResult<Self> {
        request.validate_for_dim(6)?;
        Ok(Self {
            mu: request.spec.mu,
            base_state: request.spec.initial_state,
            family: family_definition(request.spec.family, request.spec.target_jacobi)?,
            target_jacobi: request.spec.target_jacobi,
            half_period_guess: request.spec.half_period_guess,
            half_period_window: request.spec.half_period_window,
            event_search: request.spec.event_search,
            stm_options: request.spec.stm_options,
        })
    }

    pub(crate) fn family(&self) -> &FamilyDefinition {
        &self.family
    }

    pub(crate) fn target_jacobi(&self) -> Option<f64> {
        self.target_jacobi
    }

    pub(crate) fn base_state(&self) -> &[f64; 6] {
        &self.base_state
    }

    pub(crate) fn reconstruct_state_checked(
        &self,
        params: &[f64],
        indices: &[usize],
    ) -> LeibnizResult<Vec<f64>> {
        if params.len() != indices.len() {
            return Err(LeibnizError::dimension_mismatch(
                "CR3BP correction controls",
                indices.len(),
                params.len(),
            ));
        }
        let mut state = self.base_state.to_vec();
        for (&target_index, value) in indices.iter().zip(params.iter().copied()) {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "CR3BP correction control {target_index} must be finite"
                )));
            }
            let component = state.get_mut(target_index).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "CR3BP correction control index {target_index} is out of range"
                ))
            })?;
            *component = value;
        }
        Ok(state)
    }

    pub(crate) fn event_hit_for_state(&self, state: &[f64]) -> LeibnizResult<SectionHit> {
        let model = Cr3bp::new(
            crate::runtime::units::Cr3bpMassRatio::new(self.mu)?,
            Option::<Cr3bpScaling>::None,
        )?;
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        find_crossing_with_guess(
            &mut rhs,
            state,
            self.family.surface.clone(),
            self.half_period_guess,
            self.half_period_window,
            self.event_search,
        )?
        .ok_or_else(|| {
            LeibnizError::Runtime(
                "failed to locate a CR3BP section crossing during correction".into(),
            )
        })
    }

    pub(crate) fn residual_for_state(
        &self,
        state: &[f64],
        target_jacobi: Option<f64>,
    ) -> LeibnizResult<Vec<f64>> {
        let hit = self.event_hit_for_state(state)?;
        let values: Vec<f64> = self
            .family
            .residual_indices
            .iter()
            .map(|&index| {
                hit.state.get(index).copied().ok_or_else(|| {
                    LeibnizError::dimension_mismatch(
                        "CR3BP correction event state",
                        6,
                        hit.state.len(),
                    )
                })
            })
            .collect::<LeibnizResult<Vec<_>>>()?;
        let mut residual: Vec<f64> = values
            .iter()
            .zip(&self.family.target)
            .map(|(&value, &target)| value - target)
            .collect();
        if let Some(target_jacobi) = target_jacobi {
            let state = state6(state)?;
            residual.push(energy_to_jacobi(crtbp_energy(&state, self.mu)) - target_jacobi);
        }
        Ok(residual)
    }

    pub(crate) fn residual_for_representation(
        &self,
        representation: &[f64],
    ) -> LeibnizResult<Vec<f64>> {
        let (state, target_jacobi) = split_representation(representation)?;
        self.residual_for_state(&state, target_jacobi)
    }

    pub(crate) fn square_jacobian_for_state(
        &self,
        state: &[f64],
    ) -> LeibnizResult<Option<DenseJacobian>> {
        if self.family.finite_difference_jacobian {
            return Ok(None);
        }
        let hit = self.event_hit_for_state(state)?;
        let phi = self.state_transition_matrix(state, hit.time)?;
        let mut values =
            vec![0.0_f64; self.family.residual_indices.len() * self.family.control_indices.len()];
        for row in 0..self.family.residual_indices.len() {
            for col in 0..self.family.control_indices.len() {
                let source_row = self.family.residual_indices[row];
                let source_col = self.family.control_indices[col];
                values[row * self.family.control_indices.len() + col] =
                    phi[source_row * 6 + source_col];
            }
        }
        let extra = self.analytic_extra_jacobian(&hit.state, &phi)?;
        for i in 0..extra.len().min(values.len()) {
            values[i] -= extra[i];
        }
        Ok(Some(DenseJacobian {
            rows: self.family.residual_indices.len(),
            cols: self.family.control_indices.len(),
            values,
        }))
    }

    pub(crate) fn finite_difference_jacobian_for_representation(
        &self,
        representation: &[f64],
        active_indices: &[usize],
        fd_step: f64,
    ) -> LeibnizResult<DenseJacobian> {
        let r0 = self.residual_for_representation(representation)?;
        let rows = r0.len();
        let cols = active_indices.len();
        let mut values = vec![0.0_f64; rows * cols];
        for (col, &repr_index) in active_indices.iter().enumerate() {
            if repr_index >= representation.len() {
                return Err(LeibnizError::validation(
                    "active PALC representation index is out of bounds",
                ));
            }
            let h = fd_step * representation[repr_index].abs().max(1.0);
            let mut xp = representation.to_vec();
            let mut xm = representation.to_vec();
            xp[repr_index] += h;
            xm[repr_index] -= h;
            let rp = self.residual_for_representation(&xp)?;
            let rm = self.residual_for_representation(&xm)?;
            if rp.len() != rows || rm.len() != rows {
                return Err(LeibnizError::Runtime(
                    "finite-difference residual dimension changed during CR3BP PALC evaluation"
                        .into(),
                ));
            }
            for row in 0..rows {
                values[row * cols + col] = (rp[row] - rm[row]) / (2.0 * h);
            }
        }
        Ok(DenseJacobian { rows, cols, values })
    }

    pub(crate) fn build_result_for_state(
        &self,
        state: &[f64],
        iterations: usize,
        residual: Vec<f64>,
        residual_norm: f64,
    ) -> LeibnizResult<CorrectionResult> {
        let hit = self.event_hit_for_state(state)?;
        Ok(CorrectionResult {
            corrected_state: state.to_vec(),
            event_state: hit.state,
            event_time: hit.time,
            half_period: hit.time,
            iterations,
            residual_norm,
            residual,
        })
    }

    fn state_transition_matrix(&self, state: &[f64], time: f64) -> LeibnizResult<Vec<f64>> {
        let dynamics = Cr3bpVariational::new(crate::runtime::units::Cr3bpMassRatio::new(self.mu)?);
        Ok(
            crate::dynamics::dynamics::variational::propagate_variational_state42(
                &dynamics,
                state,
                time,
                self.stm_options,
            )?
            .stm,
        )
    }

    fn analytic_extra_jacobian(&self, event_state: &[f64], phi: &[f64]) -> LeibnizResult<[f64; 4]> {
        match self.family.extra_jacobian {
            Some(ExtraJacobianKind::HaloQuadratic) => {
                halo_quadratic_term(self.mu, event_state, phi)
            }
            None => Ok([0.0; 4]),
        }
    }
}

fn split_representation(representation: &[f64]) -> LeibnizResult<([f64; 6], Option<f64>)> {
    if representation.len() != 6 && representation.len() != 7 {
        return Err(LeibnizError::validation(
            "CR3BP PALC representations must contain 6 state values and an optional target_jacobi",
        ));
    }
    let mut state = [0.0_f64; 6];
    state.copy_from_slice(&representation[..6]);
    if state.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "CR3BP PALC representations must contain only finite state values",
        ));
    }
    let target_jacobi = representation.get(TARGET_JACOBI_INDEX).copied();
    if let Some(value) = target_jacobi
        && !value.is_finite()
    {
        return Err(LeibnizError::validation(
            "CR3BP PALC target_jacobi must be finite when present",
        ));
    }
    Ok((state, target_jacobi))
}

fn state6(state: &[f64]) -> LeibnizResult<[f64; 6]> {
    if state.len() != 6 {
        return Err(LeibnizError::validation(
            "CR3BP correction expects a 6D state",
        ));
    }
    let mut out = [0.0; 6];
    out.copy_from_slice(state);
    Ok(out)
}

fn halo_quadratic_term(mu: f64, event_state: &[f64], phi: &[f64]) -> LeibnizResult<[f64; 4]> {
    if event_state.len() != 6 || phi.len() != 36 {
        return Err(LeibnizError::validation(
            "halo extra Jacobian requires a 6D event state and 6x6 STM",
        ));
    }

    let x = event_state[X];
    let y = event_state[Y];
    let z = event_state[Z];
    let mut vy = event_state[VY];
    let mu2 = 1.0 - mu;
    let rho1 = 1.0 / (((x + mu) * (x + mu) + y * y + z * z).powf(1.5));
    let rho2 = 1.0 / (((x - mu2) * (x - mu2) + y * y + z * z).powf(1.5));
    let omega_x = -(mu2 * (x + mu) * rho1) - (mu * (x - mu2) * rho2) + x;
    let ddx = 2.0 * vy + omega_x;
    let ddz = -(mu2 * z * rho1) - (mu * z * rho2);

    if vy.abs() < 1.0e-9 {
        vy = if vy == 0.0 {
            1.0e-9
        } else {
            vy.signum() * 1.0e-9
        };
    }

    let phi_y_x = phi[Y * 6 + X];
    let phi_y_vy = phi[Y * 6 + VY];
    Ok([
        ddx * phi_y_x / vy,
        ddx * phi_y_vy / vy,
        ddz * phi_y_x / vy,
        ddz * phi_y_vy / vy,
    ])
}
