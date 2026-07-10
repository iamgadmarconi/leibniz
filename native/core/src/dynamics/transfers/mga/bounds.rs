use std::f64::consts::PI;

use super::{
    domain::MgaTrajectoryModel, ephemeris::BodyEphemerisTable, sequence::SequenceSpec,
    variables::MgaVariableLayout,
};
use crate::{
    dynamics::transfers::budget::TransferWorkBudget,
    math::optimization::Bounds,
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone)]
pub struct MgaVariableBounds {
    pub trajectory_model: MgaTrajectoryModel,
    pub t0: Bounds,
    pub launch_vinf: Bounds,
    pub launch_dir_u: Bounds,
    pub launch_dir_v: Bounds,
    pub tof: Vec<Bounds>,
    pub alpha: Vec<Bounds>,
    pub rp: Vec<Bounds>,
    pub gamma: Vec<Bounds>,
}

impl MgaVariableBounds {
    pub fn for_sequence(
        trajectory_model: MgaTrajectoryModel,
        sequence: &SequenceSpec,
        ephemeris: &[BodyEphemerisTable],
        t0_bounds: [f64; 2],
        launch_vinf_bounds: [f64; 2],
        launch_dir_u_bounds: [f64; 2],
        launch_dir_v_bounds: [f64; 2],
        tof_bounds: [f64; 2],
        tof_bounds_per_leg: Option<&[[f64; 2]]>,
        alpha_bounds_per_leg: Option<&[[f64; 2]]>,
        rp_bounds_per_flyby: Option<&[[f64; 2]]>,
        gamma_bounds_per_flyby: Option<&[[f64; 2]]>,
    ) -> LeibnizResult<Self> {
        let n_legs = sequence.n_legs();
        let n_flybys = sequence.n_flybys();
        let budget = TransferWorkBudget::default();
        budget.validate_recursion_depth("MGA sequence leg count", n_legs)?;
        for (label, bounds_len) in [
            (
                "tof_bounds_per_leg",
                tof_bounds_per_leg.map(|bounds| bounds.len()),
            ),
            (
                "alpha_bounds_per_leg",
                alpha_bounds_per_leg.map(|bounds| bounds.len()),
            ),
            (
                "rp_bounds_per_flyby",
                rp_bounds_per_flyby.map(|bounds| bounds.len()),
            ),
            (
                "gamma_bounds_per_flyby",
                gamma_bounds_per_flyby.map(|bounds| bounds.len()),
            ),
        ] {
            if let Some(bounds_len) = bounds_len {
                budget.validate_axis_count(label, bounds_len, 0)?;
            }
        }

        let tof = bounds_from_pairs_or_default(tof_bounds_per_leg, n_legs, tof_bounds)?;
        let alpha = if matches!(trajectory_model, MgaTrajectoryModel::Mgadsm) {
            bounds_from_pairs_or_default(alpha_bounds_per_leg, n_legs, [0.01, 0.99])?
        } else {
            vec![]
        };
        let rp = if matches!(trajectory_model, MgaTrajectoryModel::Mgadsm) {
            match rp_bounds_per_flyby {
                Some(bounds) => bounds_from_pairs(bounds)?,
                None => default_flyby_periapsis_bounds(sequence, ephemeris, n_flybys)?,
            }
        } else {
            vec![]
        };
        let gamma = if matches!(trajectory_model, MgaTrajectoryModel::Mgadsm) {
            bounds_from_pairs_or_default(gamma_bounds_per_flyby, n_flybys, [-PI, PI])?
        } else {
            vec![]
        };

        let out = Self {
            trajectory_model,
            t0: pair_to_bounds(t0_bounds)?,
            launch_vinf: pair_to_bounds(launch_vinf_bounds)?,
            launch_dir_u: pair_to_bounds(launch_dir_u_bounds)?,
            launch_dir_v: pair_to_bounds(launch_dir_v_bounds)?,
            tof,
            alpha,
            rp,
            gamma,
        };
        out.validate(sequence)?;
        Ok(out)
    }

    pub fn validate(&self, sequence: &SequenceSpec) -> LeibnizResult<()> {
        let n_legs = sequence.n_legs();
        if self.tof.len() != n_legs {
            return Err(LeibnizError::validation(format!(
                "expected {n_legs} per-leg TOF bounds, got {}",
                self.tof.len()
            )));
        }
        if matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm) && self.alpha.len() != n_legs
        {
            return Err(LeibnizError::validation(format!(
                "expected {n_legs} per-leg alpha bounds, got {}",
                self.alpha.len()
            )));
        }
        if self.rp.len() != self.gamma.len() {
            return Err(LeibnizError::validation(format!(
                "periapsis/gamma bound counts must match, got {} and {}",
                self.rp.len(),
                self.gamma.len()
            )));
        }

        validate_bounds("launch epoch", self.t0)?;
        validate_bounds("launch v-infinity", self.launch_vinf)?;
        validate_bounds("launch_dir_u", self.launch_dir_u)?;
        validate_bounds("launch_dir_v", self.launch_dir_v)?;
        validate_bound_list("tof", &self.tof)?;
        if matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm) {
            validate_bound_list("alpha", &self.alpha)?;
            validate_bound_list("periapsis radius", &self.rp)?;
            validate_bound_list("gamma", &self.gamma)?;
        }
        Ok(())
    }

    pub(crate) fn as_flat_bounds(&self, layout: MgaVariableLayout) -> Vec<Bounds> {
        let mut bounds = Vec::with_capacity(layout.n_variables());
        bounds.push(self.t0);
        if layout.includes_launch() {
            bounds.push(self.launch_vinf);
            bounds.push(self.launch_dir_u);
            bounds.push(self.launch_dir_v);
        }
        bounds.extend(self.tof.iter().copied());
        if layout.includes_alpha() {
            bounds.extend(self.alpha.iter().copied());
        }
        bounds.extend(self.rp.iter().copied());
        bounds.extend(self.gamma.iter().copied());
        bounds
    }

    pub(crate) fn build_initial_guess(&self, layout: MgaVariableLayout) -> Vec<f64> {
        let mut x0 = Vec::with_capacity(layout.n_variables());
        x0.push(midpoint(self.t0));
        if layout.includes_launch() {
            x0.push(midpoint(self.launch_vinf));
            x0.push(midpoint(self.launch_dir_u));
            x0.push(midpoint(self.launch_dir_v));
        }
        x0.extend(self.tof.iter().copied().map(midpoint));
        if layout.includes_alpha() {
            x0.extend(self.alpha.iter().copied().map(midpoint));
        }
        x0.extend(self.rp.iter().copied().map(midpoint));
        x0.extend(self.gamma.iter().copied().map(midpoint));
        x0
    }

    pub fn layout(&self, n_legs: usize) -> LeibnizResult<MgaVariableLayout> {
        MgaVariableLayout::new(
            self.trajectory_model,
            n_legs,
            self.rp.len(),
            self.gamma.len(),
        )
    }
}

pub(crate) fn validate_bounds(label: &str, bounds: Bounds) -> LeibnizResult<()> {
    if !bounds.lower.is_finite() || !bounds.upper.is_finite() {
        return Err(LeibnizError::validation(format!(
            "{label} bounds must be finite"
        )));
    }
    if bounds.lower > bounds.upper {
        return Err(LeibnizError::validation(format!(
            "{label} lower bound exceeds upper bound"
        )));
    }
    Ok(())
}

fn validate_bound_list(label: &str, bounds: &[Bounds]) -> LeibnizResult<()> {
    for (idx, bound) in bounds.iter().copied().enumerate() {
        validate_bounds(&format!("{label}[{idx}]"), bound)?;
    }
    Ok(())
}

fn pair_to_bounds(pair: [f64; 2]) -> LeibnizResult<Bounds> {
    let bounds = Bounds::new(pair[0], pair[1]);
    validate_bounds("bound pair", bounds)?;
    Ok(bounds)
}

fn bounds_from_pairs(pairs: &[[f64; 2]]) -> LeibnizResult<Vec<Bounds>> {
    pairs.iter().copied().map(pair_to_bounds).collect()
}

fn bounds_from_pairs_or_default(
    pairs: Option<&[[f64; 2]]>,
    count: usize,
    default_pair: [f64; 2],
) -> LeibnizResult<Vec<Bounds>> {
    match pairs {
        Some(pairs) => bounds_from_pairs(pairs),
        None => Ok(vec![pair_to_bounds(default_pair)?; count]),
    }
}

fn default_flyby_periapsis_bounds(
    sequence: &SequenceSpec,
    ephemeris: &[BodyEphemerisTable],
    n_flybys: usize,
) -> LeibnizResult<Vec<Bounds>> {
    let mut bounds = Vec::with_capacity(n_flybys);
    for flyby_idx in 0..n_flybys {
        let flyby_body_idx = sequence.body_indices[flyby_idx + 1];
        let body = ephemeris.get(flyby_body_idx).ok_or_else(|| {
            LeibnizError::validation(format!(
                "flyby body index {} is out of ephemeris range",
                flyby_body_idx
            ))
        })?;
        bounds.push(Bounds::new(
            body.minimum_flyby_radius(),
            body.radius_km() * 100.0,
        ));
    }
    Ok(bounds)
}

fn midpoint(bounds: Bounds) -> f64 {
    (bounds.lower + bounds.upper) * 0.5
}
