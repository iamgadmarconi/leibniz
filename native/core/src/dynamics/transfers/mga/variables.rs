use super::domain::MgaTrajectoryModel;
use crate::{
    dynamics::transfers::budget::TransferWorkBudget,
    math::optimization::budget::OptimizationWorkBudget,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        units::{EpochS, PeriapsisRadiusKm, TimeOfFlightS, VelocityKmS},
    },
};

/// Continuous decision variables shared across MGA-family trajectory models.
///
/// For `MgaTrajectoryModel::Mgadsm` this stores the full GTOP-style direct
/// decision vector. For `MgaTrajectoryModel::Mga`, only `t0` and `tof` are
/// active in the flattened NLP layout; the remaining fields stay empty or zero
/// so result/reporting payloads can share one shape.
#[derive(Debug, Clone)]
pub struct MgaVariables {
    pub t0: EpochS,
    pub launch_vinf: VelocityKmS,
    pub launch_dir_u: f64,
    pub launch_dir_v: f64,
    pub tof: Vec<TimeOfFlightS>,
    pub alpha: Vec<f64>,
    pub rp: Vec<PeriapsisRadiusKm>,
    pub gamma: Vec<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MgaVariableLayout {
    trajectory_model: MgaTrajectoryModel,
    n_legs: usize,
    n_rp: usize,
    n_gamma: usize,
    n_variables: usize,
}

impl MgaVariableLayout {
    pub fn new(
        trajectory_model: MgaTrajectoryModel,
        n_legs: usize,
        n_rp: usize,
        n_gamma: usize,
    ) -> LeibnizResult<Self> {
        TransferWorkBudget::default().validate_recursion_depth("MGA leg count", n_legs)?;
        if n_legs == 0 {
            return Err(LeibnizError::validation(
                "MGA variable layout requires at least one leg",
            ));
        }
        if n_rp != n_gamma {
            return Err(LeibnizError::validation(format!(
                "MGA periapsis/gamma variable counts must match, got {n_rp} and {n_gamma}"
            )));
        }
        match trajectory_model {
            MgaTrajectoryModel::Mga if n_rp != 0 => {
                return Err(LeibnizError::validation(
                    "MGA variable layout cannot include powered-turn variables",
                ));
            }
            MgaTrajectoryModel::Mgadsm => {
                let flyby_events = n_legs - 1;
                if n_rp != flyby_events && n_rp != n_legs {
                    return Err(LeibnizError::validation(format!(
                        "MGADSM turning-event count must equal leg count minus one ({flyby_events}) or leg count ({n_legs}), got {n_rp}"
                    )));
                }
            }
            _ => {}
        }
        let includes_launch = matches!(trajectory_model, MgaTrajectoryModel::Mgadsm);
        let n_alpha = usize::from(includes_launch)
            .checked_mul(n_legs)
            .ok_or_else(|| LeibnizError::validation("MGA alpha count overflowed"))?;
        let n_variables = 1usize
            .checked_add(usize::from(includes_launch) * 3)
            .and_then(|count| count.checked_add(n_legs))
            .and_then(|count| count.checked_add(n_alpha))
            .and_then(|count| count.checked_add(n_rp))
            .and_then(|count| count.checked_add(n_gamma))
            .ok_or_else(|| LeibnizError::validation("MGA variable count overflowed"))?;
        OptimizationWorkBudget::default().validate_problem(n_variables, 0, 0)?;
        Ok(Self {
            trajectory_model,
            n_legs,
            n_rp,
            n_gamma,
            n_variables,
        })
    }

    pub fn trajectory_model(self) -> MgaTrajectoryModel {
        self.trajectory_model
    }

    pub fn n_legs(self) -> usize {
        self.n_legs
    }

    pub fn n_rp(self) -> usize {
        self.n_rp
    }

    pub fn n_gamma(self) -> usize {
        self.n_gamma
    }

    pub fn includes_launch(self) -> bool {
        matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm)
    }

    pub fn includes_alpha(self) -> bool {
        matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm)
    }

    pub fn n_alpha(self) -> usize {
        if self.includes_alpha() {
            self.n_legs
        } else {
            0
        }
    }

    pub fn n_variables(self) -> usize {
        self.n_variables
    }

    pub fn mgadsm(n_legs: usize, n_turning_events: usize) -> LeibnizResult<Self> {
        Self::new(
            MgaTrajectoryModel::Mgadsm,
            n_legs,
            n_turning_events,
            n_turning_events,
        )
    }
}

impl MgaVariables {
    /// Pack variables into a flat decision vector.
    pub fn to_flat(&self, layout: MgaVariableLayout) -> LeibnizResult<Vec<f64>> {
        for (label, actual, expected) in [
            ("TOF", self.tof.len(), layout.n_legs()),
            ("alpha", self.alpha.len(), layout.n_alpha()),
            ("periapsis", self.rp.len(), layout.n_rp()),
            ("gamma", self.gamma.len(), layout.n_gamma()),
        ] {
            if actual != expected {
                return Err(LeibnizError::dimension_mismatch(
                    format!("MGA {label} variables"),
                    expected,
                    actual,
                ));
            }
        }
        let mut x = Vec::with_capacity(layout.n_variables());
        x.push(self.t0.raw());
        if layout.includes_launch() {
            x.push(self.launch_vinf.raw());
            x.push(self.launch_dir_u);
            x.push(self.launch_dir_v);
        }
        x.extend(self.tof.iter().map(|v| v.raw()));
        if layout.includes_alpha() {
            x.extend_from_slice(&self.alpha);
        }
        if layout.n_rp() > 0 {
            x.extend(self.rp.iter().map(|v| v.raw()));
        }
        if layout.n_gamma() > 0 {
            x.extend_from_slice(&self.gamma);
        }
        if let Some((index, value)) = x
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "MGA decision {index} must be finite, got {value}"
            )));
        }
        Ok(x)
    }

    /// Unpack a full MGADSM decision vector given the number of flybys.
    pub fn from_mgadsm_flat(x: &[f64], n_flybys: usize) -> LeibnizResult<Self> {
        let n_legs = n_flybys
            .checked_add(1)
            .ok_or_else(|| LeibnizError::validation("MGA flyby count overflows leg count"))?;
        Self::from_flat_with_layout(x, MgaVariableLayout::mgadsm(n_legs, n_flybys)?)
    }

    /// Unpack a flat decision vector into typed MGA variables for the given layout.
    pub fn from_flat_with_layout(x: &[f64], layout: MgaVariableLayout) -> LeibnizResult<Self> {
        let expected = layout.n_variables();
        if x.len() != expected {
            return Err(LeibnizError::dimension_mismatch(
                "MGA decision vector",
                expected,
                x.len(),
            ));
        }
        if let Some((index, value)) = x
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "MGA decision {index} must be finite, got {value}"
            )));
        }
        let mut idx = 0;
        let t0 = EpochS::new(x[idx]);
        idx += 1;
        let (launch_vinf, launch_dir_u, launch_dir_v) = if layout.includes_launch() {
            let launch_vinf = VelocityKmS::new(x[idx]);
            idx += 1;
            let launch_dir_u = x[idx];
            idx += 1;
            let launch_dir_v = x[idx];
            idx += 1;
            (launch_vinf, launch_dir_u, launch_dir_v)
        } else {
            (VelocityKmS::new(0.0), 0.0, 0.0)
        };
        let tof = x[idx..idx + layout.n_legs()]
            .iter()
            .map(|&v| TimeOfFlightS::new(v))
            .collect();
        idx += layout.n_legs();
        let alpha = if layout.includes_alpha() {
            let values = x[idx..idx + layout.n_legs()].to_vec();
            idx += layout.n_legs();
            values
        } else {
            vec![]
        };
        let rp = if layout.n_rp() > 0 {
            let values = x[idx..idx + layout.n_rp()]
                .iter()
                .map(|&v| PeriapsisRadiusKm::new(v))
                .collect();
            idx += layout.n_rp();
            values
        } else {
            vec![]
        };
        let gamma = if layout.n_gamma() > 0 {
            x[idx..idx + layout.n_gamma()].to_vec()
        } else {
            vec![]
        };
        Ok(Self {
            t0,
            launch_vinf,
            launch_dir_u,
            launch_dir_v,
            tof,
            alpha,
            rp,
            gamma,
        })
    }

    /// Number of decision variables in the full MGADSM transcription.
    pub fn n_mgadsm_variables(n_flybys: usize) -> LeibnizResult<usize> {
        let n_legs = n_flybys
            .checked_add(1)
            .ok_or_else(|| LeibnizError::validation("MGA flyby count overflows leg count"))?;
        Ok(Self::n_variables_with_layout(MgaVariableLayout::mgadsm(
            n_legs, n_flybys,
        )?))
    }

    pub fn n_variables_with_layout(layout: MgaVariableLayout) -> usize {
        layout.n_variables()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn h072_flat_decisions_require_exact_dimension_and_finite_values() {
        let layout = MgaVariableLayout::new(MgaTrajectoryModel::Mga, 2, 0, 0).unwrap();
        for invalid in [
            vec![0.0, 10.0],
            vec![0.0, 10.0, 20.0, 30.0],
            vec![0.0, f64::NAN, 20.0],
        ] {
            assert!(MgaVariables::from_flat_with_layout(&invalid, layout).is_err());
        }

        let values = vec![0.0, 10.0, 20.0];
        let variables = MgaVariables::from_flat_with_layout(&values, layout)
            .expect("an exact finite MGA decision vector must decode");
        assert_eq!(variables.to_flat(layout).unwrap(), values);
        assert!(MgaVariables::from_mgadsm_flat(&[], usize::MAX).is_err());
    }

    #[test]
    fn layout_rejects_invalid_shapes_and_counts_without_panicking() {
        assert!(MgaVariableLayout::new(MgaTrajectoryModel::Mga, 0, 0, 0).is_err());
        assert!(MgaVariableLayout::new(MgaTrajectoryModel::Mga, 2, 1, 1).is_err());
        assert!(MgaVariableLayout::new(MgaTrajectoryModel::Mgadsm, 2, 0, 0).is_err());
        assert!(MgaVariableLayout::new(MgaTrajectoryModel::Mgadsm, usize::MAX, 0, 0).is_err());
        assert!(MgaVariables::n_mgadsm_variables(usize::MAX).is_err());
    }

    #[test]
    fn packing_rejects_mismatched_component_slices() {
        let layout = MgaVariableLayout::mgadsm(2, 1).unwrap();
        let variables = MgaVariables {
            t0: EpochS::new(0.0),
            launch_vinf: VelocityKmS::new(3.0),
            launch_dir_u: 0.5,
            launch_dir_v: 0.5,
            tof: vec![TimeOfFlightS::new(1.0)],
            alpha: vec![0.5; 2],
            rp: vec![PeriapsisRadiusKm::new(7_000.0)],
            gamma: vec![0.0],
        };

        assert!(variables.to_flat(layout).is_err());
    }
}
