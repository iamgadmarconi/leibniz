use super::domain::MgaTrajectoryModel;
use crate::runtime::units::{EpochS, PeriapsisRadiusKm, TimeOfFlightS, VelocityKmS};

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
    pub trajectory_model: MgaTrajectoryModel,
    pub n_legs: usize,
    pub n_rp: usize,
    pub n_gamma: usize,
}

impl MgaVariableLayout {
    pub fn new(
        trajectory_model: MgaTrajectoryModel,
        n_legs: usize,
        n_rp: usize,
        n_gamma: usize,
    ) -> Self {
        Self {
            trajectory_model,
            n_legs,
            n_rp,
            n_gamma,
        }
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
        1 + usize::from(self.includes_launch()) * 3
            + self.n_legs
            + self.n_alpha()
            + self.n_rp
            + self.n_gamma
    }

    pub fn mgadsm(n_legs: usize, n_turning_events: usize) -> Self {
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
    pub fn to_flat(&self, layout: MgaVariableLayout) -> Vec<f64> {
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
        if layout.n_rp > 0 {
            x.extend(self.rp[..layout.n_rp].iter().map(|v| v.raw()));
        }
        if layout.n_gamma > 0 {
            x.extend_from_slice(&self.gamma[..layout.n_gamma]);
        }
        x
    }

    /// Unpack a full MGADSM decision vector given the number of flybys.
    pub fn from_mgadsm_flat(x: &[f64], n_flybys: usize) -> Self {
        let n_legs = n_flybys + 1;
        Self::from_flat_with_layout(x, MgaVariableLayout::mgadsm(n_legs, n_flybys))
    }

    /// Unpack a flat decision vector into typed MGA variables for the given layout.
    ///
    /// # Panics
    ///
    /// Panics with an out-of-bounds index or slice if
    /// `x.len() < layout.n_variables()`. Callers must pass a slice at least as
    /// long as the layout requires; in debug builds this invariant is checked
    /// via `debug_assert!`.
    pub fn from_flat_with_layout(x: &[f64], layout: MgaVariableLayout) -> Self {
        debug_assert!(
            x.len() >= layout.n_variables(),
            "MgaVariables::from_flat_with_layout requires x.len() >= layout.n_variables() \
             (got {}, need {})",
            x.len(),
            layout.n_variables(),
        );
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
        let tof = x[idx..idx + layout.n_legs]
            .iter()
            .map(|&v| TimeOfFlightS::new(v))
            .collect();
        idx += layout.n_legs;
        let alpha = if layout.includes_alpha() {
            let values = x[idx..idx + layout.n_legs].to_vec();
            idx += layout.n_legs;
            values
        } else {
            vec![]
        };
        let rp = if layout.n_rp > 0 {
            let values = x[idx..idx + layout.n_rp]
                .iter()
                .map(|&v| PeriapsisRadiusKm::new(v))
                .collect();
            idx += layout.n_rp;
            values
        } else {
            vec![]
        };
        let gamma = if layout.n_gamma > 0 {
            x[idx..idx + layout.n_gamma].to_vec()
        } else {
            vec![]
        };
        Self {
            t0,
            launch_vinf,
            launch_dir_u,
            launch_dir_v,
            tof,
            alpha,
            rp,
            gamma,
        }
    }

    /// Number of decision variables in the full MGADSM transcription.
    pub fn n_mgadsm_variables(n_flybys: usize) -> usize {
        let n_legs = n_flybys + 1;
        Self::n_variables_with_layout(MgaVariableLayout::mgadsm(n_legs, n_flybys))
    }

    pub fn n_variables_with_layout(layout: MgaVariableLayout) -> usize {
        layout.n_variables()
    }
}
