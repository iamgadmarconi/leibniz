pub use crate::runtime::state_layout::StateLayout;
use crate::{
    environment::frames::InertialAxes,
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateFrame {
    InertialCartesian(InertialAxes),
    Cr3bpRotating,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnitSystem {
    /// Position in kilometers, velocity in kilometers per second, and time
    /// in seconds.
    DimensionalKm,
    /// Family-specific nondimensional state and time units (for example
    /// CR3BP length units and time units).
    Nondimensional,
    /// Units are not physically specified (canonical/arbitrary models).
    Unknown,
}

impl UnitSystem {
    /// Stable transport tag for this unit system.
    pub const fn wire_tag(self) -> &'static str {
        match self {
            Self::DimensionalKm => "dimensional_km",
            Self::Nondimensional => "nondimensional",
            Self::Unknown => "unknown",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cr3bpScaling {
    pub l_star: f64,
    pub t_star: f64,
}

impl Cr3bpScaling {
    pub fn validate(self) -> LeibnizResult<Self> {
        if !self.l_star.is_finite() || self.l_star <= 0.0 {
            return Err(LeibnizError::ValueError(
                "cr3bp scaling requires finite l_star > 0".into(),
            ));
        }
        if !self.t_star.is_finite() || self.t_star <= 0.0 {
            return Err(LeibnizError::ValueError(
                "cr3bp scaling requires finite t_star > 0".into(),
            ));
        }
        Ok(self)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PerturbationTransform {
    Identity,
    Cr3bpSynodicToInertial { scaling: Cr3bpScaling },
    Unsupported { reason: &'static str },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynamicsContext {
    pub frame: StateFrame,
    pub units: UnitSystem,
    pub state_layout: StateLayout,
    pub perturbation_transform: PerturbationTransform,
}

impl DynamicsContext {
    pub const fn inertial_translational(axes: InertialAxes) -> Self {
        Self {
            frame: StateFrame::InertialCartesian(axes),
            units: UnitSystem::DimensionalKm,
            state_layout: StateLayout::Translational6,
            perturbation_transform: PerturbationTransform::Identity,
        }
    }

    pub const fn cr3bp_rotating(scaling: Option<Cr3bpScaling>) -> Self {
        let perturbation_transform = match scaling {
            Some(scaling) => PerturbationTransform::Cr3bpSynodicToInertial { scaling },
            None => PerturbationTransform::Unsupported {
                reason: "cr3bp perturbations require explicit dimensional scaling",
            },
        };
        Self {
            frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            state_layout: StateLayout::Translational6,
            perturbation_transform,
        }
    }

    pub const fn variational() -> Self {
        Self {
            frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            state_layout: StateLayout::Variational42,
            perturbation_transform: PerturbationTransform::Unsupported {
                reason: "variational dynamics cannot be wrapped with translational perturbations",
            },
        }
    }

    #[cfg(test)]
    pub(crate) const fn arbitrary() -> Self {
        Self {
            frame: StateFrame::Unknown,
            units: UnitSystem::Unknown,
            state_layout: StateLayout::Arbitrary,
            perturbation_transform: PerturbationTransform::Unsupported {
                reason: "model does not declare a perturbation-compatible state layout",
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::UnitSystem;

    #[test]
    fn unit_system_wire_tags_are_exhaustive_and_stable() {
        assert_eq!(UnitSystem::DimensionalKm.wire_tag(), "dimensional_km");
        assert_eq!(UnitSystem::Nondimensional.wire_tag(), "nondimensional");
        assert_eq!(UnitSystem::Unknown.wire_tag(), "unknown");
    }
}
