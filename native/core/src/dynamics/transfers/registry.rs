#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferStrategyId {
    ManifoldConnections,
    LambertBodyLookup,
    LambertTrajectoryLookup,
    LambertPorkchopBodyLookup,
    LambertPropagationBodyLookup,
    FlybyBodyLookup,
    TisserandBodyLookup,
    MgaSequenceEnumeration,
    MgaNamedSequence,
    MgaSolutionPropagation,
}

impl TransferStrategyId {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ManifoldConnections => "manifold_connections",
            Self::LambertBodyLookup => "lambert_body_lookup",
            Self::LambertTrajectoryLookup => "lambert_trajectory_lookup",
            Self::LambertPorkchopBodyLookup => "lambert_porkchop_body_lookup",
            Self::LambertPropagationBodyLookup => "lambert_propagation_body_lookup",
            Self::FlybyBodyLookup => "flyby_body_lookup",
            Self::TisserandBodyLookup => "tisserand_body_lookup",
            Self::MgaSequenceEnumeration => "mga_sequence_enumeration",
            Self::MgaNamedSequence => "mga_named_sequence",
            Self::MgaSolutionPropagation => "mga_solution_propagation",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TransferStrategyDescriptor {
    pub id: TransferStrategyId,
    pub display_name: &'static str,
    pub description: &'static str,
}

pub struct TransferStrategyRegistry;

impl TransferStrategyRegistry {
    const DESCRIPTORS: [TransferStrategyDescriptor; 10] = [
        TransferStrategyDescriptor {
            id: TransferStrategyId::ManifoldConnections,
            display_name: "Manifold Connections",
            description: "CR3BP manifold-to-manifold transfer search on a shared synodic section.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::LambertBodyLookup,
            display_name: "Named-Body Lambert",
            description: "Context-backed Lambert preparation for body-name and epoch transfer requests.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::LambertTrajectoryLookup,
            display_name: "Trajectory-Backed Lambert",
            description: "Shared-input Lambert preparation over canonical trajectory history and explicit gravitational semantics.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::LambertPorkchopBodyLookup,
            display_name: "Named-Body Porkchop",
            description: "Context-backed porkchop preparation for body-name and epoch transfer grids.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::FlybyBodyLookup,
            display_name: "Named-Body Flyby",
            description: "Context-backed flyby preparation for named-body transfer requests.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::TisserandBodyLookup,
            display_name: "Named-Body Tisserand",
            description: "Context-backed Tisserand grid preparation for named-body transfer requests.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::MgaSequenceEnumeration,
            display_name: "Named-Body MGA Enumeration",
            description: "Transfer-owned named-body MGA sequence enumeration over validated body identifiers.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::MgaNamedSequence,
            display_name: "Named-Body MGA",
            description: "Context-backed MGA transfer preparation for named-body sequence requests.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::MgaSolutionPropagation,
            display_name: "MGA Solution Propagation",
            description: "Transfer-owned propagation and body-ephemeris materialization for solved MGA trajectories.",
        },
        TransferStrategyDescriptor {
            id: TransferStrategyId::LambertPropagationBodyLookup,
            display_name: "Named-Body Lambert Propagation",
            description: "Context-backed Lambert solve combined with two-body arc rendering and body-ephemeris materialization.",
        },
    ];

    pub fn descriptors() -> Vec<TransferStrategyDescriptor> {
        Self::DESCRIPTORS.to_vec()
    }

    pub fn descriptor(id: TransferStrategyId) -> &'static TransferStrategyDescriptor {
        Self::DESCRIPTORS
            .iter()
            .find(|descriptor| descriptor.id == id)
            .expect("descriptor must exist for known transfer strategy id")
    }
}

#[cfg(test)]
mod tests {
    use super::{TransferStrategyId, TransferStrategyRegistry};

    #[test]
    fn descriptors_cover_known_transfer_strategies() {
        let descriptors = TransferStrategyRegistry::descriptors();
        assert_eq!(descriptors.len(), 10);
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::ManifoldConnections).id,
            TransferStrategyId::ManifoldConnections
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::LambertBodyLookup).id,
            TransferStrategyId::LambertBodyLookup
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::LambertTrajectoryLookup).id,
            TransferStrategyId::LambertTrajectoryLookup
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::LambertPorkchopBodyLookup).id,
            TransferStrategyId::LambertPorkchopBodyLookup
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::FlybyBodyLookup).id,
            TransferStrategyId::FlybyBodyLookup
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::TisserandBodyLookup).id,
            TransferStrategyId::TisserandBodyLookup
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::MgaSequenceEnumeration).id,
            TransferStrategyId::MgaSequenceEnumeration
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::MgaNamedSequence).id,
            TransferStrategyId::MgaNamedSequence
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::MgaSolutionPropagation).id,
            TransferStrategyId::MgaSolutionPropagation
        );
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::LambertPropagationBodyLookup)
                .id,
            TransferStrategyId::LambertPropagationBodyLookup
        );
    }
}
