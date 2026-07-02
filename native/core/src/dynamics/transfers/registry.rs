/// Stable identifier for each transfer strategy, used as the discriminant on
/// [`super::types::TransferResult`] and serialized via [`TransferStrategyId::as_str`].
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
