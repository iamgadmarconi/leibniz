#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferStrategyId {
    ManifoldConnections,
}

impl TransferStrategyId {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ManifoldConnections => "manifold_connections",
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
    const DESCRIPTORS: [TransferStrategyDescriptor; 1] = [TransferStrategyDescriptor {
        id: TransferStrategyId::ManifoldConnections,
        display_name: "Manifold Connections",
        description: "CR3BP manifold-to-manifold transfer search on a shared synodic section.",
    }];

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
        assert_eq!(descriptors.len(), 1);
        assert_eq!(
            TransferStrategyRegistry::descriptor(TransferStrategyId::ManifoldConnections).id,
            TransferStrategyId::ManifoldConnections
        );
    }
}
