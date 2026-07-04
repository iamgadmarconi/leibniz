use crate::runtime::rigid_body_layout::RigidBodyLayout;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateLayout {
    Translational6,
    TranslationalMass7,
    Variational42,
    Hamiltonian6,
    RigidBody(RigidBodyLayout),
    Arbitrary,
}

impl StateLayout {
    pub fn expected_dim(self) -> Option<usize> {
        match self {
            Self::Translational6 => Some(6),
            Self::TranslationalMass7 => Some(7),
            Self::Variational42 => Some(42),
            Self::Hamiltonian6 => Some(6),
            Self::RigidBody(layout) => Some(layout.dim()),
            Self::Arbitrary => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::StateLayout;

    #[test]
    fn expected_dim_matches_fixed_and_arbitrary_layouts() {
        assert_eq!(StateLayout::Translational6.expected_dim(), Some(6));
        assert_eq!(StateLayout::TranslationalMass7.expected_dim(), Some(7));
        assert_eq!(StateLayout::Variational42.expected_dim(), Some(42));
        assert_eq!(StateLayout::Hamiltonian6.expected_dim(), Some(6));
        assert_eq!(StateLayout::Arbitrary.expected_dim(), None);
    }
}
