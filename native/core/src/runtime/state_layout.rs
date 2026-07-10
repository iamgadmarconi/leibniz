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
    /// Stable transport tag independent of Rust enum names and debug output.
    pub const fn wire_tag(self) -> &'static str {
        match self {
            Self::Translational6 => "translational6",
            Self::TranslationalMass7 => "translational_mass7",
            Self::Variational42 => "variational42",
            Self::Hamiltonian6 => "hamiltonian6",
            Self::RigidBody(_) => "rigid_body",
            Self::Arbitrary => "arbitrary",
        }
    }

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
    use crate::runtime::rigid_body_layout::RigidBodyLayout;

    #[test]
    fn expected_dim_matches_fixed_and_arbitrary_layouts() {
        assert_eq!(StateLayout::Translational6.expected_dim(), Some(6));
        assert_eq!(StateLayout::TranslationalMass7.expected_dim(), Some(7));
        assert_eq!(StateLayout::Variational42.expected_dim(), Some(42));
        assert_eq!(StateLayout::Hamiltonian6.expected_dim(), Some(6));
        assert_eq!(StateLayout::Arbitrary.expected_dim(), None);
    }

    #[test]
    fn wire_tags_are_explicit_and_stable() {
        assert_eq!(StateLayout::Translational6.wire_tag(), "translational6");
        assert_eq!(
            StateLayout::TranslationalMass7.wire_tag(),
            "translational_mass7"
        );
        assert_eq!(StateLayout::Variational42.wire_tag(), "variational42");
        assert_eq!(StateLayout::Hamiltonian6.wire_tag(), "hamiltonian6");
        assert_eq!(
            StateLayout::RigidBody(
                RigidBodyLayout::new(true, true, 4, 2).expect("valid rigid-body layout")
            )
            .wire_tag(),
            "rigid_body"
        );
        assert_eq!(StateLayout::Arbitrary.wire_tag(), "arbitrary");
    }
}
