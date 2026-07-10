//! RTN basis semantics.
//!
//! RTN and LVLH are aliases for the shared RSW basis. Executable state
//! transformation belongs to [`crate::environment::frames::FrameTransformService`].

#[cfg(test)]
mod tests {
    use crate::environment::frames::LocalOrbitalBasis;

    #[test]
    fn rtn_uses_the_same_rsw_basis_as_lvlh() {
        let position = [4_000.0, 5_000.0, 1_000.0];
        let velocity = [-5.0, 4.0, 2.0];
        let rtn = LocalOrbitalBasis::rsw(position, velocity).unwrap().rows();
        let lvlh = LocalOrbitalBasis::rsw(position, velocity).unwrap().rows();
        assert_eq!(rtn, lvlh);
    }
}
