//! LVLH (Local Vertical Local Horizontal) basis semantics.
//!
//! LVLH uses the shared RSW basis. Executable state transformation belongs to
//! [`crate::environment::frames::FrameTransformService`]; basis-series dispatch
//! belongs to `local_orbital::LocalOrbitalEngine`.

#[cfg(test)]
mod tests {
    use crate::environment::frames::LocalOrbitalBasis;

    #[test]
    fn lvlh_basis_matches_circular_rsw_axes() {
        let basis = LocalOrbitalBasis::rsw([7_000.0, 0.0, 0.0], [0.0, 7.5, 0.0])
            .unwrap()
            .rows();
        let expected = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for row in 0..3 {
            for column in 0..3 {
                assert!((basis[row][column] - expected[row][column]).abs() < 1.0e-15);
            }
        }
    }

    #[test]
    fn lvlh_basis_rejects_degenerate_orbit_geometry() {
        assert!(LocalOrbitalBasis::rsw([0.0; 3], [0.0, 7.5, 0.0]).is_err());
        assert!(LocalOrbitalBasis::rsw([7_000.0, 0.0, 0.0], [1.0, 0.0, 0.0]).is_err());
    }
}
