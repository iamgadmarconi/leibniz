//! Polarization mismatch model: the single home for polarization loss
//! values in the link chain (frozen values, C1).
//!
//! Frozen conventions: all losses in dB (dB math single home
//! `comms/link/units.rs`); the mismatch values below are frozen at C1 —
//! cross-polarized circular isolation is a deliberately FINITE
//! representative figure (30 dB, not a physical infinity) so dB chains
//! stay ordinary arithmetic; circular-to-linear mismatch is exactly half
//! power (3.0 dB) by definition. `Linear`/`Linear` is 0.0 dB under the
//! documented v1 aligned-plane assumption (`reference_b` anchors the
//! plane for later milestones).

use crate::mission::comms::Polarization;

/// Representative cross-polarized circular isolation (RHCP against LHCP),
/// dB.
///
/// Deliberately FINITE (not the physical infinity of ideal opposite-sense
/// circular polarizations) so dB chains stay ordinary arithmetic; 30 dB
/// is a documented representative isolation figure, frozen at C1.
pub const CROSS_POLARIZATION_LOSS_DB: f64 = 30.0;

/// Circular-to-linear (either order) mismatch, dB.
///
/// Exactly half power = 3.0 dB, exact by definition.
pub const CIRCULAR_LINEAR_MISMATCH_LOSS_DB: f64 = 3.0;

/// Polarization mismatch loss between a transmit and a receive antenna,
/// dB (non-negative). Pure and total: never panics.
///
/// Same sense (Rhcp/Rhcp, Lhcp/Lhcp, Linear/Linear) is 0.0 dB; opposite
/// circular senses (either order) cost [`CROSS_POLARIZATION_LOSS_DB`];
/// linear paired with either circular sense (either order) costs
/// [`CIRCULAR_LINEAR_MISMATCH_LOSS_DB`]. `Linear`/`Linear` = 0.0 dB is a
/// documented v1 assumption (aligned polarization planes; the
/// plane-misalignment angle is deferred — `reference_b` anchors the plane
/// for later milestones).
pub fn polarization_mismatch_db(tx: Polarization, rx: Polarization) -> f64 {
    // Exhaustive match, no wildcard arm: a new Polarization variant must
    // get an explicit arm here (compile-break by design).
    match (tx, rx) {
        (Polarization::Rhcp, Polarization::Rhcp)
        | (Polarization::Lhcp, Polarization::Lhcp)
        | (Polarization::Linear, Polarization::Linear) => 0.0,
        (Polarization::Rhcp, Polarization::Lhcp) | (Polarization::Lhcp, Polarization::Rhcp) => {
            CROSS_POLARIZATION_LOSS_DB
        }
        (Polarization::Rhcp, Polarization::Linear)
        | (Polarization::Lhcp, Polarization::Linear)
        | (Polarization::Linear, Polarization::Rhcp)
        | (Polarization::Linear, Polarization::Lhcp) => CIRCULAR_LINEAR_MISMATCH_LOSS_DB,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// All NINE ordered combinations, asserted with EXACT equality.
    #[test]
    fn polarization_mismatch_matrix_exact() {
        use Polarization::{Lhcp, Linear, Rhcp};

        // Three same-sense combos: exactly 0.0 dB.
        for sense in [Rhcp, Lhcp, Linear] {
            assert_eq!(polarization_mismatch_db(sense, sense), 0.0);
        }

        // Opposite circular senses, both orders: exactly 30.0 dB.
        for (tx, rx) in [(Rhcp, Lhcp), (Lhcp, Rhcp)] {
            assert_eq!(polarization_mismatch_db(tx, rx), 30.0);
            assert_eq!(polarization_mismatch_db(tx, rx), CROSS_POLARIZATION_LOSS_DB);
        }

        // The four linear/circular combos, both orders: exactly 3.0 dB.
        for (tx, rx) in [
            (Linear, Rhcp),
            (Linear, Lhcp),
            (Rhcp, Linear),
            (Lhcp, Linear),
        ] {
            assert_eq!(polarization_mismatch_db(tx, rx), 3.0);
            assert_eq!(
                polarization_mismatch_db(tx, rx),
                CIRCULAR_LINEAR_MISMATCH_LOSS_DB
            );
        }
    }
}
