//! Mission-layer EPS spec — the P3 configuration home of the P2 EPS
//! bus solve (`power/eps/solve.rs`).
//!
//! OWNER: p3-eps-spec. Holds [`EpsSpec`] plus the single-homed EPS
//! validation helpers shared with the P2 `EpsModel::new`; the
//! spec-to-model lowering (`EpsModel::from_spec`) lives in
//! `power/eps/solve.rs` and derives the SoC floor exactly once from
//! [`crate::mission::power::BatterySpec::soc_floor`], per the promise
//! in the P2 doc comment there.
//!
//! [`EpsTopology`] moved here VERBATIM from `power/eps/solve.rs` in the
//! P3 scaffold (solve.rs re-imports it, keeping every pre-P3 path
//! valid). Style follows `mission::power`: private fields, `new(...) ->
//! LeibnizResult<Self>` constructors that call `validate()`, one getter
//! per field. No serde/PyO3.

use crate::{
    mission::power::validate_fraction_in_unit_interval,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// EPS bus topology.
///
/// CLOSED enum, plan-frozen; consumers must match exhaustively without
/// wildcard arms.
///
/// P3 relocated this enum VERBATIM from `power/eps/solve.rs` (its P2
/// birthplace) to this mission-layer spec home; `power/eps` re-exports
/// it (`pub use` in `power/eps/solve.rs`), so every pre-P3 path —
/// `power::EpsTopology`, `power::eps::EpsTopology`,
/// `power::eps::solve::EpsTopology` — stays valid (locked by the P2
/// re-export test in `power_eps_solve_p2`). Variant set, the `pub`
/// `mppt_efficiency` field, and the derives are P2-frozen.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EpsTopology {
    /// Array, battery, and loads share one unregulated bus node.
    DirectEnergyTransfer,
    /// Array held at its maximum power point through a converter.
    PeakPowerTracking {
        /// MPPT converter efficiency, fraction.
        mppt_efficiency: f64,
    },
}

/// Validate an EPS topology (single validation home, shared by
/// [`EpsSpec::validate`] and the `power/eps` `EpsModel::new`).
///
/// EXHAUSTIVE match on the closed enum — no wildcard arm, so a new
/// variant fails to compile until handled here.
/// [`EpsTopology::DirectEnergyTransfer`] carries no parameters and
/// always passes; [`EpsTopology::PeakPowerTracking`] validates its
/// `mppt_efficiency` as a fraction in the half-open (0, 1] via the
/// single fraction-validation home
/// [`validate_fraction_in_unit_interval`] (the enum field is `pub`, so
/// the constructors own its validation — the netflow
/// defensive-validation idiom).
pub(crate) fn validate_eps_topology(topology: EpsTopology) -> LeibnizResult<()> {
    match topology {
        EpsTopology::DirectEnergyTransfer => Ok(()),
        EpsTopology::PeakPowerTracking { mppt_efficiency } => {
            validate_fraction_in_unit_interval(mppt_efficiency, "eps mppt_efficiency")
        }
    }
}

/// Validate an SoC-window value: finite, at least `0.0`, and STRICTLY
/// below `1.0` (frozen convention: taper/floor windows admit `0.0` but
/// never reach `1.0`).
///
/// Single validation home for the shared window shape, parameterized on
/// the field label so it reproduces both the `eps soc_taper_start` and
/// the `eps soc_floor` messages byte-identically (P2 tests and the
/// VALIDATION_MATRIX rows assert on the exact text). Shared by
/// [`EpsSpec::validate`] and the `power/eps` `EpsModel::new`.
pub(crate) fn validate_soc_window(value: f64, what: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value < 0.0 || value >= 1.0 {
        return Err(LeibnizError::validation(format!(
            "{what} must be finite, >= 0, and strictly < 1, got {value}"
        )));
    }
    Ok(())
}

/// EPS bus spec: topology plus the bus-level parameters.
///
/// Frozen conventions: efficiencies are dimensionless fractions in the
/// half-open interval (0, 1] (`0.0` rejected, `1.0` accepted); the
/// charge-taper window `soc_taper_start` is at least `0.0` and STRICTLY
/// below `1.0`, expressed as SoC in [0, 1] over FULL capacity (frozen
/// convention 2). [`EpsTopology`] is a CLOSED enum — consumers match
/// exhaustively, no wildcard arms.
///
/// The SoC floor is NOT a field here: P3 derives it exactly once from
/// [`crate::mission::power::BatterySpec::soc_floor`] (frozen convention
/// 2: `soc_floor = 1 - depth_of_discharge_limit`) during the
/// spec-to-model lowering (`EpsModel::from_spec` in `power/eps/solve.rs`)
/// — never re-derived inside `power/eps`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EpsSpec {
    topology: EpsTopology,
    harness_efficiency: f64,
    soc_taper_start: f64,
}

impl EpsSpec {
    /// Build a validated EPS spec.
    pub fn new(
        topology: EpsTopology,
        harness_efficiency: f64,
        soc_taper_start: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            topology,
            harness_efficiency,
            soc_taper_start,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the EPS spec.
    ///
    /// `harness_efficiency` is a fraction in the half-open (0, 1] (the
    /// single fraction-validation home
    /// [`validate_fraction_in_unit_interval`], same label as the P2
    /// `EpsModel::new`); the topology goes through
    /// [`validate_eps_topology`]; `soc_taper_start` goes through
    /// [`validate_soc_window`] — the SAME helpers the `power/eps`
    /// `EpsModel::new` calls, so an invalid value fails identically
    /// (byte-identical message) through either constructor.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_fraction_in_unit_interval(self.harness_efficiency, "eps harness_efficiency")?;
        validate_eps_topology(self.topology)?;
        validate_soc_window(self.soc_taper_start, "eps soc_taper_start")?;
        Ok(())
    }

    /// Bus topology.
    pub fn topology(&self) -> EpsTopology {
        self.topology
    }

    /// Harness (distribution) efficiency, dimensionless fraction.
    pub fn harness_efficiency(&self) -> f64 {
        self.harness_efficiency
    }

    /// SoC at which the charge taper starts, in [0, 1] over FULL
    /// capacity (frozen convention 2).
    pub fn soc_taper_start(&self) -> f64 {
        self.soc_taper_start
    }
}
