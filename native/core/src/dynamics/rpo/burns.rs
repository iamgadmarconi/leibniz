//! Burn execution and the delta-v ledger (M9): impulsive burns applied to
//! the chaser truth state at tick boundaries (owned by the
//! rpo-sequencer-nav-burns package; shapes frozen by the M9 scaffold).
//!
//! FROZEN conventions: impulses are applied at tick boundaries,
//! right-continuously; the commanded LVLH delta-v rotates to inertial via
//! the inverse of `LocalOrbitalBasis::rsw` (rows R, S, W) evaluated
//! at the TARGET state; km, km/s. [`BurnExecutor::execute`] is the ONLY
//! LVLH-to-inertial delta-v conversion point. `RcsFinite` burns through
//! the true attitude are the M10 extension.
//!
//! Budget checking is NOT here: the sequencer polls
//! [`BurnExecutor::total_dv_km_s`], so budget enforcement is evaluated at
//! the NEXT sequencer step — one tick late (frozen).

use crate::{
    environment::frames::LocalOrbitalBasis,
    math::numerics::math::{cross3, is_finite_vec3, norm3},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};

/// Minimum delta-v magnitude, km/s: callers must not emit null burns.
const MIN_BURN_DV_KM_S: f64 = 1e-15;
/// Minimum target position norm (km) for a well-defined RSW/LVLH frame
/// (mirrors `rpo/relative.rs` and the fallible shared basis constructor).
const MIN_TARGET_RADIUS_KM: f64 = 1e-6;
/// Minimum target specific angular momentum norm (km^2/s) for a
/// well-defined RSW/LVLH frame (mirrors `rpo/relative.rs`).
const MIN_TARGET_ANGULAR_MOMENTUM: f64 = 1e-12;

/// Inertial-velocity block indices in the coupled canonical rigid-body
/// flat state: the frozen layout is `[r(3), v(3)] [m] [q(4), omega(3)]
/// ...` (see `runtime/rigid_body_layout.rs`), so the velocity block of a
/// COUPLED layout is always indices 3, 4, 5.
const COUPLED_VELOCITY_INDICES: [usize; 3] = [3, 4, 5];

/// How a burn is realized.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurnKind {
    /// Ideal instantaneous delta-v at a tick boundary (M9).
    Impulse,
    /// Instantaneous delta-v that nulls the relative velocity (a
    /// velocity-match arrival impulse); applied identically to
    /// [`BurnKind::Impulse`], the kind labels how guidance computed it.
    VelocityMatch,
    /// Finite burn through the RCS thruster set and the TRUE attitude
    /// (M10; the ledger counts the COMMANDED delta-v — frozen).
    RcsFinite,
}

/// One executed burn (delta-v ledger entry).
#[derive(Debug, Clone, PartialEq)]
pub struct BurnRecord {
    /// Burn time (tick boundary), seconds.
    pub t_s: f64,
    /// Index of the RPO phase that commanded the burn.
    pub phase_index: usize,
    /// Name of the RPO phase that commanded the burn.
    pub phase_name: String,
    /// How the burn was realized.
    pub kind: BurnKind,
    /// Commanded delta-v in target LVLH axes, km/s.
    pub dv_lvlh_km_s: [f64; 3],
    /// Applied delta-v on inertial axes, km/s (LVLH-to-inertial via the
    /// inverse of `LocalOrbitalBasis::rsw` at the target state).
    pub dv_inertial_km_s: [f64; 3],
    /// Delta-v magnitude, km/s.
    pub dv_mag_km_s: f64,
    /// Burn duration, seconds: `0.0` for the instantaneous kinds
    /// ([`BurnKind::Impulse`] / [`BurnKind::VelocityMatch`]); the planned
    /// whole-tick duration for [`BurnKind::RcsFinite`] entries (M10).
    pub duration_s: f64,
}

/// Burn executor: applies impulses to the chaser truth state and keeps the
/// cumulative delta-v ledger. Internal representation is owned by the
/// rpo-sequencer-nav-burns package.
pub struct BurnExecutor {
    /// Executed-burn ledger, chronological.
    records: Vec<BurnRecord>,
    /// Cumulative commanded delta-v magnitude, km/s.
    total_dv_km_s: f64,
}

impl BurnExecutor {
    /// New executor with an empty ledger.
    #[allow(
        clippy::new_without_default,
        reason = "This package-owned burn ledger keeps construction explicit instead of implying a default mission policy."
    )]
    pub fn new() -> Self {
        Self {
            records: Vec::new(),
            total_dv_km_s: 0.0,
        }
    }

    /// Cumulative commanded delta-v magnitude, km/s. Polled by the
    /// sequencer for budget enforcement at the NEXT step (one tick late,
    /// frozen).
    pub fn total_dv_km_s(&self) -> f64 {
        self.total_dv_km_s
    }

    /// The executed-burn ledger, chronological.
    pub fn records(&self) -> &[BurnRecord] {
        &self.records
    }

    /// Consume the executor, returning the ledger.
    pub fn into_records(self) -> Vec<BurnRecord> {
        self.records
    }

    /// Execute one impulsive burn at a tick boundary, mutating the chaser
    /// flat truth state right-continuously and appending the ledger entry.
    ///
    /// FROZEN frame conversion — the ONLY LVLH-to-inertial delta-v
    /// conversion point: `c_li = LocalOrbitalBasis::rsw(target_r_km,
    /// target_v_km_s)` has rows R, S, W expressed in inertial axes, so
    /// `dv_inertial = transpose(c_li) * dv_lvlh`, implemented as
    /// `dv_i[j] = sum_i dv_lvlh[i] * c_li[i][j]`.
    ///
    /// The delta-v is added to the inertial-velocity block of the coupled
    /// canonical flat state (indices 3..6; see
    /// [`COUPLED_VELOCITY_INDICES`]).
    ///
    /// Rejections (all validation errors, nothing recorded): non-finite
    /// `dv_lvlh_km_s`; a non-coupled layout (impulsive burns need a
    /// translational block); a `state_flat` length differing from
    /// `layout.dim()`; a degenerate target state (undefined LVLH frame);
    /// and a zero-magnitude delta-v (norm below `1e-15`) — callers must
    /// not emit null burns.
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )] // Frozen scaffold signature: truth-state seam takes the full burn context.
    pub fn execute(
        &mut self,
        t_s: f64,
        phase_index: usize,
        phase_name: &str,
        kind: BurnKind,
        dv_lvlh_km_s: [f64; 3],
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        layout: RigidBodyLayout,
        state_flat: &mut [f64],
    ) -> LeibnizResult<&BurnRecord> {
        if !is_finite_vec3(dv_lvlh_km_s) {
            return Err(LeibnizError::validation(format!(
                "burn delta-v must be finite, got {dv_lvlh_km_s:?}"
            )));
        }
        if !layout.coupled() {
            return Err(LeibnizError::validation(
                "impulsive burns require a coupled rigid-body layout: the attitude-only \
                 layout has no translational block to apply the delta-v to",
            ));
        }
        if state_flat.len() != layout.dim() {
            return Err(LeibnizError::validation(format!(
                "burn state length {} does not match the rigid-body layout dimension {}",
                state_flat.len(),
                layout.dim()
            )));
        }
        // Preserve RPO-specific tolerance diagnostics before invoking the
        // fallible shared basis constructor (mirrors `rpo/relative.rs`).
        if !is_finite_vec3(target_r_km) || !is_finite_vec3(target_v_km_s) {
            return Err(LeibnizError::validation(format!(
                "burn target state must be finite, got r {target_r_km:?}, v {target_v_km_s:?}"
            )));
        }
        if norm3(target_r_km) <= MIN_TARGET_RADIUS_KM {
            return Err(LeibnizError::validation(format!(
                "burn target position norm {} km is below {} km; the RSW/LVLH frame is undefined",
                norm3(target_r_km),
                MIN_TARGET_RADIUS_KM,
            )));
        }
        if norm3(cross3(target_r_km, target_v_km_s)) <= MIN_TARGET_ANGULAR_MOMENTUM {
            return Err(LeibnizError::validation(
                "burn target position and velocity are parallel; the RSW/LVLH frame is undefined",
            ));
        }
        let dv_mag_km_s = norm3(dv_lvlh_km_s);
        if dv_mag_km_s < MIN_BURN_DV_KM_S {
            return Err(LeibnizError::validation(format!(
                "burn delta-v magnitude {dv_mag_km_s} km/s is below {MIN_BURN_DV_KM_S}; \
                 callers must not emit null burns"
            )));
        }

        // FROZEN conversion point: rows of c_li are R, S, W in inertial
        // axes, so dv_inertial = transpose(c_li) * dv_lvlh.
        let dv_inertial_km_s = lvlh_to_inertial_dv(target_r_km, target_v_km_s, dv_lvlh_km_s)?;

        // Apply right-continuously to the inertial-velocity block of the
        // frozen coupled canonical layout [r(3), v(3), ...].
        for (axis, index) in COUPLED_VELOCITY_INDICES.into_iter().enumerate() {
            state_flat[index] += dv_inertial_km_s[axis];
        }

        self.total_dv_km_s += dv_mag_km_s;
        self.records.push(BurnRecord {
            t_s,
            phase_index,
            phase_name: phase_name.to_string(),
            kind,
            dv_lvlh_km_s,
            dv_inertial_km_s,
            dv_mag_km_s,
            duration_s: 0.0,
        });
        Ok(self
            .records
            .last()
            .expect("record pushed on the line above"))
    }

    /// Record one executed finite burn (M10 [`BurnKind::RcsFinite`]): the
    /// state mutation happens through the truth dynamics (RCS forces), so
    /// this appends the COMMANDED-delta-v ledger entry only (frozen: the
    /// delta-v budget ledger counts commanded, not realized, delta-v —
    /// same as impulses).
    ///
    /// Rejections (all validation errors, nothing recorded): non-finite
    /// `dv_lvlh_km_s` or `dv_inertial_km_s`; a commanded magnitude
    /// `norm3(dv_lvlh_km_s)` below the `1e-15` null-burn floor; and a
    /// `duration_s` that is not positive finite.
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )] // Frozen scaffold signature: the ledger seam takes the full burn context.
    pub fn record_finite(
        &mut self,
        t_s: f64,
        phase_index: usize,
        phase_name: &str,
        dv_lvlh_km_s: [f64; 3],
        dv_inertial_km_s: [f64; 3],
        duration_s: f64,
    ) -> LeibnizResult<&BurnRecord> {
        if !is_finite_vec3(dv_lvlh_km_s) || !is_finite_vec3(dv_inertial_km_s) {
            return Err(LeibnizError::validation(format!(
                "finite burn record: delta-v must be finite, got LVLH \
                 {dv_lvlh_km_s:?}, inertial {dv_inertial_km_s:?}"
            )));
        }
        let dv_mag_km_s = norm3(dv_lvlh_km_s);
        if dv_mag_km_s < MIN_BURN_DV_KM_S {
            return Err(LeibnizError::validation(format!(
                "finite burn record: commanded delta-v magnitude {dv_mag_km_s} km/s \
                 is below {MIN_BURN_DV_KM_S}; callers must not emit null burns"
            )));
        }
        if !duration_s.is_finite() || duration_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "finite burn record: duration_s must be positive finite \
                 (got {duration_s})"
            )));
        }

        self.total_dv_km_s += dv_mag_km_s;
        self.records.push(BurnRecord {
            t_s,
            phase_index,
            phase_name: phase_name.to_string(),
            kind: BurnKind::RcsFinite,
            dv_lvlh_km_s,
            dv_inertial_km_s,
            dv_mag_km_s,
            duration_s,
        });
        Ok(self
            .records
            .last()
            .expect("record pushed on the line above"))
    }
}

/// Rotate a commanded LVLH delta-v onto inertial axes — the frozen
/// transpose conversion (the ONLY LVLH-to-inertial delta-v conversion in
/// the crate): the rows of `c_li = LocalOrbitalBasis::rsw(target_r, target_v)`
/// are R, S, W in inertial axes, so
/// `dv_inertial = transpose(c_li) * dv_lvlh`, implemented as
/// `dv_i[j] = sum_i dv_lvlh[i] * c_li[i][j]`. Used by
/// [`BurnExecutor::execute`] (after its degeneracy guards) and by the
/// RcsFinite burn path in `rpo/simulation/service.rs`, whose ledger entry
/// goes through [`BurnExecutor::record_finite`] (the state is not mutated
/// — the truth dynamics realize the RCS forces). Degenerate target states
/// are rejected by the shared basis constructor.
pub(crate) fn lvlh_to_inertial_dv(
    target_r_km: [f64; 3],
    target_v_km_s: [f64; 3],
    dv_lvlh_km_s: [f64; 3],
) -> LeibnizResult<[f64; 3]> {
    Ok(LocalOrbitalBasis::rsw(target_r_km, target_v_km_s)?.local_to_source(dv_lvlh_km_s))
}
