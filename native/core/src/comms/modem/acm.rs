//! Adaptive coding and modulation (C4, plan DOMAIN layer): the ACM
//! policy seam switching MODCOD ladder indices on the link margin.
//!
//! FROZEN conventions: `margin_db = achieved - required` (dB, all dB math
//! through the `comms/link/units.rs` helpers); policies are STATELESS AND
//! PURE — the caller threads `current_index` between samples; registry
//! idiom per `adcs/guidance/modes.rs`: a pure-data closed config enum
//! plus a build factory with an exhaustive match and NO wildcard arm.
//!
//! FROZEN policy semantics: the margin fed to [`AcmPolicy::next_index`]
//! is the link margin of the CURRENTLY SELECTED modcod at the current
//! sample (`margin_db` = achieved Eb/N0 of the current rung minus its
//! `required_ebn0_db`; the frozen margin sign, computed by the caller).
//! [`AcmConfig::FixedModCod`]: `initial_index` and `next_index` both
//! always return the resolved fixed index, ignoring the margin.
//! [`AcmConfig::ThresholdHysteresis`], one rung per decision tick: if
//! `margin_db` is STRICTLY GREATER than `up_threshold_db`, step one rung
//! up capped at the ladder top index; if `margin_db` is STRICTLY LESS
//! than `down_threshold_db`, step one rung down floored at 0; otherwise
//! hold the current index. Equality with either threshold HOLDS the rung
//! (strict inequalities frozen). A NaN margin holds the current index
//! (fail-soft: `next_index` never panics). The ladder is ordered
//! most-robust first (the `ModemConfig` contract in `comms/modem/
//! config.rs`), so the default starting rung is index 0.

use crate::{
    comms::modem::modcod::ModCod,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// One ACM switching policy over a resolved MODCOD ladder (indices into
/// the ladder; ladder-order semantics owned by c4-modem-acm).
///
/// Deliberately STATELESS AND PURE (and object safe): the caller owns
/// `current_index` between samples; [`Self::next_index`] maps
/// (current index, margin) to the next index deterministically.
pub trait AcmPolicy: Send + Sync {
    /// Stable policy identifier.
    fn policy_id(&self) -> &'static str;

    /// Ladder index selected before the first sample.
    fn initial_index(&self) -> usize;

    /// Ladder index for the next sample, given the current index and the
    /// link margin (dB, FROZEN sign: `margin_db = achieved - required`).
    fn next_index(&self, current_index: usize, margin_db: f64) -> usize;
}

/// Declarative ACM configuration (pure-data closed enum; registry idiom).
#[derive(Debug, Clone, PartialEq)]
pub enum AcmConfig {
    /// Always transmit the named MODCOD (no switching).
    FixedModCod {
        /// Table id of the fixed MODCOD.
        modcod_id: String,
    },
    /// Threshold-with-hysteresis ladder switching on the link margin
    /// (FROZEN margin sign: `margin_db = achieved - required`).
    ThresholdHysteresis {
        /// Margin STRICTLY ABOVE which the policy steps one rung up, dB
        /// (equality with the threshold HOLDS the rung — the frozen
        /// strict-inequality semantics).
        up_threshold_db: f64,
        /// Margin STRICTLY BELOW which the policy steps one rung down,
        /// dB (equality with the threshold HOLDS the rung — the frozen
        /// strict-inequality semantics).
        down_threshold_db: f64,
        /// Table id of the starting MODCOD; `None` selects the policy's
        /// default starting rung.
        initial_modcod_id: Option<String>,
    },
}

impl AcmConfig {
    /// Validate the self-contained numerics of the configuration.
    ///
    /// Both thresholds must be finite and `up_threshold_db` must be
    /// STRICTLY greater than `down_threshold_db` (an open hold band must
    /// exist between the thresholds — the ladder-independent half of the
    /// frozen no-chatter guarantee; the ladder-dependent half, hold band
    /// at least the largest adjacent-rung margin delta, lives in
    /// [`build_acm_policy`] where the resolved ladder is available).
    /// Ladder-membership checks live in [`build_acm_policy`].
    ///
    /// Exhaustive match with NO wildcard arm: a new variant must not
    /// compile until it gets an arm here and in [`build_acm_policy`].
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            AcmConfig::FixedModCod { modcod_id: _ } => Ok(()),
            AcmConfig::ThresholdHysteresis {
                up_threshold_db,
                down_threshold_db,
                initial_modcod_id: _,
            } => {
                if !up_threshold_db.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "ACM ThresholdHysteresis up_threshold_db must be finite, \
                         got {up_threshold_db}"
                    )));
                }
                if !down_threshold_db.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "ACM ThresholdHysteresis down_threshold_db must be finite, \
                         got {down_threshold_db}"
                    )));
                }
                if up_threshold_db <= down_threshold_db {
                    return Err(LeibnizError::validation(format!(
                        "ACM ThresholdHysteresis up_threshold_db ({up_threshold_db}) \
                         must be strictly greater than down_threshold_db \
                         ({down_threshold_db}): an open hold band between the \
                         thresholds is the ladder-independent half of the frozen \
                         no-chatter guarantee"
                    )));
                }
                Ok(())
            }
        }
    }
}

/// Fixed-MODCOD policy: every query returns the resolved ladder index,
/// ignoring the margin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct FixedModCodPolicy {
    /// Resolved ladder index of the fixed MODCOD.
    index: usize,
}

impl AcmPolicy for FixedModCodPolicy {
    fn policy_id(&self) -> &'static str {
        "fixed_mod_cod"
    }

    fn initial_index(&self) -> usize {
        self.index
    }

    fn next_index(&self, _current_index: usize, _margin_db: f64) -> usize {
        self.index
    }
}

/// Threshold-with-hysteresis policy: one rung per decision tick, strict
/// threshold comparisons, saturating at the ladder ends.
///
/// Holds only immutable configuration (thresholds, the resolved initial
/// index, the ladder top index) — never mutable state; the caller owns
/// `current_index` between samples.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ThresholdHysteresisPolicy {
    /// Margin strictly above which the policy steps one rung up, dB.
    up_threshold_db: f64,
    /// Margin strictly below which the policy steps one rung down, dB.
    down_threshold_db: f64,
    /// Resolved starting ladder index.
    initial_index: usize,
    /// Highest valid ladder index (`ladder.len() - 1`).
    top_index: usize,
}

impl AcmPolicy for ThresholdHysteresisPolicy {
    fn policy_id(&self) -> &'static str {
        "threshold_hysteresis"
    }

    fn initial_index(&self) -> usize {
        self.initial_index
    }

    fn next_index(&self, current_index: usize, margin_db: f64) -> usize {
        // Strict comparisons (frozen): equality with either threshold
        // holds the rung, and a NaN margin fails both comparisons and
        // holds the current index (fail-soft; this method never panics).
        if margin_db > self.up_threshold_db {
            current_index.saturating_add(1).min(self.top_index)
        } else if margin_db < self.down_threshold_db {
            current_index.saturating_sub(1)
        } else {
            current_index
        }
    }
}

// Compile-time Send + Sync assertions (always checked, not just during
// tests) — the constraint.rs idiom; `Box<dyn AcmPolicy>` crosses thread
// boundaries in the batch services.
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<FixedModCodPolicy>();
    assert_send_sync::<ThresholdHysteresisPolicy>();
};

/// Resolve `modcod_id` to a ladder index by exact id match.
fn ladder_index_of(ladder: &[&'static ModCod], modcod_id: &str) -> LeibnizResult<usize> {
    ladder
        .iter()
        .position(|modcod| modcod.id == modcod_id)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "ACM MODCOD id '{modcod_id}' is not in the resolved ladder"
            ))
        })
}

/// Build the policy for `config` over the resolved MODCOD `ladder`
/// (exhaustive match with NO wildcard arm: a new [`AcmConfig`] variant
/// must not compile until it gets an arm here and in
/// [`AcmConfig::validate`]).
///
/// Validates `config` first, rejects an empty ladder, and resolves
/// MODCOD ids to ladder indices by exact id match.
/// [`AcmConfig::ThresholdHysteresis`] without an `initial_modcod_id`
/// starts at index 0, the most robust rung (the ladder is ordered
/// most-robust first per the `ModemConfig` contract).
///
/// The ladder-dependent half of the frozen no-chatter guarantee is
/// enforced here: because the margin fed to the policy is recomputed
/// against the CURRENT rung each tick, stepping between adjacent rungs
/// shifts the next margin by the rungs' required-C/N0 delta
/// ([`ModCod::required_cn0_rel_db`], symbol-rate independent), so a
/// hysteresis hold band `up - down` narrower than ANY adjacent delta
/// admits a constant C/N0 that alternates the two rungs on every sample
/// forever. Such configs are rejected; a band at least the largest delta
/// makes the walk settle monotonically at constant C/N0.
pub fn build_acm_policy(
    config: &AcmConfig,
    ladder: &[&'static ModCod],
) -> LeibnizResult<Box<dyn AcmPolicy>> {
    config.validate()?;
    if ladder.is_empty() {
        return Err(LeibnizError::validation(
            "ACM policy requires a non-empty MODCOD ladder",
        ));
    }
    match config {
        AcmConfig::FixedModCod { modcod_id } => {
            let index = ladder_index_of(ladder, modcod_id)?;
            Ok(Box::new(FixedModCodPolicy { index }))
        }
        AcmConfig::ThresholdHysteresis {
            up_threshold_db,
            down_threshold_db,
            initial_modcod_id,
        } => {
            let hold_band_db = up_threshold_db - down_threshold_db;
            for pair in ladder.windows(2) {
                let (lo, hi) = (pair[0], pair[1]);
                let delta_db = hi.required_cn0_rel_db() - lo.required_cn0_rel_db();
                if hold_band_db < delta_db {
                    return Err(LeibnizError::validation(format!(
                        "ACM ThresholdHysteresis hold band up_threshold_db - \
                         down_threshold_db ({hold_band_db:.3} dB) is narrower than the \
                         adjacent-rung margin delta between '{}' and '{}' ({delta_db:.3} \
                         dB): a constant C/N0 with '{}' margin inside \
                         ({up_threshold_db}, {} + {delta_db:.3}) would alternate the two \
                         rungs on every sample forever (the ladder-dependent half of the \
                         frozen no-chatter guarantee)",
                        lo.id, hi.id, lo.id, down_threshold_db
                    )));
                }
            }
            let initial_index = match initial_modcod_id {
                Some(id) => ladder_index_of(ladder, id)?,
                None => 0,
            };
            Ok(Box::new(ThresholdHysteresisPolicy {
                up_threshold_db: *up_threshold_db,
                down_threshold_db: *down_threshold_db,
                initial_index,
                top_index: ladder.len() - 1,
            }))
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::comms::modem::modcod::{CodingScheme, ModCodRegistry, Modulation};

    /// Test-local two-rung ladder whose adjacent-rung margin delta
    /// `required_cn0_rel_db(1) - required_cn0_rel_db(0)` is
    /// `10*log10(1.2) + 1.0 ~= 1.79 dB` — comfortably inside the 3.0 dB
    /// hold band the tests use, so `build_acm_policy`'s ladder-dependent
    /// no-chatter check passes and the threshold/walk oracles below stay
    /// purely analytic in the synthetic margins.
    static TWO_RUNG_LADDER: [ModCod; 2] = [
        ModCod {
            id: "test-two-rung-0",
            modulation: Modulation::Qpsk,
            coding: CodingScheme::Dvbs2Ldpc,
            required_ebn0_db: 1.0,
            spectral_efficiency_bits_hz: 1.0,
            frame_bits: 32_208,
        },
        ModCod {
            id: "test-two-rung-1",
            modulation: Modulation::Qpsk,
            coding: CodingScheme::Dvbs2Ldpc,
            required_ebn0_db: 2.0,
            spectral_efficiency_bits_hz: 1.2,
            frame_bits: 38_688,
        },
    ];

    /// 4-rung walk ladder, most-robust first (test-local ids so the walk
    /// tests never depend on the embedded table contents). Every
    /// adjacent-rung margin delta is `10*log10(1.2) + 0.5 ~= 1.29 dB`,
    /// inside the 3.0 dB hold band of the tests.
    static WALK_LADDER: [ModCod; 4] = [
        ModCod {
            id: "test-rung-0",
            modulation: Modulation::Bpsk,
            coding: CodingScheme::CcsdsLdpcR12,
            required_ebn0_db: 0.5,
            spectral_efficiency_bits_hz: 0.5,
            frame_bits: 16_384,
        },
        ModCod {
            id: "test-rung-1",
            modulation: Modulation::Qpsk,
            coding: CodingScheme::CcsdsLdpcR12,
            required_ebn0_db: 1.0,
            spectral_efficiency_bits_hz: 0.6,
            frame_bits: 16_384,
        },
        ModCod {
            id: "test-rung-2",
            modulation: Modulation::Psk8,
            coding: CodingScheme::CcsdsLdpcR23,
            required_ebn0_db: 1.5,
            spectral_efficiency_bits_hz: 0.72,
            frame_bits: 16_384,
        },
        ModCod {
            id: "test-rung-3",
            modulation: Modulation::Apsk16,
            coding: CodingScheme::CcsdsLdpcR45,
            required_ebn0_db: 2.0,
            spectral_efficiency_bits_hz: 0.864,
            frame_bits: 16_384,
        },
    ];

    fn two_rung_ladder() -> Vec<&'static ModCod> {
        TWO_RUNG_LADDER.iter().collect()
    }

    fn four_rung_ladder() -> Vec<&'static ModCod> {
        WALK_LADDER.iter().collect()
    }

    fn hysteresis_config(up_threshold_db: f64, down_threshold_db: f64) -> AcmConfig {
        AcmConfig::ThresholdHysteresis {
            up_threshold_db,
            down_threshold_db,
            initial_modcod_id: None,
        }
    }

    fn assert_err_contains<T>(result: LeibnizResult<T>, needles: &[&str]) {
        let message = result
            .map(|_| ())
            .expect_err("expected a validation error")
            .to_string();
        for needle in needles {
            assert!(
                message.contains(needle),
                "expected '{needle}' in error message: {message}"
            );
        }
    }

    /// Sinusoidal-fade margin series: `1.5 + amplitude * sin(2 pi k / 40)`.
    fn sinusoidal_margin_db(amplitude_db: f64, k: usize) -> f64 {
        1.5 + amplitude_db * (2.0 * PI * k as f64 / 40.0).sin()
    }

    /// Drive the caller loop (the c4-series-integration contract: the
    /// caller owns `current_index`) and return the index after each tick.
    fn drive(policy: &dyn AcmPolicy, margins_db: &[f64]) -> Vec<usize> {
        let mut current = policy.initial_index();
        margins_db
            .iter()
            .map(|&margin_db| {
                current = policy.next_index(current, margin_db);
                current
            })
            .collect()
    }

    // MILESTONE KEY TEST (C4): deterministic hysteresis on a synthetic
    // sinusoidal fade — analytic crossing count, no chatter. The margin
    // 1.5 + 6.0 sin(2 pi k / 40) over k in 0..400 covers exactly 10 full
    // periods; each period strictly up-crosses 3.0 once and strictly
    // down-crosses 0.0 once, so the policy must switch EXACTLY 20 times
    // (10 up, 10 down), strictly alternating, one rung at a time.
    #[test]
    fn milestone_key_hysteresis_sinusoidal_fade_switches_exactly_twenty_times() {
        let ladder = two_rung_ladder();
        let config = hysteresis_config(3.0, 0.0);
        // Object safety: hold the policy as a boxed trait object and call
        // through it exclusively.
        let policy: Box<dyn AcmPolicy> = build_acm_policy(&config, &ladder).unwrap();
        assert_eq!(policy.policy_id(), "threshold_hysteresis");

        let mut current = policy.initial_index();
        assert_eq!(current, 0, "default initial rung is index 0 (most robust)");

        let mut deltas: Vec<isize> = Vec::new();
        for k in 0..400 {
            let next = policy.next_index(current, sinusoidal_margin_db(6.0, k));
            if next != current {
                deltas.push(next as isize - current as isize);
            }
            current = next;
        }

        assert_eq!(
            deltas.len(),
            20,
            "analytic crossing count: 10 strict up-crossings of 3.0 and 10 \
             strict down-crossings of 0.0"
        );
        assert_eq!(deltas.iter().filter(|&&d| d == 1).count(), 10);
        assert_eq!(deltas.iter().filter(|&&d| d == -1).count(), 10);
        for (i, delta) in deltas.iter().enumerate() {
            assert_eq!(delta.abs(), 1, "index only ever changes by exactly 1");
            let expected = if i % 2 == 0 { 1 } else { -1 };
            assert_eq!(
                *delta, expected,
                "switches strictly alternate up/down (switch {i})"
            );
        }
    }

    #[test]
    fn hysteresis_holds_inside_the_open_band_with_zero_switches() {
        let ladder = two_rung_ladder();
        let policy: Box<dyn AcmPolicy> =
            build_acm_policy(&hysteresis_config(3.0, 0.0), &ladder).unwrap();

        // 1.5 + 0.5 sin(.) stays in [1.0, 2.0], strictly inside (0.0, 3.0).
        let margins: Vec<f64> = (0..400).map(|k| sinusoidal_margin_db(0.5, k)).collect();
        let indices = drive(policy.as_ref(), &margins);
        assert!(
            indices.iter().all(|&index| index == policy.initial_index()),
            "chatter-free band: zero switches over 400 ticks"
        );
    }

    #[test]
    fn hysteresis_replay_is_bit_identical() {
        let ladder = two_rung_ladder();
        let policy: Box<dyn AcmPolicy> =
            build_acm_policy(&hysteresis_config(3.0, 0.0), &ladder).unwrap();

        let margins: Vec<f64> = (0..400).map(|k| sinusoidal_margin_db(6.0, k)).collect();
        let first = drive(policy.as_ref(), &margins);
        let second = drive(policy.as_ref(), &margins);
        assert_eq!(
            first, second,
            "replaying the same margin series yields identical index sequences"
        );
    }

    #[test]
    fn ladder_walk_up_reaches_the_top_in_three_ticks_and_holds() {
        let ladder = four_rung_ladder();
        let policy: Box<dyn AcmPolicy> =
            build_acm_policy(&hysteresis_config(3.0, 0.0), &ladder).unwrap();

        assert_eq!(policy.initial_index(), 0);
        let indices = drive(policy.as_ref(), &[10.0; 6]);
        assert_eq!(
            indices,
            vec![1, 2, 3, 3, 3, 3],
            "one rung per tick, top index 3 reached in exactly 3 ticks, then holds"
        );
    }

    #[test]
    fn ladder_walk_down_reaches_index_zero_one_rung_per_tick_and_holds() {
        let ladder = four_rung_ladder();
        let config = AcmConfig::ThresholdHysteresis {
            up_threshold_db: 3.0,
            down_threshold_db: 0.0,
            initial_modcod_id: Some("test-rung-3".to_string()),
        };
        let policy: Box<dyn AcmPolicy> = build_acm_policy(&config, &ladder).unwrap();

        assert_eq!(policy.initial_index(), 3);
        let indices = drive(policy.as_ref(), &[-10.0; 6]);
        assert_eq!(
            indices,
            vec![2, 1, 0, 0, 0, 0],
            "one rung per tick down to 0, then holds (floored at 0)"
        );
    }

    #[test]
    fn margins_exactly_on_either_threshold_hold_the_rung() {
        let ladder = two_rung_ladder();
        let policy: Box<dyn AcmPolicy> =
            build_acm_policy(&hysteresis_config(3.0, 0.0), &ladder).unwrap();

        // Equality with either threshold HOLDS (strict inequalities frozen).
        assert_eq!(policy.next_index(0, 3.0), 0);
        assert_eq!(policy.next_index(1, 3.0), 1);
        assert_eq!(policy.next_index(0, 0.0), 0);
        assert_eq!(policy.next_index(1, 0.0), 1);
    }

    #[test]
    fn nan_margin_holds_the_rung() {
        let ladder = two_rung_ladder();
        let policy: Box<dyn AcmPolicy> =
            build_acm_policy(&hysteresis_config(3.0, 0.0), &ladder).unwrap();

        assert_eq!(policy.next_index(0, f64::NAN), 0);
        assert_eq!(policy.next_index(1, f64::NAN), 1);
    }

    #[test]
    fn fixed_mod_cod_returns_the_resolved_index_regardless_of_margin() {
        let ladder = four_rung_ladder();
        let config = AcmConfig::FixedModCod {
            modcod_id: "test-rung-2".to_string(),
        };
        let policy: Box<dyn AcmPolicy> = build_acm_policy(&config, &ladder).unwrap();

        assert_eq!(policy.policy_id(), "fixed_mod_cod");
        assert_eq!(policy.initial_index(), 2);
        for margin_db in [-100.0, -10.0, 0.0, 3.0, 100.0, f64::NAN] {
            for current_index in 0..ladder.len() {
                assert_eq!(policy.next_index(current_index, margin_db), 2);
            }
        }
    }

    #[test]
    fn validate_rejects_equal_thresholds_naming_both_fields_and_values() {
        assert_err_contains(
            hysteresis_config(2.5, 2.5).validate(),
            &["up_threshold_db", "down_threshold_db", "2.5"],
        );
    }

    #[test]
    fn validate_rejects_inverted_thresholds_naming_both_fields_and_values() {
        assert_err_contains(
            hysteresis_config(1.0, 4.0).validate(),
            &["up_threshold_db", "down_threshold_db", "1", "4"],
        );
    }

    #[test]
    fn validate_rejects_non_finite_thresholds() {
        assert_err_contains(
            hysteresis_config(f64::NAN, 0.0).validate(),
            &["up_threshold_db", "finite"],
        );
        assert_err_contains(
            hysteresis_config(f64::INFINITY, 0.0).validate(),
            &["up_threshold_db", "finite"],
        );
        assert_err_contains(
            hysteresis_config(3.0, f64::NAN).validate(),
            &["down_threshold_db", "finite"],
        );
        assert_err_contains(
            hysteresis_config(3.0, f64::NEG_INFINITY).validate(),
            &["down_threshold_db", "finite"],
        );
    }

    #[test]
    fn fixed_mod_cod_config_validates() {
        let config = AcmConfig::FixedModCod {
            modcod_id: "anything".to_string(),
        };
        assert!(config.validate().is_ok());
    }

    #[test]
    fn build_rejects_an_empty_ladder() {
        assert_err_contains(
            build_acm_policy(&hysteresis_config(3.0, 0.0), &[]),
            &["non-empty", "ladder"],
        );
        let fixed = AcmConfig::FixedModCod {
            modcod_id: "dvbs2-qpsk-1/2".to_string(),
        };
        assert_err_contains(build_acm_policy(&fixed, &[]), &["non-empty", "ladder"]);
    }

    #[test]
    fn build_rejects_an_invalid_config_before_ladder_resolution() {
        let ladder = two_rung_ladder();
        assert_err_contains(
            build_acm_policy(&hysteresis_config(0.0, 3.0), &ladder),
            &["up_threshold_db", "down_threshold_db"],
        );
    }

    /// Ladder-dependent no-chatter guarantee: a hold band narrower than
    /// an adjacent-rung margin delta is rejected by the build. The real
    /// embedded rungs dvbs2-qpsk-3/4 to dvbs2-8psk-3/4 have delta
    /// `10*log10(2.228124/1.487473) + (4.43 - 2.31) ~= 3.875 dB`, so the
    /// 3.0 dB band (3.0, 0.0) — and the 2.0 dB band (3.0, 1.0) on the
    /// full 4-rung C4 ladder — sit in the chatter regime, while the
    /// 4.0 dB band (3.0, -1.0) clears every delta and builds.
    #[test]
    fn build_rejects_hold_band_narrower_than_adjacent_rung_delta() {
        let pair_ladder: Vec<&'static ModCod> = vec![
            ModCodRegistry::find("dvbs2-qpsk-3/4").expect("embedded rung"),
            ModCodRegistry::find("dvbs2-8psk-3/4").expect("embedded rung"),
        ];
        assert_err_contains(
            build_acm_policy(&hysteresis_config(3.0, 0.0), &pair_ladder),
            &[
                "hold band",
                "dvbs2-qpsk-3/4",
                "dvbs2-8psk-3/4",
                "up_threshold_db",
                "down_threshold_db",
            ],
        );

        let full_ladder: Vec<&'static ModCod> = [
            "dvbs2-qpsk-1/2",
            "dvbs2-qpsk-3/4",
            "dvbs2-8psk-3/4",
            "dvbs2-16apsk-3/4",
        ]
        .iter()
        .map(|id| ModCodRegistry::find(id).expect("embedded rung"))
        .collect();
        // The first offending pair is reported: qpsk-1/2 to qpsk-3/4
        // (delta ~3.033 dB) already exceeds the 2.0 dB band.
        assert_err_contains(
            build_acm_policy(&hysteresis_config(3.0, 1.0), &full_ladder),
            &["hold band", "dvbs2-qpsk-1/2", "dvbs2-qpsk-3/4"],
        );
        build_acm_policy(&hysteresis_config(3.0, -1.0), &full_ladder)
            .expect("a 4.0 dB band clears every adjacent-rung delta of the C4 ladder");
    }

    /// Closed-loop no-chatter oracle at RUNG-DEPENDENT margins (the
    /// regime the caller in `comms/link/service.rs` operates in): for a
    /// fine sweep of constant C/N0 values across every rung transition
    /// of the embedded 4-rung C4 ladder, the index walk under a
    /// validated band settles within `ladder.len()` ticks and then never
    /// changes again — no alternation at any constant input.
    #[test]
    fn constant_cn0_settles_without_chatter_on_a_validated_band() {
        let ladder: Vec<&'static ModCod> = [
            "dvbs2-qpsk-1/2",
            "dvbs2-qpsk-3/4",
            "dvbs2-8psk-3/4",
            "dvbs2-16apsk-3/4",
        ]
        .iter()
        .map(|id| ModCodRegistry::find(id).expect("embedded rung"))
        .collect();
        let policy: Box<dyn AcmPolicy> =
            build_acm_policy(&hysteresis_config(3.0, -1.0), &ladder).unwrap();

        // cn0_rel sweeps [-5, 20] dB in 0.05 dB steps: rung-0 margins
        // from -6 to 19 dB, covering every up/down transition band.
        for k in 0..=500 {
            let cn0_rel_db = -5.0 + 0.05 * k as f64;
            let mut index = policy.initial_index();
            let mut history = Vec::with_capacity(32);
            for _ in 0..32 {
                // The caller's margin recompute against the CURRENT rung
                // (`ModemSeriesState::step` modulo the constant db(Rs)).
                let margin_db = cn0_rel_db - ladder[index].required_cn0_rel_db();
                index = policy.next_index(index, margin_db);
                history.push(index);
            }
            let settled = history[ladder.len()];
            assert!(
                history[ladder.len()..].iter().all(|&i| i == settled),
                "cn0_rel {cn0_rel_db} dB: index walk must settle within {} ticks and hold, \
                 got {history:?}",
                ladder.len()
            );
        }
    }

    #[test]
    fn build_rejects_a_fixed_mod_cod_id_absent_from_the_ladder() {
        let ladder = two_rung_ladder();
        let config = AcmConfig::FixedModCod {
            modcod_id: "no-such-modcod".to_string(),
        };
        assert_err_contains(build_acm_policy(&config, &ladder), &["no-such-modcod"]);
    }

    #[test]
    fn build_rejects_an_initial_mod_cod_id_absent_from_the_ladder() {
        let ladder = two_rung_ladder();
        let config = AcmConfig::ThresholdHysteresis {
            up_threshold_db: 3.0,
            down_threshold_db: 0.0,
            initial_modcod_id: Some("missing-rung".to_string()),
        };
        assert_err_contains(build_acm_policy(&config, &ladder), &["missing-rung"]);
    }

    #[test]
    fn hysteresis_initial_mod_cod_id_resolves_by_exact_id_match() {
        let ladder = two_rung_ladder();
        let config = AcmConfig::ThresholdHysteresis {
            up_threshold_db: 3.0,
            down_threshold_db: 0.0,
            initial_modcod_id: Some(ladder[1].id.to_string()),
        };
        let policy: Box<dyn AcmPolicy> = build_acm_policy(&config, &ladder).unwrap();
        assert_eq!(policy.initial_index(), 1);
    }
}
