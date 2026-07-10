//! `ModemConfig` (C4): the request-boundary modem-layer configuration
//! resolving MODCOD ids and the ACM policy against the embedded table.
//!
//! FROZEN conventions: symbol rate Hz, rates bit/s; the resolved ladder
//! preserves `modcod_ids` order; achieved throughput integrates
//! `rate * (1 - FER)` per the plan freeze. The ladder is ordered
//! most-robust first (index 0 = the most robust rung), the frozen
//! convention consumed by the ACM policies in `comms/modem/acm.rs` —
//! enforced on BOTH axes: `spectral_efficiency_bits_hz` STRICTLY
//! INCREASING (stepping up buys throughput) AND the required C/N0 at
//! fixed symbol rate ([`ModCod::required_cn0_rel_db`]) STRICTLY
//! INCREASING (stepping down buys margin — the actual robustness
//! ordering; efficiency alone does NOT imply it across code families).

use crate::{
    comms::{
        input_budget::CommsInputBudget,
        modem::{
            acm::{AcmConfig, AcmPolicy, build_acm_policy},
            modcod::{ModCod, ModCodRegistry},
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Modem-layer configuration attached to a link/contact request
/// (`request.modem = None` leaves the modem columns absent).
#[derive(Debug, Clone, PartialEq)]
pub struct ModemConfig {
    /// Channel symbol rate, Hz (symbols per second).
    pub symbol_rate_hz: f64,
    /// MODCOD table ids forming the ladder (order preserved by
    /// `resolve`).
    pub modcod_ids: Vec<String>,
    /// ACM policy configuration over the ladder.
    pub acm: AcmConfig,
}

impl ModemConfig {
    /// Validate the configuration: finite strictly positive symbol rate;
    /// a non-empty ladder of unique ids that all resolve against the
    /// embedded [`ModCodRegistry`] with STRICTLY INCREASING spectral
    /// efficiency AND required C/N0 ([`ModCod::required_cn0_rel_db`])
    /// along the ladder order (index 0 = most robust, the frozen ladder
    /// convention consumed by the ACM policies);
    /// [`AcmConfig::validate`]; and one [`build_acm_policy`] dry run
    /// against the resolved ladder so `FixedModCod` / initial-rung
    /// id-resolution errors AND a hysteresis hold band narrower than the
    /// ladder's adjacent-rung margin deltas (the chatter regime) surface
    /// at the request boundary rather than mid-series.
    pub fn validate(&self) -> LeibnizResult<()> {
        CommsInputBudget.validate_modcod_count(self.modcod_ids.len())?;
        if !self.symbol_rate_hz.is_finite() || self.symbol_rate_hz <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "modem config symbol_rate_hz must be finite and > 0, got {}",
                self.symbol_rate_hz
            )));
        }
        let ladder = self.resolve_ladder()?;
        self.acm.validate()?;
        // Dry-run the policy build so Fixed/initial MODCOD ids absent from
        // the ladder are rejected at the boundary.
        let _ = build_acm_policy(&self.acm, &ladder)?;
        Ok(())
    }

    /// Resolve `modcod_ids` against the embedded table in ladder order,
    /// enforcing non-emptiness, uniqueness, and the frozen
    /// most-robust-first ladder convention on both axes (strictly
    /// increasing spectral efficiency and strictly increasing required
    /// C/N0 at fixed symbol rate).
    fn resolve_ladder(&self) -> LeibnizResult<Vec<&'static ModCod>> {
        if self.modcod_ids.is_empty() {
            return Err(LeibnizError::validation(
                "modem config modcod_ids must be non-empty",
            ));
        }
        let mut ladder: Vec<&'static ModCod> = Vec::with_capacity(self.modcod_ids.len());
        for id in &self.modcod_ids {
            let modcod = ModCodRegistry::find(id).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "modem config modcod_ids entry '{id}' is not in the embedded MODCOD table"
                ))
            })?;
            ladder.push(modcod);
        }
        for (i, a) in self.modcod_ids.iter().enumerate() {
            if self.modcod_ids[i + 1..].contains(a) {
                return Err(LeibnizError::validation(format!(
                    "modem config modcod_ids contains duplicate id '{a}'"
                )));
            }
        }
        for pair in ladder.windows(2) {
            let (lo, hi) = (pair[0], pair[1]);
            if hi.spectral_efficiency_bits_hz <= lo.spectral_efficiency_bits_hz {
                return Err(LeibnizError::validation(format!(
                    "modem config modcod_ids ladder spectral_efficiency_bits_hz must be \
                     strictly increasing (most robust rung first): '{}' ({}) is followed by \
                     '{}' ({})",
                    lo.id, lo.spectral_efficiency_bits_hz, hi.id, hi.spectral_efficiency_bits_hz
                )));
            }
            // Robustness is the required C/N0 at fixed symbol rate, NOT
            // spectral efficiency: efficiency ordering does not imply
            // threshold ordering across code families, and a
            // robustness-inverted ladder would park the ACM at a
            // non-closing "most robust" rung 0 under fade.
            if hi.required_cn0_rel_db() <= lo.required_cn0_rel_db() {
                return Err(LeibnizError::validation(format!(
                    "modem config modcod_ids ladder required C/N0 must be strictly \
                     increasing (most robust rung first — robustness is \
                     required_ebn0_db + 10*log10(efficiency) at fixed symbol rate): '{}' \
                     ({:.3} dB) is followed by '{}' ({:.3} dB), so the later rung is MORE \
                     robust and stepping down under fade would make the margin worse",
                    lo.id,
                    lo.required_cn0_rel_db(),
                    hi.id,
                    hi.required_cn0_rel_db()
                )));
            }
        }
        Ok(ladder)
    }

    /// Resolve the ladder against the embedded MODCOD table and build the
    /// ACM policy — the pair both series loops thread per sample
    /// (`comms/link/service.rs` and `comms/contacts.rs`). Re-validates
    /// defensively (single validation source; cheap over the 16-entry
    /// embedded table).
    pub(crate) fn resolve(&self) -> LeibnizResult<(Vec<&'static ModCod>, Box<dyn AcmPolicy>)> {
        self.validate()?;
        let ladder = self.resolve_ladder()?;
        let policy = build_acm_policy(&self.acm, &ladder)?;
        Ok((ladder, policy))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The 4-rung DVB-S2 ladder named by the C4 plan, most-robust first
    /// (strictly increasing embedded efficiencies 0.988861, 1.487473,
    /// 2.228124, 2.966728).
    const DVBS2_LADDER_IDS: [&str; 4] = [
        "dvbs2-qpsk-1/2",
        "dvbs2-qpsk-3/4",
        "dvbs2-8psk-3/4",
        "dvbs2-16apsk-3/4",
    ];

    fn dvbs2_ids() -> Vec<String> {
        DVBS2_LADDER_IDS.iter().map(|id| id.to_string()).collect()
    }

    /// Hysteresis band wide enough for the 4-rung DVB-S2 ladder: its
    /// largest adjacent-rung margin delta is ~3.875 dB (qpsk-3/4 to
    /// 8psk-3/4), so the (3.0, -1.0) band of width 4.0 clears the
    /// no-chatter build check.
    fn hysteresis() -> AcmConfig {
        AcmConfig::ThresholdHysteresis {
            up_threshold_db: 3.0,
            down_threshold_db: -1.0,
            initial_modcod_id: None,
        }
    }

    fn valid_config() -> ModemConfig {
        ModemConfig {
            symbol_rate_hz: 5.0e6,
            modcod_ids: dvbs2_ids(),
            acm: hysteresis(),
        }
    }

    fn expect_rejection(config: &ModemConfig, needles: &[&str]) {
        let msg = config
            .validate()
            .expect_err("expected a validation rejection")
            .to_string();
        for needle in needles {
            assert!(
                msg.contains(needle),
                "message '{msg}' should contain '{needle}'"
            );
        }
    }

    #[test]
    fn rejects_bad_symbol_rate_naming_field_and_value() {
        for bad in [0.0, -5.0e6, f64::NAN, f64::INFINITY] {
            let config = ModemConfig {
                symbol_rate_hz: bad,
                ..valid_config()
            };
            let msg = config
                .validate()
                .expect_err("bad symbol rate must be rejected")
                .to_string();
            assert!(msg.contains("symbol_rate_hz"), "message '{msg}'");
            assert!(
                msg.contains(&format!("{bad}")),
                "message '{msg}' should name the value {bad}"
            );
        }
    }

    #[test]
    fn rejects_empty_ladder() {
        let config = ModemConfig {
            modcod_ids: Vec::new(),
            ..valid_config()
        };
        expect_rejection(&config, &["modcod_ids", "non-empty"]);
    }

    #[test]
    fn rejects_unknown_id_naming_the_id() {
        let mut ids = dvbs2_ids();
        ids[2] = "no-such-modcod".to_string();
        let config = ModemConfig {
            modcod_ids: ids,
            ..valid_config()
        };
        expect_rejection(&config, &["no-such-modcod"]);
    }

    #[test]
    fn rejects_duplicate_id_naming_the_id() {
        let mut ids = dvbs2_ids();
        ids.push("dvbs2-qpsk-3/4".to_string());
        // A duplicate at the end also breaks the efficiency order, so the
        // duplicate check must fire FIRST for the message to name it.
        let config = ModemConfig {
            modcod_ids: ids,
            ..valid_config()
        };
        expect_rejection(&config, &["duplicate", "dvbs2-qpsk-3/4"]);
    }

    #[test]
    fn ladder_count_is_bounded_before_registry_and_duplicate_scans() {
        let at_limit = ModemConfig {
            modcod_ids: vec!["dvbs2-qpsk-1/2".to_string(); crate::comms::MAX_MODEM_MODCODS],
            ..valid_config()
        };
        expect_rejection(&at_limit, &["duplicate"]);

        let above_limit = ModemConfig {
            modcod_ids: vec!["no-such-modcod".to_string(); crate::comms::MAX_MODEM_MODCODS + 1],
            ..valid_config()
        };
        expect_rejection(&above_limit, &["modcod_ids", "supported limit"]);
    }

    #[test]
    fn rejects_non_increasing_efficiency_naming_both_ids() {
        // Swap rungs 1 and 2: 8psk-3/4 (2.228124) before qpsk-3/4
        // (1.487473) breaks the strictly-increasing ladder convention.
        let ids = vec![
            "dvbs2-qpsk-1/2".to_string(),
            "dvbs2-8psk-3/4".to_string(),
            "dvbs2-qpsk-3/4".to_string(),
            "dvbs2-16apsk-3/4".to_string(),
        ];
        let config = ModemConfig {
            modcod_ids: ids,
            ..valid_config()
        };
        expect_rejection(
            &config,
            &[
                "strictly increasing",
                "dvbs2-8psk-3/4",
                "dvbs2-qpsk-3/4",
                "2.228124",
                "1.487473",
            ],
        );
    }

    /// A robustness-inverted ladder passes the efficiency ordering but
    /// must be rejected on the required-C/N0 ordering: uncoded BPSK
    /// (efficiency 1.0, threshold 9.6 dB) followed by dvbs2-qpsk-3/5
    /// (efficiency 1.188304, threshold ~2.23 dB) makes index 0 the LEAST
    /// robust rung — the ACM would park at a non-closing rung under fade.
    #[test]
    fn rejects_robustness_inverted_mixed_family_ladder_naming_both_ids() {
        let config = ModemConfig {
            modcod_ids: vec![
                "ccsds-uncoded-bpsk".to_string(),
                "dvbs2-qpsk-3/5".to_string(),
            ],
            acm: AcmConfig::FixedModCod {
                modcod_id: "ccsds-uncoded-bpsk".to_string(),
            },
            ..valid_config()
        };
        expect_rejection(
            &config,
            &[
                "required C/N0",
                "strictly increasing",
                "ccsds-uncoded-bpsk",
                "dvbs2-qpsk-3/5",
            ],
        );
    }

    /// A hysteresis hold band narrower than the ladder's largest
    /// adjacent-rung margin delta (~3.875 dB here) is the chatter regime
    /// and must be rejected by the `build_acm_policy` dry run at the
    /// request boundary: the old fixture band (3.0, 0.0) chatters on the
    /// 4-rung DVB-S2 ladder at constant C/N0. The first offending pair
    /// (qpsk-1/2 to qpsk-3/4, delta ~3.033 dB) is the one reported.
    #[test]
    fn rejects_hold_band_narrower_than_ladder_margin_delta() {
        let config = ModemConfig {
            acm: AcmConfig::ThresholdHysteresis {
                up_threshold_db: 3.0,
                down_threshold_db: 0.0,
                initial_modcod_id: None,
            },
            ..valid_config()
        };
        expect_rejection(
            &config,
            &[
                "hold band",
                "dvbs2-qpsk-1/2",
                "dvbs2-qpsk-3/4",
                "up_threshold_db",
                "down_threshold_db",
            ],
        );
    }

    #[test]
    fn bubbles_acm_threshold_error() {
        let config = ModemConfig {
            acm: AcmConfig::ThresholdHysteresis {
                up_threshold_db: 0.0,
                down_threshold_db: 3.0,
                initial_modcod_id: None,
            },
            ..valid_config()
        };
        expect_rejection(&config, &["up_threshold_db", "down_threshold_db"]);
    }

    #[test]
    fn bubbles_unknown_fixed_id_from_the_policy_build() {
        // The id resolves in the TABLE but is absent from the LADDER, so
        // only the build_acm_policy dry run can catch it.
        let config = ModemConfig {
            acm: AcmConfig::FixedModCod {
                modcod_id: "ccsds-uncoded-bpsk".to_string(),
            },
            ..valid_config()
        };
        expect_rejection(&config, &["ccsds-uncoded-bpsk", "ladder"]);
    }

    #[test]
    fn bubbles_unknown_initial_id_from_the_policy_build() {
        let config = ModemConfig {
            acm: AcmConfig::ThresholdHysteresis {
                up_threshold_db: 3.0,
                down_threshold_db: -1.0,
                initial_modcod_id: Some("ccsds-ldpc-1/2-qpsk".to_string()),
            },
            ..valid_config()
        };
        expect_rejection(&config, &["ccsds-ldpc-1/2-qpsk", "ladder"]);
    }

    #[test]
    fn happy_path_resolves_the_four_rung_dvbs2_ladder() {
        let config = valid_config();
        config.validate().expect("config should validate");

        let (ladder, policy) = config.resolve().expect("config should resolve");
        assert_eq!(ladder.len(), 4);
        for (rung, expected_id) in ladder.iter().zip(DVBS2_LADDER_IDS) {
            assert_eq!(rung.id, expected_id, "ladder preserves modcod_ids order");
        }
        for pair in ladder.windows(2) {
            assert!(
                pair[1].spectral_efficiency_bits_hz > pair[0].spectral_efficiency_bits_hz,
                "efficiencies must be strictly increasing"
            );
        }
        assert_eq!(policy.policy_id(), "threshold_hysteresis");
        assert_eq!(policy.initial_index(), 0, "default start = most robust");
    }

    #[test]
    fn happy_path_fixed_policy_resolves_to_its_ladder_index() {
        let config = ModemConfig {
            acm: AcmConfig::FixedModCod {
                modcod_id: "dvbs2-8psk-3/4".to_string(),
            },
            ..valid_config()
        };
        let (ladder, policy) = config.resolve().expect("config should resolve");
        assert_eq!(policy.policy_id(), "fixed_mod_cod");
        assert_eq!(policy.initial_index(), 2);
        assert_eq!(ladder[policy.initial_index()].id, "dvbs2-8psk-3/4");
    }
}
