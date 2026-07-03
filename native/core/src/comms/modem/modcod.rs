//! MODCOD tables (C4, plan DOMAIN layer): the SINGLE HOME for the
//! embedded modulation-and-coding definitions (plan freeze: MODCOD tables
//! live in `comms/modem/`).
//!
//! FROZEN conventions: dB discipline — `required_ebn0_db` is a plain dB
//! quantity combined only through the named helpers in
//! `comms/link/units.rs`; rates bit/s; frequencies Hz. Pure data: no
//! serde, no PyO3, no RNG.
//!
//! The embedded values are representative round-offs of the published
//! standards (CCSDS 130.1-G-3 for the CCSDS rows, ETSI EN 302 307-1
//! V1.4.1 Table 13 for the DVB-S2 rows). Internal consistency against
//! the embedded literals is the test contract for this module; external
//! baselines arrive at C10.

use crate::comms::link::units::db;

/// Modulation scheme of a MODCOD entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Modulation {
    /// Binary phase-shift keying (1 bit/symbol).
    Bpsk,
    /// Quadrature phase-shift keying (2 bits/symbol).
    Qpsk,
    /// 8-ary phase-shift keying (3 bits/symbol).
    Psk8,
    /// 16-ary amplitude-and-phase-shift keying (4 bits/symbol).
    Apsk16,
}

impl Modulation {
    /// Lowercase stable identifier (`bpsk` / `qpsk` / `8psk` / `16apsk`).
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Bpsk => "bpsk",
            Self::Qpsk => "qpsk",
            Self::Psk8 => "8psk",
            Self::Apsk16 => "16apsk",
        }
    }

    /// Bits carried per channel symbol.
    pub fn bits_per_symbol(self) -> f64 {
        match self {
            Self::Bpsk => 1.0,
            Self::Qpsk => 2.0,
            Self::Psk8 => 3.0,
            Self::Apsk16 => 4.0,
        }
    }
}

/// Forward error-correction scheme of a MODCOD entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodingScheme {
    /// No channel coding.
    Uncoded,
    /// Convolutional, rate 1/2, constraint length 7.
    ConvolutionalR12K7,
    /// Reed-Solomon (255,223) alone (no inner code).
    ReedSolomonRs255223,
    /// Concatenated convolutional + Reed-Solomon.
    ConcatenatedConvRs,
    /// CCSDS turbo, rate 1/2 (131.0-B family, 8920-bit block).
    CcsdsTurboR12,
    /// CCSDS turbo, rate 1/6 (131.0-B family, 8920-bit block).
    CcsdsTurboR16,
    /// CCSDS LDPC, rate 1/2.
    CcsdsLdpcR12,
    /// CCSDS LDPC, rate 2/3.
    CcsdsLdpcR23,
    /// CCSDS LDPC, rate 4/5.
    CcsdsLdpcR45,
    /// DVB-S2 LDPC (long frame).
    Dvbs2Ldpc,
}

impl CodingScheme {
    /// Lowercase stable identifier.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Uncoded => "uncoded",
            Self::ConvolutionalR12K7 => "conv-r1/2-k7",
            Self::ReedSolomonRs255223 => "rs-255-223",
            Self::ConcatenatedConvRs => "concat-conv-rs",
            Self::CcsdsTurboR12 => "ccsds-turbo-r1/2",
            Self::CcsdsTurboR16 => "ccsds-turbo-r1/6",
            Self::CcsdsLdpcR12 => "ccsds-ldpc-r1/2",
            Self::CcsdsLdpcR23 => "ccsds-ldpc-r2/3",
            Self::CcsdsLdpcR45 => "ccsds-ldpc-r4/5",
            Self::Dvbs2Ldpc => "dvbs2-ldpc",
        }
    }
}

/// One modulation-and-coding point: a pure-data row of the embedded
/// table.
///
/// Fields are public as a documented exception to the private-field spec
/// idiom: `ModCod` is a const-table value type (no invariants beyond the
/// embedded literals, which the colocated tests pin bit-exactly).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModCod {
    /// Stable table identifier.
    pub id: &'static str,
    /// Modulation scheme.
    pub modulation: Modulation,
    /// Forward error-correction scheme.
    pub coding: CodingScheme,
    /// Required Eb/N0 at the reference operating point, dB.
    pub required_ebn0_db: f64,
    /// Spectral efficiency, information bits per second per Hz.
    pub spectral_efficiency_bits_hz: f64,
    /// Decoded INFORMATION bits per frame — the frame unit of the FER
    /// conversion `1 - (1 - BER)^frame_bits`, consistent across code
    /// families (8920-bit CCSDS transfer frame / turbo information
    /// block, 4096-bit AR4JA information block k, DVB-S2 BCH information
    /// block K_bch), never a CODED frame length.
    pub frame_bits: u32,
}

impl ModCod {
    /// Required C/N0 relative to the channel symbol rate, dB:
    /// `required_ebn0_db + db(spectral_efficiency_bits_hz)`.
    ///
    /// At symbol rate `Rs` the link closes when
    /// `cn0_dbhz >= required_cn0_rel_db() + db(Rs)`, so at FIXED symbol
    /// rate this is the ROBUSTNESS metric of the entry (lower = more
    /// robust; closes at less C/N0). It orders the ACM ladder
    /// (`comms/modem/config.rs`) and sizes the hysteresis hold band
    /// (`comms/modem/acm.rs`) — spectral efficiency alone does NOT imply
    /// this ordering across code families. All dB math through the
    /// `comms/link/units.rs` helpers (single home).
    pub fn required_cn0_rel_db(&self) -> f64 {
        self.required_ebn0_db + db(self.spectral_efficiency_bits_hz)
    }
}

/// Embedded MODCOD table (the single home): 10 CCSDS entries followed
/// by 9 DVB-S2 entries — the plan-mandated C4 set (CCSDS
/// conv/RS/concat/turbo/LDPC plus the DVB-S2 ladder).
///
/// CCSDS rows: source is CCSDS 130.1-G-3 ("TM Synchronization and
/// Channel Coding — Summary of Concept and Rationale"), performance
/// figures. `frame_bits` 8920 = the 1115-octet CCSDS transfer frame
/// (also the largest CCSDS turbo information block); LDPC `frame_bits`
/// 4096 = the AR4JA information-block size k, with coded values
/// representative of the published AR4JA curves.
///
/// DVB-S2 rows: source is ETSI EN 302 307-1 V1.4.1 Table 13 (ideal
/// Es/N0 at QEF, normal FECFRAME 64800) plus the conversion
/// `Eb/N0 = Es/N0 - 10*log10(spectral_efficiency)`; the
/// `required_ebn0_db` literals below are the PRECOMPUTED results of
/// that conversion and the efficiencies are the Table 13 literals.
/// `frame_bits` is the BCH information block K_bch of the code rate
/// (EN 302 307-1 Table 5a: 32208 at rate 1/2, 38688 at 3/5, 43040 at
/// 2/3, 48408 at 3/4) — the decoded INFORMATION bits per frame, the
/// same frame unit the CCSDS rows use, NEVER the coded 64800-bit
/// FECFRAME (which would skew FER against DVB-S2 rungs in a
/// cross-family ladder).
static MODCOD_TABLE: &[ModCod] = &[
    // CCSDS 130.1-G-3 uncoded coherent BPSK reference: Eb/N0 = 9.6 dB at
    // BER 1e-5; frame 8920 bits = 1115-octet CCSDS transfer frame.
    ModCod {
        id: "ccsds-uncoded-bpsk",
        modulation: Modulation::Bpsk,
        coding: CodingScheme::Uncoded,
        required_ebn0_db: 9.6,
        spectral_efficiency_bits_hz: 1.0,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 uncoded coherent QPSK: identical per-bit
    // performance to BPSK (same Eb/N0), twice the spectral efficiency;
    // frame 8920 bits = 1115-octet CCSDS transfer frame.
    ModCod {
        id: "ccsds-uncoded-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::Uncoded,
        required_ebn0_db: 9.6,
        spectral_efficiency_bits_hz: 2.0,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 convolutional rate-1/2 K=7 (soft-decision Viterbi)
    // performance figures: Eb/N0 = 4.5 dB at BER 1e-5; frame 8920 bits.
    ModCod {
        id: "ccsds-conv-1/2-bpsk",
        modulation: Modulation::Bpsk,
        coding: CodingScheme::ConvolutionalR12K7,
        required_ebn0_db: 4.5,
        spectral_efficiency_bits_hz: 0.5,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 Reed-Solomon (255,223) alone (no inner code,
    // interleave depth 5) performance figures: Eb/N0 = 5.9 dB at
    // BER 1e-5; efficiency = 2 * 223/255 = 1.7490196078431373 (QPSK
    // bits/sym times the RS rate); frame 8920 bits (five interleaved
    // 1784-bit RS information blocks = the 1115-octet transfer frame).
    ModCod {
        id: "ccsds-rs-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::ReedSolomonRs255223,
        required_ebn0_db: 5.9,
        spectral_efficiency_bits_hz: 1.7490196078431373,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 concatenated convolutional 1/2 + RS(255,223)
    // performance figures: Eb/N0 = 2.6 dB at quasi-error-free;
    // efficiency = 2 * 0.5 * 223/255 = 0.8745098039215686 (QPSK bits/sym
    // times conv rate times RS rate); frame 8920 bits.
    ModCod {
        id: "ccsds-conc-conv-rs-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::ConcatenatedConvRs,
        required_ebn0_db: 2.6,
        spectral_efficiency_bits_hz: 0.8745098039215686,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 turbo rate 1/2 (CCSDS 131.0-B family,
    // information block 8920 bits), representative of the published
    // turbo curves: Eb/N0 = 1.1 dB at BER 1e-5; efficiency = 2 * 0.5
    // (QPSK bits/sym times the turbo rate).
    ModCod {
        id: "ccsds-turbo-1/2-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::CcsdsTurboR12,
        required_ebn0_db: 1.1,
        spectral_efficiency_bits_hz: 1.0,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 turbo rate 1/6 (CCSDS 131.0-B family,
    // information block 8920 bits), representative of the published
    // turbo curves: Eb/N0 = 0.1 dB at BER 1e-5; efficiency = 2 / 6
    // (QPSK bits/sym times the turbo rate).
    ModCod {
        id: "ccsds-turbo-1/6-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::CcsdsTurboR16,
        required_ebn0_db: 0.1,
        spectral_efficiency_bits_hz: 0.3333333333333333,
        frame_bits: 8_920,
    },
    // CCSDS 130.1-G-3 AR4JA LDPC rate 1/2, representative of the
    // published AR4JA curves: Eb/N0 = 2.2 dB at quasi-error-free;
    // frame 4096 bits = AR4JA information block k.
    ModCod {
        id: "ccsds-ldpc-1/2-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::CcsdsLdpcR12,
        required_ebn0_db: 2.2,
        spectral_efficiency_bits_hz: 1.0,
        frame_bits: 4_096,
    },
    // CCSDS 130.1-G-3 AR4JA LDPC rate 2/3, representative of the
    // published AR4JA curves: Eb/N0 = 2.8 dB at quasi-error-free;
    // frame 4096 bits = AR4JA information block k.
    ModCod {
        id: "ccsds-ldpc-2/3-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::CcsdsLdpcR23,
        required_ebn0_db: 2.8,
        spectral_efficiency_bits_hz: 1.3333333333333333,
        frame_bits: 4_096,
    },
    // CCSDS 130.1-G-3 AR4JA LDPC rate 4/5, representative of the
    // published AR4JA curves: Eb/N0 = 3.6 dB at quasi-error-free;
    // frame 4096 bits = AR4JA information block k.
    ModCod {
        id: "ccsds-ldpc-4/5-qpsk",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::CcsdsLdpcR45,
        required_ebn0_db: 3.6,
        spectral_efficiency_bits_hz: 1.6,
        frame_bits: 4_096,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: QPSK 1/2, ideal Es/N0 = 1.00 dB
    // at QEF (normal FECFRAME 64800), efficiency 0.988861;
    // Eb/N0 = 1.00 - 10*log10(0.988861) ~= 1.05 dB (precomputed).
    ModCod {
        id: "dvbs2-qpsk-1/2",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 1.05,
        spectral_efficiency_bits_hz: 0.988861,
        frame_bits: 32_208,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: QPSK 3/5, ideal Es/N0 = 2.23 dB
    // at QEF (normal FECFRAME 64800), efficiency 1.188304;
    // Eb/N0 = 2.23 - 10*log10(1.188304) ~= 1.48 dB (precomputed).
    ModCod {
        id: "dvbs2-qpsk-3/5",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 1.48,
        spectral_efficiency_bits_hz: 1.188304,
        frame_bits: 38_688,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: QPSK 2/3, ideal Es/N0 = 3.10 dB
    // at QEF (normal FECFRAME 64800), efficiency 1.322253;
    // Eb/N0 = 3.10 - 10*log10(1.322253) ~= 1.89 dB (precomputed).
    ModCod {
        id: "dvbs2-qpsk-2/3",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 1.89,
        spectral_efficiency_bits_hz: 1.322253,
        frame_bits: 43_040,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: QPSK 3/4, ideal Es/N0 = 4.03 dB
    // at QEF (normal FECFRAME 64800), efficiency 1.487473;
    // Eb/N0 = 4.03 - 10*log10(1.487473) ~= 2.31 dB (precomputed).
    ModCod {
        id: "dvbs2-qpsk-3/4",
        modulation: Modulation::Qpsk,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 2.31,
        spectral_efficiency_bits_hz: 1.487473,
        frame_bits: 48_408,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: 8PSK 3/5, ideal Es/N0 = 5.50 dB
    // at QEF (normal FECFRAME 64800), efficiency 1.779991;
    // Eb/N0 = 5.50 - 10*log10(1.779991) ~= 3.00 dB (precomputed).
    ModCod {
        id: "dvbs2-8psk-3/5",
        modulation: Modulation::Psk8,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 3.00,
        spectral_efficiency_bits_hz: 1.779991,
        frame_bits: 38_688,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: 8PSK 2/3, ideal Es/N0 = 6.62 dB
    // at QEF (normal FECFRAME 64800), efficiency 1.980636;
    // Eb/N0 = 6.62 - 10*log10(1.980636) ~= 3.65 dB (precomputed).
    ModCod {
        id: "dvbs2-8psk-2/3",
        modulation: Modulation::Psk8,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 3.65,
        spectral_efficiency_bits_hz: 1.980636,
        frame_bits: 43_040,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: 8PSK 3/4, ideal Es/N0 = 7.91 dB
    // at QEF (normal FECFRAME 64800), efficiency 2.228124;
    // Eb/N0 = 7.91 - 10*log10(2.228124) ~= 4.43 dB (precomputed).
    ModCod {
        id: "dvbs2-8psk-3/4",
        modulation: Modulation::Psk8,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 4.43,
        spectral_efficiency_bits_hz: 2.228124,
        frame_bits: 48_408,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: 16APSK 2/3, ideal
    // Es/N0 = 8.97 dB at QEF (normal FECFRAME 64800), efficiency
    // 2.637201; Eb/N0 = 8.97 - 10*log10(2.637201) ~= 4.76 dB
    // (precomputed).
    ModCod {
        id: "dvbs2-16apsk-2/3",
        modulation: Modulation::Apsk16,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 4.76,
        spectral_efficiency_bits_hz: 2.637201,
        frame_bits: 43_040,
    },
    // ETSI EN 302 307-1 V1.4.1 Table 13: 16APSK 3/4, ideal
    // Es/N0 = 10.21 dB at QEF (normal FECFRAME 64800), efficiency
    // 2.966728; Eb/N0 = 10.21 - 10*log10(2.966728) ~= 5.49 dB
    // (precomputed).
    ModCod {
        id: "dvbs2-16apsk-3/4",
        modulation: Modulation::Apsk16,
        coding: CodingScheme::Dvbs2Ldpc,
        required_ebn0_db: 5.49,
        spectral_efficiency_bits_hz: 2.966728,
        frame_bits: 48_408,
    },
];

/// Registry over the embedded MODCOD table (closed set, no runtime
/// registration).
pub struct ModCodRegistry;

impl ModCodRegistry {
    /// Every embedded MODCOD entry, in table order.
    pub fn all() -> &'static [ModCod] {
        MODCOD_TABLE
    }

    /// Look up one entry by `id`; `None` when absent (linear scan over
    /// the 16 embedded entries).
    pub fn find(id: &str) -> Option<&'static ModCod> {
        MODCOD_TABLE.iter().find(|modcod| modcod.id == id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_has_exactly_19_entries_with_unique_ids() {
        let all = ModCodRegistry::all();
        assert_eq!(all.len(), 19, "embedded table must have 19 entries");
        for (i, a) in all.iter().enumerate() {
            for b in &all[i + 1..] {
                assert_ne!(a.id, b.id, "duplicate MODCOD id '{}'", a.id);
            }
        }
    }

    /// The plan-mandated C4 registry content: at least one entry per
    /// CCSDS family (conv / RS / concat / turbo / LDPC, plus the uncoded
    /// reference) and the DVB-S2 set — a missing family (e.g. turbo)
    /// fails here.
    #[test]
    fn registry_covers_every_plan_mandated_coding_family() {
        let families = [
            CodingScheme::Uncoded,
            CodingScheme::ConvolutionalR12K7,
            CodingScheme::ReedSolomonRs255223,
            CodingScheme::ConcatenatedConvRs,
            CodingScheme::CcsdsTurboR12,
            CodingScheme::CcsdsTurboR16,
            CodingScheme::CcsdsLdpcR12,
            CodingScheme::CcsdsLdpcR23,
            CodingScheme::CcsdsLdpcR45,
            CodingScheme::Dvbs2Ldpc,
        ];
        for family in families {
            assert!(
                ModCodRegistry::all()
                    .iter()
                    .any(|entry| entry.coding == family),
                "the embedded table must contain a {family:?} entry (plan C4 registry content)"
            );
        }
    }

    /// `required_cn0_rel_db` is the robustness metric: it recomputes as
    /// `required_ebn0_db + 10*log10(efficiency)` (1e-12 absolute) and it
    /// exposes the cross-family inversion that spectral efficiency alone
    /// hides — uncoded BPSK (efficiency 1.0) needs MORE C/N0 than
    /// dvbs2-qpsk-3/5 (efficiency 1.188304).
    #[test]
    fn required_cn0_rel_db_orders_robustness_across_families() {
        for entry in ModCodRegistry::all() {
            let expected =
                entry.required_ebn0_db + 10.0 * entry.spectral_efficiency_bits_hz.log10();
            assert!(
                (entry.required_cn0_rel_db() - expected).abs() <= 1e-12,
                "{}: required_cn0_rel_db {} vs recompute {expected}",
                entry.id,
                entry.required_cn0_rel_db()
            );
        }

        let uncoded = ModCodRegistry::find("ccsds-uncoded-bpsk").expect("uncoded bpsk");
        let qpsk35 = ModCodRegistry::find("dvbs2-qpsk-3/5").expect("dvbs2-qpsk-3/5");
        assert!(
            uncoded.spectral_efficiency_bits_hz < qpsk35.spectral_efficiency_bits_hz,
            "efficiency ordering (the misleading one)"
        );
        assert!(
            uncoded.required_cn0_rel_db() > qpsk35.required_cn0_rel_db() + 7.0,
            "robustness ordering: uncoded BPSK needs over 7 dB more C/N0 ({} vs {})",
            uncoded.required_cn0_rel_db(),
            qpsk35.required_cn0_rel_db()
        );
    }

    #[test]
    fn find_roundtrips_every_id_and_rejects_unknown() {
        for entry in ModCodRegistry::all() {
            let found = ModCodRegistry::find(entry.id)
                .unwrap_or_else(|| panic!("find must return '{}'", entry.id));
            assert!(
                std::ptr::eq(found, entry),
                "find('{}') must return the table entry itself",
                entry.id
            );
        }
        assert!(ModCodRegistry::find("no-such-modcod").is_none());
        assert!(ModCodRegistry::find("").is_none());
    }

    #[test]
    fn every_entry_has_finite_and_positive_fields() {
        for entry in ModCodRegistry::all() {
            assert!(
                entry.required_ebn0_db.is_finite(),
                "{}: required_ebn0_db must be finite",
                entry.id
            );
            assert!(
                entry.spectral_efficiency_bits_hz.is_finite()
                    && entry.spectral_efficiency_bits_hz > 0.0,
                "{}: spectral_efficiency_bits_hz must be finite and strictly positive",
                entry.id
            );
            assert_ne!(
                entry.frame_bits, 0,
                "{}: frame_bits must be nonzero",
                entry.id
            );
        }
    }

    /// Every DVB-S2 entry uses `Dvbs2Ldpc` coding and carries the BCH
    /// INFORMATION block K_bch of its code rate as `frame_bits`
    /// (EN 302 307-1 Table 5a) — never the coded 64800-bit FECFRAME,
    /// which would put DVB-S2 FER on a different frame unit than the
    /// CCSDS rows and bias cross-family ladders.
    #[test]
    fn all_nine_dvbs2_entries_use_dvbs2_ldpc_and_kbch_information_frame_bits() {
        let kbch_of = |id: &str| -> u32 {
            if id.ends_with("-1/2") {
                32_208
            } else if id.ends_with("-3/5") {
                38_688
            } else if id.ends_with("-2/3") {
                43_040
            } else if id.ends_with("-3/4") {
                48_408
            } else {
                panic!("unexpected dvbs2 rate suffix in '{id}'")
            }
        };
        let dvbs2: Vec<&ModCod> = ModCodRegistry::all()
            .iter()
            .filter(|entry| entry.id.starts_with("dvbs2-"))
            .collect();
        assert_eq!(
            dvbs2.len(),
            9,
            "exactly nine dvbs2-prefixed entries expected"
        );
        for entry in dvbs2 {
            assert_eq!(
                entry.coding,
                CodingScheme::Dvbs2Ldpc,
                "{}: dvbs2 entries must use Dvbs2Ldpc coding",
                entry.id
            );
            assert_eq!(
                entry.frame_bits,
                kbch_of(entry.id),
                "{}: dvbs2 frame_bits must be the rate's K_bch information block",
                entry.id
            );
            assert!(
                entry.frame_bits < 64_800,
                "{}: information bits per frame must be less than the coded FECFRAME",
                entry.id
            );
        }
    }

    #[test]
    fn embedded_literal_spot_checks_are_bit_exact() {
        let qpsk12 = ModCodRegistry::find("dvbs2-qpsk-1/2").expect("dvbs2-qpsk-1/2");
        assert_eq!(qpsk12.required_ebn0_db.to_bits(), 1.05f64.to_bits());
        assert_eq!(
            qpsk12.spectral_efficiency_bits_hz.to_bits(),
            0.988861f64.to_bits()
        );

        let conc =
            ModCodRegistry::find("ccsds-conc-conv-rs-qpsk").expect("ccsds-conc-conv-rs-qpsk");
        assert_eq!(
            conc.spectral_efficiency_bits_hz.to_bits(),
            0.8745098039215686f64.to_bits()
        );
    }
}
