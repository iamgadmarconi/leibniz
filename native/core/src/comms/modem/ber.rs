//! BER/FER math (C4, plan DOMAIN layer): the SINGLE HOME for bit-error
//! and frame-error probability curves over the embedded MODCOD table
//! (plan freeze: BER/FER math lives in `comms/modem/`).
//!
//! FROZEN contracts:
//! - [`ber_for_modcod`] interpolates the per-coding-scheme reference
//!   curve LINEARLY IN `(Eb/N0 dB, log10(BER))` between knots and
//!   extrapolates CLAMPED to the first/last knot BER outside the
//!   tabulated window (never extrapolates the slope). Evaluation at a
//!   knot abscissa returns the embedded knot BER BIT-EXACTLY (exact-knot
//!   short-circuit — required because the log-domain round trip is not
//!   bit-exact). A NaN Eb/N0 fails soft to the FIRST knot's BER (the
//!   conservative pre-waterfall worst case); the function is pure, never
//!   panics, and never returns NaN.
//! - Nine coding schemes use ABSOLUTE knot abscissas (Eb/N0 dB itself);
//!   `Dvbs2Ldpc` uses RELATIVE abscissas (delta dB from the entry's
//!   `required_ebn0_db`), anchoring one shared steep waterfall to each
//!   DVB-S2 entry's required Eb/N0.
//! - Anchoring conventions: the CCSDS curves place their published
//!   BER-1e-5 (or representative quasi-error-free) reference points at
//!   the entry's `required_ebn0_db` — the standards' operating-point
//!   definition. The DVB-S2 Table 13 thresholds are QEF FRAME-error-rate
//!   points (FER about 1e-7), so the shared waterfall's `(0.0, 2e-12)`
//!   knot makes `frame_error_rate` at the required Eb/N0 come out at the
//!   QEF FER over the embedded K_bch frame sizes — NOT BER 1e-5, which
//!   would put FER near 0.5 at margin exactly zero and halve the
//!   achieved-rate column at the frozen closure boundary.
//! - [`frame_error_rate`] evaluates `1 - (1 - ber)^frame_bits` — with
//!   `frame_bits` the MODCOD's decoded INFORMATION bits per frame
//!   (8920-bit CCSDS transfer frame / turbo block, 4096-bit AR4JA
//!   information block, or the DVB-S2 BCH information block K_bch) —
//!   in the numerically STABLE form
//!   `-expm1(frame_bits * ln_1p(-ber))` after clamping `ber` into
//!   `[0, 1]`; `ber` 0 gives exactly 0, `ber` 1 exactly 1, the result is
//!   clamped into `[0, 1]`, monotone nondecreasing in both arguments,
//!   and never NaN.
//! - All dB math goes through the named helpers in `comms/link/units.rs`
//!   (single home): the log-domain interpolation lerps `db(ber)` values
//!   and inverts with `undb` — no re-derived dB conversions here.

use crate::comms::{
    link::units::{db, undb},
    modem::modcod::{CodingScheme, ModCod},
};

/// Interpretation of a knot table's abscissa column.
#[derive(Debug, Clone, Copy)]
enum AbscissaMode {
    /// Knot abscissa is Eb/N0 in dB directly.
    Absolute,
    /// Knot abscissa is dB relative to the MODCOD's `required_ebn0_db`:
    /// one shared waterfall anchored per entry.
    Relative,
}

/// Uncoded coherent BPSK/QPSK reference: theory `0.5*erfc(sqrt(Eb/N0))`
/// (linear Eb/N0), CCSDS 130.1-G-3 uncoded reference curve.
/// First entry is the documented pre-waterfall anchor.
static UNCODED_KNOTS: &[(f64, f64)] = &[
    (-10.0, 3.27e-1),
    (0.0, 7.86e-2),
    (2.0, 3.75e-2),
    (4.0, 1.25e-2),
    (6.0, 2.39e-3),
    (8.0, 1.91e-4),
    (9.6, 1.0e-5),
    (10.5, 8.5e-7),
    (12.0, 9.0e-9),
];

/// Convolutional rate 1/2, K = 7, soft-decision Viterbi
/// (CCSDS 130.1-G-3 performance figures).
/// First entry is the documented pre-waterfall anchor.
static CONV_R12_K7_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (2.0, 2.0e-2),
    (2.5, 6.0e-3),
    (3.0, 1.8e-3),
    (3.5, 4.5e-4),
    (4.0, 9.0e-5),
    (4.5, 1.0e-5),
    (5.0, 1.4e-6),
    (5.5, 1.5e-7),
    (6.0, 1.2e-8),
];

/// Reed-Solomon (255,223) alone (hard-decision bounded-distance
/// decoding, interleave depth 5; CCSDS 130.1-G-3 performance figures):
/// the characteristic steep RS cliff around the 5.9 dB BER-1e-5 point.
/// First entry is the documented pre-waterfall anchor.
static RS_255_223_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (4.7, 1.0e-2),
    (5.1, 1.0e-3),
    (5.5, 1.0e-4),
    (5.9, 1.0e-5),
    (6.3, 1.0e-7),
    (6.7, 1.0e-9),
];

/// CCSDS turbo rate 1/2, 8920-bit information block (CCSDS 131.0-B
/// family; 130.1-G-3 representative curves): steep waterfall through the
/// 1.1 dB BER-1e-5 point flattening into the characteristic turbo error
/// floor near BER 1e-8.
/// First entry is the documented pre-waterfall anchor.
static CCSDS_TURBO_R12_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (0.2, 2.0e-2),
    (0.5, 3.0e-3),
    (0.8, 2.0e-4),
    (1.1, 1.0e-5),
    (1.5, 4.0e-7),
    (2.1, 2.0e-8),
    (3.0, 6.0e-9),
];

/// CCSDS turbo rate 1/6, 8920-bit information block (CCSDS 131.0-B
/// family; 130.1-G-3 representative curves): the most robust turbo rate,
/// waterfall through the 0.1 dB BER-1e-5 point with the same error-floor
/// flattening as rate 1/2.
/// First entry is the documented pre-waterfall anchor.
static CCSDS_TURBO_R16_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (-0.8, 2.0e-2),
    (-0.5, 3.0e-3),
    (-0.2, 2.0e-4),
    (0.1, 1.0e-5),
    (0.5, 4.0e-7),
    (1.1, 2.0e-8),
    (2.0, 6.0e-9),
];

/// Concatenated convolutional 1/2 + RS(255,223), interleave depth 5
/// (CCSDS 130.1-G-3 performance figures).
/// First entry is the documented pre-waterfall anchor.
static CONC_CONV_RS_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (1.8, 1.0e-3),
    (2.0, 2.0e-4),
    (2.2, 3.0e-5),
    (2.4, 4.0e-6),
    (2.6, 5.0e-7),
    (2.8, 5.0e-8),
    (3.0, 4.0e-9),
];

/// CCSDS AR4JA LDPC rate 1/2 (CCSDS 130.1-G-3, representative of the
/// published AR4JA curves).
/// First entry is the documented pre-waterfall anchor.
static CCSDS_LDPC_R12_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (1.0, 5.0e-3),
    (1.4, 1.0e-3),
    (1.8, 1.0e-4),
    (2.2, 8.0e-6),
    (2.6, 4.0e-7),
    (3.0, 1.5e-8),
];

/// CCSDS AR4JA LDPC rate 2/3 (CCSDS 130.1-G-3, representative of the
/// published AR4JA curves).
/// First entry is the documented pre-waterfall anchor.
static CCSDS_LDPC_R23_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (1.4, 5.0e-3),
    (1.8, 1.0e-3),
    (2.2, 1.0e-4),
    (2.6, 8.0e-6),
    (3.0, 5.0e-7),
    (3.4, 2.0e-8),
];

/// CCSDS AR4JA LDPC rate 4/5 (CCSDS 130.1-G-3, representative of the
/// published AR4JA curves).
/// First entry is the documented pre-waterfall anchor.
static CCSDS_LDPC_R45_KNOTS: &[(f64, f64)] = &[
    (-10.0, 4.5e-1),
    (2.2, 5.0e-3),
    (2.6, 1.0e-3),
    (3.0, 1.0e-4),
    (3.4, 7.0e-6),
    (3.8, 4.0e-7),
    (4.2, 1.5e-8),
];

/// DVB-S2 LDPC shared steep waterfall, RELATIVE abscissas: delta dB from
/// the entry's `required_ebn0_db` (ETSI EN 302 307-1 QEF anchoring).
///
/// The Table 13 thresholds are ideal Es/N0 at QEF — a FRAME error rate
/// near 1e-7, NOT BER 1e-5 — so the `(0.0, 2e-12)` knot sits at the
/// required Eb/N0 itself: with the embedded K_bch information frames
/// (32208..48408 bits) `frame_error_rate` at margin exactly zero comes
/// out at 6.4e-8..9.7e-8, the QEF FER. Anchoring BER 1e-5 there instead
/// would make FER about 0.5 at the frozen closure boundary and halve
/// `achieved_info_rate_bps` where the link is defined to close.
/// First entry is the documented pre-waterfall anchor.
static DVBS2_WATERFALL_KNOTS: &[(f64, f64)] = &[
    (-3.0, 4.0e-1),
    (-0.6, 2.0e-2),
    (-0.5, 2.0e-3),
    (-0.4, 1.0e-4),
    (-0.3, 5.0e-6),
    (-0.2, 1.0e-7),
    (-0.1, 5.0e-10),
    (0.0, 2.0e-12),
    (0.15, 1.0e-14),
];

/// Knot table and abscissa mode for one coding scheme.
///
/// Exhaustive match with NO wildcard arm: a new [`CodingScheme`] variant
/// fails to compile until it gets a reference curve here.
fn curve(coding: CodingScheme) -> (&'static [(f64, f64)], AbscissaMode) {
    match coding {
        CodingScheme::Uncoded => (UNCODED_KNOTS, AbscissaMode::Absolute),
        CodingScheme::ConvolutionalR12K7 => (CONV_R12_K7_KNOTS, AbscissaMode::Absolute),
        CodingScheme::ReedSolomonRs255223 => (RS_255_223_KNOTS, AbscissaMode::Absolute),
        CodingScheme::ConcatenatedConvRs => (CONC_CONV_RS_KNOTS, AbscissaMode::Absolute),
        CodingScheme::CcsdsTurboR12 => (CCSDS_TURBO_R12_KNOTS, AbscissaMode::Absolute),
        CodingScheme::CcsdsTurboR16 => (CCSDS_TURBO_R16_KNOTS, AbscissaMode::Absolute),
        CodingScheme::CcsdsLdpcR12 => (CCSDS_LDPC_R12_KNOTS, AbscissaMode::Absolute),
        CodingScheme::CcsdsLdpcR23 => (CCSDS_LDPC_R23_KNOTS, AbscissaMode::Absolute),
        CodingScheme::CcsdsLdpcR45 => (CCSDS_LDPC_R45_KNOTS, AbscissaMode::Absolute),
        CodingScheme::Dvbs2Ldpc => (DVBS2_WATERFALL_KNOTS, AbscissaMode::Relative),
    }
}

/// Bit error rate of `modcod` at the given Eb/N0 (dB): log-domain
/// interpolation of the embedded reference curve with clamped
/// extrapolation outside the tabulated window and a bit-exact short
/// circuit at the knots (frozen contract in the module header).
///
/// Pure, never panics, never returns NaN; a NaN `ebn0_db` fails soft to
/// the first (pre-waterfall, conservative worst-case) knot's BER.
pub fn ber_for_modcod(modcod: &ModCod, ebn0_db: f64) -> f64 {
    let (knots, mode) = curve(modcod.coding);
    let (first_x, first_ber) = knots[0];
    // (a) NaN fail-soft: conservative worst case, never panic.
    if ebn0_db.is_nan() {
        return first_ber;
    }
    // (b) Evaluation abscissa. In Relative mode the knots are shifted to
    // `required_ebn0_db + delta` instead of subtracting the anchor from
    // the input: a caller evaluating at `required_ebn0_db + delta`
    // computes bit-for-bit the same sum, so the exact-knot short circuit
    // below fires exactly (the subtraction `(required + delta) - required`
    // does NOT round-trip to `delta` for general f64 anchors). Adding an
    // `offset` of 0.0 in Absolute mode leaves the knot abscissas
    // bit-identical.
    let offset = match mode {
        AbscissaMode::Absolute => 0.0,
        AbscissaMode::Relative => modcod.required_ebn0_db,
    };
    let x = ebn0_db;
    // (c) Clamped extrapolation, bit-exact at and beyond the edges.
    if x <= offset + first_x {
        return first_ber;
    }
    let (last_x, last_ber) = knots[knots.len() - 1];
    if x >= offset + last_x {
        return last_ber;
    }
    let mut x0 = offset + first_x;
    let mut b0 = first_ber;
    for &(knot_x, knot_ber) in &knots[1..] {
        let x1 = offset + knot_x;
        // (d) Exact-knot short-circuit: return the stored literal
        // verbatim; the log-domain round trip `undb(db(b))` is not
        // bit-exact.
        if x == x1 {
            return knot_ber;
        }
        if x < x1 {
            // (e) Linear in (x, log10(ber)) via the units.rs helpers:
            // db(b) = 10*log10(b), so lerping db values and inverting
            // with undb IS the frozen log-domain interpolation.
            let t = (x - x0) / (x1 - x0);
            return undb((1.0 - t) * db(b0) + t * db(knot_ber));
        }
        x0 = x1;
        b0 = knot_ber;
    }
    // Unreachable for well-formed tables (x < last knot abscissa was
    // established above); fail soft rather than panic.
    let _ = b0;
    last_ber
}

/// Frame error rate of a `frame_bits`-bit frame at bit error rate `ber`:
/// `1 - (1 - ber)^frame_bits` in the stable `-expm1(n*ln_1p(-ber))`
/// form, clamped into `[0, 1]` (frozen contract in the module header).
///
/// Why not the naive power form: `1.0 - ber` rounds `ber` away entirely
/// once `ber < 2^-52` (and keeps at best ~1e-16 absolute resolution
/// above that), so `(1 - ber)^frame_bits` loses the information that a
/// tiny `ber` times a large frame count is a meaningful FER, and the
/// outer `1 - (...)` cancels catastrophically when the power is near 1.
/// `ln_1p`/`exp_m1` keep full relative precision in both regimes.
///
/// Pure, never panics, never returns NaN; a NaN `ber` fails soft to 1.0
/// (conservative certain frame loss).
pub fn frame_error_rate(ber: f64, frame_bits: u32) -> f64 {
    if ber.is_nan() {
        return 1.0;
    }
    let p = ber.clamp(0.0, 1.0);
    // Exact endpoints of the frozen contract.
    if p == 0.0 {
        return 0.0;
    }
    if p == 1.0 {
        return 1.0;
    }
    let fer = -(f64::from(frame_bits) * (-p).ln_1p()).exp_m1();
    fer.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::modem::modcod::ModCodRegistry;

    const ALL_SCHEMES: [CodingScheme; 10] = [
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

    /// Real registry entry exercising each coding scheme's curve
    /// (exhaustive match, no wildcard arm).
    fn entry_for(scheme: CodingScheme) -> &'static ModCod {
        let id = match scheme {
            CodingScheme::Uncoded => "ccsds-uncoded-bpsk",
            CodingScheme::ConvolutionalR12K7 => "ccsds-conv-1/2-bpsk",
            CodingScheme::ReedSolomonRs255223 => "ccsds-rs-qpsk",
            CodingScheme::ConcatenatedConvRs => "ccsds-conc-conv-rs-qpsk",
            CodingScheme::CcsdsTurboR12 => "ccsds-turbo-1/2-qpsk",
            CodingScheme::CcsdsTurboR16 => "ccsds-turbo-1/6-qpsk",
            CodingScheme::CcsdsLdpcR12 => "ccsds-ldpc-1/2-qpsk",
            CodingScheme::CcsdsLdpcR23 => "ccsds-ldpc-2/3-qpsk",
            CodingScheme::CcsdsLdpcR45 => "ccsds-ldpc-4/5-qpsk",
            CodingScheme::Dvbs2Ldpc => "dvbs2-qpsk-1/2",
        };
        let entry = ModCodRegistry::find(id).unwrap_or_else(|| panic!("registry entry '{id}'"));
        assert_eq!(
            entry.coding, scheme,
            "test fixture '{id}' must use the scheme under test"
        );
        entry
    }

    /// Eb/N0 input that lands on knot abscissa `knot_x` for `entry`.
    fn ebn0_at(entry: &ModCod, mode: AbscissaMode, knot_x: f64) -> f64 {
        match mode {
            AbscissaMode::Absolute => knot_x,
            AbscissaMode::Relative => entry.required_ebn0_db + knot_x,
        }
    }

    /// MILESTONE KEY TEST: for every coding scheme and every knot,
    /// evaluation at the knot abscissa (required + delta for Dvbs2Ldpc,
    /// via a real registry entry) returns the embedded literal with
    /// to_bits equality (tolerance 0).
    #[test]
    fn every_knot_evaluates_to_its_embedded_literal_bit_exactly() {
        for scheme in ALL_SCHEMES {
            let entry = entry_for(scheme);
            let (knots, mode) = curve(scheme);
            for &(knot_x, knot_ber) in knots {
                let got = ber_for_modcod(entry, ebn0_at(entry, mode, knot_x));
                assert_eq!(
                    got.to_bits(),
                    knot_ber.to_bits(),
                    "{scheme:?} knot at {knot_x} dB: got {got:e}, want {knot_ber:e} bit-exactly"
                );
            }
        }
    }

    /// MILESTONE KEY TEST: between every adjacent knot pair the midpoint
    /// evaluation is strictly between the two knot BERs and matches an
    /// independent log-linear recompute within 1e-12 relative.
    #[test]
    fn midpoints_are_strictly_bracketed_and_log_linear() {
        for scheme in ALL_SCHEMES {
            let entry = entry_for(scheme);
            let (knots, mode) = curve(scheme);
            for pair in knots.windows(2) {
                let (x0, b0) = pair[0];
                let (x1, b1) = pair[1];
                let mid = 0.5 * (x0 + x1);
                let got = ber_for_modcod(entry, ebn0_at(entry, mode, mid));
                assert!(
                    got < b0 && got > b1,
                    "{scheme:?} midpoint of [{x0}, {x1}]: {got:e} not strictly inside ({b1:e}, {b0:e})"
                );
                let t = (mid - x0) / (x1 - x0);
                let expected = 10f64.powf((1.0 - t) * b0.log10() + t * b1.log10());
                let rel = ((got - expected) / expected).abs();
                assert!(
                    rel <= 1e-12,
                    "{scheme:?} midpoint of [{x0}, {x1}]: got {got:e}, recompute {expected:e}, rel {rel:e}"
                );
            }
        }
    }

    /// Clamped extrapolation is bit-exact at 20 dB beyond either edge,
    /// and NaN Eb/N0 fails soft to the first knot's BER.
    #[test]
    fn extrapolation_clamps_bit_exactly_and_nan_fails_soft() {
        for scheme in ALL_SCHEMES {
            let entry = entry_for(scheme);
            let (knots, mode) = curve(scheme);
            let (first_x, first_ber) = knots[0];
            let (last_x, last_ber) = knots[knots.len() - 1];

            let below = ber_for_modcod(entry, ebn0_at(entry, mode, first_x) - 20.0);
            assert_eq!(
                below.to_bits(),
                first_ber.to_bits(),
                "{scheme:?}: 20 dB below the first knot must clamp to the first knot BER"
            );

            let above = ber_for_modcod(entry, ebn0_at(entry, mode, last_x) + 20.0);
            assert_eq!(
                above.to_bits(),
                last_ber.to_bits(),
                "{scheme:?}: 20 dB above the last knot must clamp to the last knot BER"
            );

            let nan = ber_for_modcod(entry, f64::NAN);
            assert_eq!(
                nan.to_bits(),
                first_ber.to_bits(),
                "{scheme:?}: NaN Eb/N0 must fail soft to the first knot BER"
            );
        }
    }

    /// Table integrity: strictly increasing abscissas, strictly
    /// decreasing BERs, all finite, BER in (0, 0.5].
    #[test]
    fn knot_tables_are_strictly_monotone_finite_and_bounded() {
        for scheme in ALL_SCHEMES {
            let (knots, _) = curve(scheme);
            assert!(knots.len() >= 2, "{scheme:?}: at least two knots required");
            for &(x, b) in knots {
                assert!(x.is_finite(), "{scheme:?}: abscissa {x} must be finite");
                assert!(
                    b.is_finite() && b > 0.0 && b <= 0.5,
                    "{scheme:?}: BER {b:e} must be finite and in (0, 0.5]"
                );
            }
            for pair in knots.windows(2) {
                assert!(
                    pair[1].0 > pair[0].0,
                    "{scheme:?}: abscissas must be strictly increasing at {}",
                    pair[1].0
                );
                assert!(
                    pair[1].1 < pair[0].1,
                    "{scheme:?}: BER must be strictly decreasing at {}",
                    pair[1].0
                );
            }
        }
    }

    /// QEF consistency: every registry entry operates at BER <= 1.05e-5
    /// at its own required Eb/N0.
    #[test]
    fn every_registry_entry_is_qef_at_its_required_ebn0() {
        for entry in ModCodRegistry::all() {
            let ber = ber_for_modcod(entry, entry.required_ebn0_db);
            assert!(
                ber <= 1.05e-5,
                "{}: BER {ber:e} at required Eb/N0 {} dB exceeds 1.05e-5",
                entry.id,
                entry.required_ebn0_db
            );
            assert!(ber > 0.0, "{}: BER must stay positive", entry.id);
        }
    }

    /// DVB-S2 QEF FER anchoring (the consistency the throughput model
    /// consumes): every DVB-S2 entry's FRAME error rate at its required
    /// Eb/N0 — margin exactly zero, the frozen closure boundary — is the
    /// ETSI QEF FER of about 1e-7 (asserted within [1e-8, 1.5e-7]), so
    /// `achieved_info_rate_bps = rate * (1 - FER)` is within 2e-7
    /// relative of the full rate there. The old BER-1e-5 anchoring gave
    /// FER about 0.5 at margin zero, halving the achieved rate at the
    /// closure boundary.
    #[test]
    fn dvbs2_fer_at_required_ebn0_is_qef() {
        for entry in ModCodRegistry::all()
            .iter()
            .filter(|entry| entry.coding == CodingScheme::Dvbs2Ldpc)
        {
            let fer = frame_error_rate(
                ber_for_modcod(entry, entry.required_ebn0_db),
                entry.frame_bits,
            );
            assert!(
                (1.0e-8..=1.5e-7).contains(&fer),
                "{}: FER {fer:e} at required Eb/N0 must be the QEF frame error rate (~1e-7)",
                entry.id
            );
        }
    }

    /// The stable FER form agrees with the naive power form where the
    /// naive form is still well conditioned.
    #[test]
    fn fer_stable_form_matches_naive_power_form() {
        let ber = 1e-3;
        let frame_bits = 8_920u32;
        let stable = frame_error_rate(ber, frame_bits);
        #[expect(
            clippy::cast_possible_wrap,
            reason = "8920 fits in i32; test-only naive-form oracle"
        )]
        let naive = 1.0 - (1.0 - ber).powi(frame_bits as i32);
        let rel = ((stable - naive) / naive).abs();
        assert!(
            rel <= 1e-12,
            "stable {stable:e} vs naive {naive:e}: rel {rel:e} exceeds 1e-12"
        );
    }

    /// Small-BER linearization: FER ~= frame_bits * ber for tiny ber.
    /// The first neglected binomial term is C(n,2)*ber^2 ~= (n*ber)^2/2,
    /// a RELATIVE deviation of (n-1)*ber/2 ~= 3.24e-5 at these
    /// parameters, so the linear model is asserted to that bound (with
    /// margin) and the two-term expansion to 1e-6 relative.
    #[test]
    fn fer_linearizes_for_tiny_ber() {
        let ber = 1e-9;
        let frame_bits = 64_800u32;
        let fer = frame_error_rate(ber, frame_bits);
        let n = f64::from(frame_bits);
        let linear = n * ber;
        let rel_linear = ((fer - linear) / linear).abs();
        assert!(
            rel_linear <= 3.5e-5,
            "fer {fer:e} vs n*ber {linear:e}: rel {rel_linear:e} exceeds the second-order bound"
        );
        assert!(fer < linear, "the quadratic term must pull FER below n*ber");
        let two_term = linear * (1.0 - (n - 1.0) * ber / 2.0);
        let rel_two_term = ((fer - two_term) / two_term).abs();
        assert!(
            rel_two_term <= 1e-6,
            "fer {fer:e} vs two-term {two_term:e}: rel {rel_two_term:e} exceeds 1e-6"
        );
    }

    /// Exact endpoints: fer(0, n) == 0 and fer(1, n) == 1 bit-exactly.
    #[test]
    fn fer_endpoints_are_exact() {
        for frame_bits in [1u32, 4_096, 8_920, 64_800] {
            assert_eq!(
                frame_error_rate(0.0, frame_bits).to_bits(),
                0.0f64.to_bits(),
                "fer(0.0, {frame_bits}) must be exactly 0.0"
            );
            assert_eq!(
                frame_error_rate(1.0, frame_bits).to_bits(),
                1.0f64.to_bits(),
                "fer(1.0, {frame_bits}) must be exactly 1.0"
            );
        }
    }

    /// FER is monotone nondecreasing in ber and in frame_bits.
    #[test]
    fn fer_is_monotone_in_ber_and_frame_bits() {
        let bers = [
            0.0, 1e-12, 1e-9, 1e-7, 1e-5, 1e-4, 1e-3, 1e-2, 0.1, 0.25, 0.5, 0.9, 1.0,
        ];
        let mut prev = -1.0;
        for &ber in &bers {
            let fer = frame_error_rate(ber, 8_920);
            assert!(fer >= prev, "fer must be nondecreasing in ber at {ber:e}");
            prev = fer;
        }

        let frames = [1u32, 2, 16, 256, 4_096, 8_920, 64_800, 1_000_000];
        let mut prev = -1.0;
        for &frame_bits in &frames {
            let fer = frame_error_rate(1e-6, frame_bits);
            assert!(
                fer >= prev,
                "fer must be nondecreasing in frame_bits at {frame_bits}"
            );
            prev = fer;
        }
    }

    /// Out-of-range BER inputs clamp without panicking and the result
    /// stays inside [0, 1] and is never NaN.
    #[test]
    fn fer_clamps_out_of_range_inputs() {
        let cases = [
            (-0.25, 8_920u32),
            (-f64::INFINITY, 64_800),
            (1.5, 8_920),
            (f64::INFINITY, 4_096),
            (f64::NAN, 8_920),
            (f64::NAN, 0),
        ];
        for (ber, frame_bits) in cases {
            let fer = frame_error_rate(ber, frame_bits);
            assert!(
                (0.0..=1.0).contains(&fer),
                "fer({ber}, {frame_bits}) = {fer} must stay in [0, 1]"
            );
        }
        assert_eq!(frame_error_rate(-0.25, 8_920).to_bits(), 0.0f64.to_bits());
        assert_eq!(frame_error_rate(1.5, 8_920).to_bits(), 1.0f64.to_bits());
    }
}
