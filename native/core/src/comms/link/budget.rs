//! Static link-budget chain (C1): EIRP -> path losses -> G/T -> C/N0 ->
//! Eb/N0 -> margin, computed in a FROZEN order.
//!
//! Frozen conventions: all dB arithmetic via the single-home helpers in
//! `comms/link/units.rs`; range stays in km with the ONE named km-to-m
//! conversion inside [`fspl_db`]; `margin_db = achieved - required`;
//! [`LinkSample`] is the designed injection seam — C1 evaluates with
//! zero off-boresight angles at both ends (IdealPointing), C3 supplies
//! the atmospheric term per sample from the `environment/rf` models
//! (the `FreeSpaceOnly` value is exactly 0.0; `ItuAnalytic` supplies
//! elevation and frequency dependent loss), and C9 injects
//! attitude-driven off-boresight angles through the same struct.

use core::f64::consts::PI;

use crate::{
    comms::link::{
        pattern::GainPattern,
        polarization::polarization_mismatch_db,
        units::{BOLTZMANN_DBW_PER_K_HZ, SPEED_OF_LIGHT_M_S, db, km_to_m},
    },
    mission::{
        attitude::{validate_finite_non_negative, validate_finite_positive},
        comms::{AntennaSpec, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Free-space path loss, dB: `20*log10(4*pi*d*f/c)`.
///
/// The ONLY place range km becomes meters (via `units::km_to_m`).
/// Fail-safe: non-finite or non-positive `range_km` / `frequency_hz`
/// returns `f64::INFINITY` (infinite path loss — the link can never
/// close), matching the `GainPattern::gain_dbi` fail-safe style. Never
/// panics.
pub fn fspl_db(range_km: f64, frequency_hz: f64) -> f64 {
    if !range_km.is_finite() || range_km <= 0.0 || !frequency_hz.is_finite() || frequency_hz <= 0.0
    {
        return f64::INFINITY;
    }
    2.0 * db(4.0 * PI * km_to_m(range_km) * frequency_hz / SPEED_OF_LIGHT_M_S)
}

/// Link direction (FROZEN): uplink = ground to space, downlink = space to
/// ground, crosslink = space to space. The C5-promised `Crosslink`
/// variant is now delivered (closed enum: every match site carries an
/// explicit arm, never a wildcard, matching the registry idiom).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkDirection {
    /// Ground to space.
    Uplink,
    /// Space to ground.
    Downlink,
    /// Space to space.
    Crosslink,
}

impl LinkDirection {
    /// Stable lowercase name for transport/output surfaces.
    pub fn as_str(self) -> &'static str {
        match self {
            LinkDirection::Uplink => "uplink",
            LinkDirection::Downlink => "downlink",
            LinkDirection::Crosslink => "crosslink",
        }
    }
}

/// Per-instant link geometry/environment inputs: the designed seam where
/// C3 injects atmospheric loss and C9 injects attitude-driven
/// off-boresight angles.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkSample {
    /// Slant range, km.
    pub range_km: f64,
    /// Transmit-antenna off-boresight angle toward the receive end, rad.
    pub tx_off_boresight_rad: f64,
    /// Receive-antenna off-boresight angle toward the transmit end, rad.
    pub rx_off_boresight_rad: f64,
    /// Atmospheric loss, dB — supplied per sample by the `environment/rf`
    /// models (C3): the `FreeSpaceOnly` value is exactly 0.0; `ItuAnalytic`
    /// supplies elevation and frequency dependent loss.
    pub atmospheric_db: f64,
}

impl LinkSample {
    /// The documented IdealPointing assumption: each antenna boresight is
    /// aimed exactly at the other end (both off-boresight angles 0.0) and
    /// the atmospheric term is 0.0 — exactly what the `FreeSpaceOnly`
    /// model returns for every input, so evaluating this sample reproduces
    /// the C1 free-space chain bit-identically.
    pub fn ideal_free_space(range_km: f64) -> Self {
        Self {
            range_km,
            tx_off_boresight_rad: 0.0,
            rx_off_boresight_rad: 0.0,
            atmospheric_db: 0.0,
        }
    }
}

/// Every term of the evaluated chain as a named field (the frozen test
/// surface): echoed inputs plus each dB step in chain order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkBudgetBreakdown {
    /// Carrier frequency, Hz (echoed input).
    pub frequency_hz: f64,
    /// Information bit rate, bit/s (echoed input).
    pub bit_rate_bps: f64,
    /// Slant range, km (echoed input).
    pub range_km: f64,
    /// Transmit off-boresight angle, rad (echoed input).
    pub tx_off_boresight_rad: f64,
    /// Receive off-boresight angle, rad (echoed input).
    pub rx_off_boresight_rad: f64,
    /// Transmit power, dBW.
    pub tx_power_dbw: f64,
    /// Transmit line loss, dB.
    pub tx_line_loss_db: f64,
    /// Transmit antenna gain at the sample angle, dBi.
    pub tx_gain_dbi: f64,
    /// Effective isotropic radiated power, dBW.
    pub eirp_dbw: f64,
    /// Free-space path loss, dB.
    pub fspl_db: f64,
    /// Atmospheric loss, dB.
    pub atmospheric_db: f64,
    /// Polarization mismatch loss, dB.
    pub polarization_db: f64,
    /// Receive antenna gain at the sample angle, dBi.
    pub rx_gain_dbi: f64,
    /// Receive line loss, dB.
    pub rx_line_loss_db: f64,
    /// Receive figure of merit G/T, dB/K.
    pub g_over_t_db_k: f64,
    /// Carrier-to-noise-density ratio, dB-Hz.
    pub cn0_dbhz: f64,
    /// Achieved Eb/N0, dB.
    pub ebn0_db: f64,
    /// Required Eb/N0, dB (echoed input).
    pub required_ebn0_db: f64,
    /// `margin_db = achieved - required` (FROZEN sign).
    pub margin_db: f64,
}

/// A validated, direction-agnostic static link budget: one transmit chain,
/// one receive chain, one rate/requirement pair.
#[derive(Debug, Clone, PartialEq)]
pub struct LinkBudget {
    frequency_hz: f64,
    tx_power_w: f64,
    tx_line_loss_db: f64,
    tx_pattern: GainPattern,
    tx_polarization: Polarization,
    rx_pattern: GainPattern,
    rx_polarization: Polarization,
    rx_noise: ReceiverNoise,
    rx_line_loss_db: f64,
    bit_rate_bps: f64,
    required_ebn0_db: f64,
}

impl LinkBudget {
    /// Build a validated link budget from raw chain parameters.
    #[expect(
        clippy::too_many_arguments,
        reason = "the frozen C1 chain is defined by exactly these eleven parameters"
    )]
    pub fn new(
        frequency_hz: f64,
        tx_power_w: f64,
        tx_line_loss_db: f64,
        tx_pattern: GainPattern,
        tx_polarization: Polarization,
        rx_pattern: GainPattern,
        rx_polarization: Polarization,
        rx_noise: ReceiverNoise,
        rx_line_loss_db: f64,
        bit_rate_bps: f64,
        required_ebn0_db: f64,
    ) -> LeibnizResult<Self> {
        let budget = Self {
            frequency_hz,
            tx_power_w,
            tx_line_loss_db,
            tx_pattern,
            tx_polarization,
            rx_pattern,
            rx_polarization,
            rx_noise,
            rx_line_loss_db,
            bit_rate_bps,
            required_ebn0_db,
        };
        budget.validate()?;
        Ok(budget)
    }

    /// Build a budget from resolved link ends (the caller resolves the
    /// antenna name references; this does not re-check them).
    pub fn from_ends(
        transmitter: &TransmitterSpec,
        tx_antenna: &AntennaSpec,
        receiver: &ReceiverSpec,
        rx_antenna: &AntennaSpec,
        bit_rate_bps: f64,
        required_ebn0_db: f64,
    ) -> LeibnizResult<Self> {
        Self::new(
            transmitter.frequency_hz(),
            transmitter.rf_power_w(),
            transmitter.line_loss_db(),
            tx_antenna.pattern().clone(),
            tx_antenna.polarization(),
            rx_antenna.pattern().clone(),
            rx_antenna.polarization(),
            receiver.noise(),
            receiver.line_loss_db(),
            bit_rate_bps,
            required_ebn0_db,
        )
    }

    /// Validate the chain parameters (called by [`LinkBudget::new`]).
    fn validate(&self) -> LeibnizResult<()> {
        validate_finite_positive(self.frequency_hz, "link budget frequency_hz")?;
        validate_finite_positive(self.tx_power_w, "link budget tx_power_w")?;
        validate_finite_positive(self.bit_rate_bps, "link budget bit_rate_bps")?;
        validate_finite_non_negative(self.tx_line_loss_db, "link budget tx_line_loss_db")?;
        validate_finite_non_negative(self.rx_line_loss_db, "link budget rx_line_loss_db")?;
        if !self.required_ebn0_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "link budget required_ebn0_db must be finite, got {}",
                self.required_ebn0_db
            )));
        }
        self.tx_pattern.validate()?;
        self.rx_pattern.validate()?;
        self.rx_noise.validate()?;
        Ok(())
    }

    /// Evaluate the frozen chain at one sample instant (Template Method:
    /// the step order below is FROZEN; C3/C9 evolve by supplying
    /// different [`LinkSample`] inputs, not by reordering).
    ///
    /// Pure, never panics, performs no validation; degenerate inputs flow
    /// through IEEE arithmetic with the single explicit fail-safe inside
    /// [`fspl_db`] (a non-finite/non-positive range gives `fspl_db`
    /// +infinity, hence C/N0, Eb/N0, and margin -infinity: the link
    /// cannot close).
    pub fn evaluate(&self, sample: &LinkSample) -> LinkBudgetBreakdown {
        // Steps 1-3: transmit chain to EIRP.
        let tx_power_dbw = db(self.tx_power_w);
        let tx_gain_dbi = self
            .tx_pattern
            .gain_dbi(sample.tx_off_boresight_rad, self.frequency_hz);
        let eirp_dbw = self.eirp_dbw(tx_power_dbw, tx_gain_dbi);
        // Steps 4-6: path terms (atmospheric term supplied by the sample:
        // the FreeSpaceOnly value is exactly 0.0; ItuAnalytic supplies
        // elevation and frequency dependent loss).
        let fspl_db = fspl_db(sample.range_km, self.frequency_hz);
        let atmospheric_db = sample.atmospheric_db;
        let polarization_db = polarization_mismatch_db(self.tx_polarization, self.rx_polarization);
        // Steps 7-8: receive chain to G/T. rx_gain_dbi is ALWAYS computed
        // for the breakdown; in composite-G/T mode only its off-boresight
        // DELTA relative to boresight enters the chain (see
        // `g_over_t_db_k`).
        let rx_gain_dbi = self
            .rx_pattern
            .gain_dbi(sample.rx_off_boresight_rad, self.frequency_hz);
        let g_over_t_db_k = self.g_over_t_db_k(rx_gain_dbi);
        // Steps 9-11: noise-referred ratios and margin. Subtracting the
        // (negative, about -228.6) Boltzmann constant adds in dB — see
        // the `units.rs` doc.
        let cn0_dbhz = eirp_dbw - fspl_db - atmospheric_db - polarization_db + g_over_t_db_k
            - BOLTZMANN_DBW_PER_K_HZ;
        let ebn0_db = cn0_dbhz - db(self.bit_rate_bps);
        // FROZEN sign: margin = achieved - required.
        let margin_db = ebn0_db - self.required_ebn0_db;
        LinkBudgetBreakdown {
            frequency_hz: self.frequency_hz,
            bit_rate_bps: self.bit_rate_bps,
            range_km: sample.range_km,
            tx_off_boresight_rad: sample.tx_off_boresight_rad,
            rx_off_boresight_rad: sample.rx_off_boresight_rad,
            tx_power_dbw,
            tx_line_loss_db: self.tx_line_loss_db,
            tx_gain_dbi,
            eirp_dbw,
            fspl_db,
            atmospheric_db,
            polarization_db,
            rx_gain_dbi,
            rx_line_loss_db: self.rx_line_loss_db,
            g_over_t_db_k,
            cn0_dbhz,
            ebn0_db,
            required_ebn0_db: self.required_ebn0_db,
            margin_db,
        }
    }

    /// Step 3 of the frozen chain: EIRP = tx power - tx line loss +
    /// tx gain.
    fn eirp_dbw(&self, tx_power_dbw: f64, tx_gain_dbi: f64) -> f64 {
        tx_power_dbw - self.tx_line_loss_db + tx_gain_dbi
    }

    /// Step 8 of the frozen chain: receive figure of merit G/T, dB/K.
    ///
    /// [`ReceiverNoise::GOverT`] is a composite BORESIGHT figure that
    /// already includes the boresight antenna gain and receive line
    /// losses, so `rx_line_loss_db` is NOT re-applied (the breakdown
    /// echoes it as informational only). The geometry-dependent
    /// off-boresight DELTA (pattern gain at the sample angle minus the
    /// boresight gain) cannot be part of the static figure and IS applied
    /// per sample, so the C9 pointing seam lowers the margin by exactly
    /// the pattern rolloff in both noise modes. At zero off-boresight the
    /// delta is exactly 0.0 and the composite figure passes through
    /// unchanged.
    /// [`ReceiverNoise::SystemNoiseTemperature`] composes
    /// `G/T = rx_gain_dbi - rx_line_loss_db - 10*log10(temp_k)`.
    fn g_over_t_db_k(&self, rx_gain_dbi: f64) -> f64 {
        match self.rx_noise {
            ReceiverNoise::GOverT { g_over_t_db_k } => {
                let rx_boresight_gain_dbi = self.rx_pattern.gain_dbi(0.0, self.frequency_hz);
                g_over_t_db_k + (rx_gain_dbi - rx_boresight_gain_dbi)
            }
            ReceiverNoise::SystemNoiseTemperature { temp_k } => {
                rx_gain_dbi - self.rx_line_loss_db - db(temp_k)
            }
        }
    }

    /// Carrier frequency, Hz.
    pub fn frequency_hz(&self) -> f64 {
        self.frequency_hz
    }

    /// Information bit rate, bit/s.
    pub fn bit_rate_bps(&self) -> f64 {
        self.bit_rate_bps
    }

    /// Required Eb/N0, dB.
    pub fn required_ebn0_db(&self) -> f64 {
        self.required_ebn0_db
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::link::units::{BOLTZMANN_J_PER_K, undb};

    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad,
        }
    }

    /// The non-round chain of the milestone key chain test:
    /// temperature-path receiver, RHCP tx into a linear rx (3.0 dB
    /// polarization mismatch).
    fn temp_budget_with_required(required_ebn0_db: f64) -> LinkBudget {
        LinkBudget::new(
            8.425e9,
            17.3,
            1.7,
            gaussian(27.0, 0.05),
            Polarization::Rhcp,
            gaussian(52.3, 0.01),
            Polarization::Linear,
            ReceiverNoise::SystemNoiseTemperature { temp_k: 214.0 },
            0.35,
            3.7e6,
            required_ebn0_db,
        )
        .expect("budget should build")
    }

    fn temp_budget() -> LinkBudget {
        temp_budget_with_required(4.4)
    }

    fn chain_sample() -> LinkSample {
        LinkSample {
            range_km: 2312.7,
            tx_off_boresight_rad: 0.01,
            rx_off_boresight_rad: 0.002,
            atmospheric_db: 1.234,
        }
    }

    /// MILESTONE KEY TEST: FSPL matches an independently recomputed
    /// closed form built from raw f64 ops (not the units.rs helpers).
    #[test]
    fn fspl_closed_form_matches_formula() {
        let cases = [
            (1.0, 1.0e9),
            (1000.0, 8.4e9),
            (2000.0, 8.425e9),
            (36000.0, 2.2e9),
        ];
        for (range_km, frequency_hz) in cases {
            let expected =
                20.0 * (4.0 * PI * range_km * 1.0e3 * frequency_hz / 299_792_458.0).log10();
            let got = fspl_db(range_km, frequency_hz);
            assert!(
                (got - expected).abs() <= 1e-9,
                "range {range_km} km, f {frequency_hz} Hz: got {got}, expected {expected}"
            );
        }
        // Documented hand value via the identity form
        //   FSPL = 92.44778322 + 20*log10(d_km) + 20*log10(f_GHz)
        // where 92.44778322 = 20*log10(4*pi*1e3*1e9/c). For d = 1000 km,
        // f = 8.4 GHz: 92.44778322 + 60.0 + 18.48558632 = 170.93336954,
        // i.e. 170.93 dB to the hand precision.
        assert!((fspl_db(1000.0, 8.4e9) - 170.93).abs() <= 0.01);
    }

    #[test]
    fn fspl_fail_safe_on_degenerate_inputs() {
        for range_km in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(fspl_db(range_km, 8.4e9), f64::INFINITY, "range {range_km}");
        }
        for frequency_hz in [0.0, -8.4e9, f64::NAN] {
            assert_eq!(
                fspl_db(1000.0, frequency_hz),
                f64::INFINITY,
                "frequency {frequency_hz}"
            );
        }
        // A degenerate sample flows through evaluate without panicking and
        // can never close the link.
        let budget = temp_budget();
        for bad_range_km in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            let breakdown = budget.evaluate(&LinkSample::ideal_free_space(bad_range_km));
            assert_eq!(breakdown.fspl_db, f64::INFINITY, "range {bad_range_km}");
            assert_eq!(
                breakdown.margin_db,
                f64::NEG_INFINITY,
                "range {bad_range_km}"
            );
        }
    }

    /// MILESTONE KEY TEST: the dB sum equals the linear product — the
    /// carrier-to-noise ratio recomputed entirely in the linear domain
    /// matches `undb` of the chain's dB sums to 1e-12 relative.
    #[test]
    fn chain_sum_equals_linear_product() {
        let breakdown = temp_budget().evaluate(&chain_sample());
        let c_lin = 17.3
            * undb(-1.7)
            * undb(breakdown.tx_gain_dbi)
            * undb(-breakdown.fspl_db)
            * undb(-1.234)
            * undb(-breakdown.polarization_db)
            * undb(breakdown.g_over_t_db_k)
            / BOLTZMANN_J_PER_K;
        // RHCP tx into linear rx: exactly the frozen 3.0 dB mismatch.
        assert_eq!(breakdown.polarization_db, 3.0);

        let cn0_lin = undb(breakdown.cn0_dbhz);
        let rel_cn0 = ((cn0_lin - c_lin) / c_lin).abs();
        assert!(rel_cn0 <= 1e-12, "C/N0 relative error {rel_cn0}");

        let ebn0_lin = undb(breakdown.ebn0_db);
        let expected_ebn0_lin = c_lin / 3.7e6;
        let rel_ebn0 = ((ebn0_lin - expected_ebn0_lin) / expected_ebn0_lin).abs();
        assert!(rel_ebn0 <= 1e-12, "Eb/N0 relative error {rel_ebn0}");
    }

    #[test]
    fn g_over_t_paths_equivalent() {
        let sample = chain_sample();
        let temp_breakdown = temp_budget().evaluate(&sample);
        // Recompute the composite figure in-test from the temperature
        // path's BORESIGHT inputs: G/T = boresight rx gain - rx line loss
        // - 10*log10(T). (The composite figure is boresight-referenced;
        // the per-sample off-boresight delta is applied by the chain.)
        let rx_boresight_gain_dbi = gaussian(52.3, 0.01).gain_dbi(0.0, 8.425e9);
        let g_over_t_db_k = rx_boresight_gain_dbi - 0.35 - db(214.0);
        let g_over_t_budget = |rx_line_loss_db: f64| {
            LinkBudget::new(
                8.425e9,
                17.3,
                1.7,
                gaussian(27.0, 0.05),
                Polarization::Rhcp,
                gaussian(52.3, 0.01),
                Polarization::Linear,
                ReceiverNoise::GOverT { g_over_t_db_k },
                rx_line_loss_db,
                3.7e6,
                4.4,
            )
            .expect("budget should build")
        };

        let g_breakdown = g_over_t_budget(0.35).evaluate(&sample);
        assert!((g_breakdown.cn0_dbhz - temp_breakdown.cn0_dbhz).abs() <= 1e-12);

        // In GOverT mode the composite figure already includes the line
        // losses: changing rx_line_loss_db does NOT change C/N0 (it is
        // echoed in the breakdown as informational only).
        let different_line_loss = g_over_t_budget(7.5).evaluate(&sample);
        assert_eq!(different_line_loss.cn0_dbhz, g_breakdown.cn0_dbhz);
        assert_eq!(different_line_loss.g_over_t_db_k, g_breakdown.g_over_t_db_k);
        assert_eq!(different_line_loss.rx_line_loss_db, 7.5);
    }

    /// The composite G/T figure is boresight-referenced: a nonzero rx
    /// off-boresight angle must still lower G/T (and the margin) by
    /// exactly the pattern rolloff — 3.0 dB at half the rx HPBW (frozen
    /// Gaussian oracle) — while zero off-boresight passes the figure
    /// through bit-exactly.
    #[test]
    fn rx_pointing_loss_applies_in_g_over_t_mode() {
        let budget = LinkBudget::new(
            8.425e9,
            17.3,
            1.7,
            gaussian(27.0, 0.05),
            Polarization::Rhcp,
            gaussian(52.3, 0.01),
            Polarization::Linear,
            ReceiverNoise::GOverT {
                g_over_t_db_k: 30.0,
            },
            0.35,
            3.7e6,
            4.4,
        )
        .expect("budget should build");
        let aligned = LinkSample {
            range_km: 1500.0,
            tx_off_boresight_rad: 0.0,
            rx_off_boresight_rad: 0.0,
            atmospheric_db: 0.0,
        };
        let off_boresight = LinkSample {
            // Half the 0.01 rad rx half-power beamwidth.
            rx_off_boresight_rad: 0.005,
            ..aligned
        };
        let a = budget.evaluate(&aligned);
        let b = budget.evaluate(&off_boresight);
        // Boresight: the composite figure passes through bit-exactly.
        assert_eq!(a.g_over_t_db_k.to_bits(), 30.0_f64.to_bits());
        // Off-boresight: G/T and margin drop by exactly the pattern value.
        assert_eq!(a.g_over_t_db_k - b.g_over_t_db_k, 3.0);
        assert_eq!(a.rx_gain_dbi - b.rx_gain_dbi, 3.0);
        assert!((a.margin_db - b.margin_db - 3.0).abs() <= 1e-12);
    }

    #[test]
    fn margin_sign_frozen() {
        let budget = temp_budget();
        // Positive margin at short range, negative at very long range.
        let positive = budget.evaluate(&LinkSample::ideal_free_space(500.0));
        let negative = budget.evaluate(&LinkSample::ideal_free_space(5.0e6));
        assert!(positive.margin_db > 0.0);
        assert!(negative.margin_db < 0.0);
        for breakdown in [&positive, &negative] {
            // FROZEN sign, bit-exact: margin = achieved - required.
            assert_eq!(
                breakdown.margin_db.to_bits(),
                (breakdown.ebn0_db - breakdown.required_ebn0_db).to_bits()
            );
        }
        // Raising the requirement by 2.5 dB lowers the margin by exactly
        // 2.5 dB.
        let stricter =
            temp_budget_with_required(4.4 + 2.5).evaluate(&LinkSample::ideal_free_space(500.0));
        assert!((positive.margin_db - stricter.margin_db - 2.5).abs() <= 1e-12);
    }

    /// Two samples differing only in the tx off-boresight angle prove the
    /// C9 injection seam: at hpbw/2 the Gaussian tx gain drops by EXACTLY
    /// 3.0 dB (frozen C0 Gaussian oracle) and the margin follows.
    #[test]
    fn pointing_seam_uses_explicit_angles() {
        let budget = temp_budget();
        let aligned = LinkSample {
            range_km: 1500.0,
            tx_off_boresight_rad: 0.0,
            rx_off_boresight_rad: 0.0,
            atmospheric_db: 0.0,
        };
        let off_boresight = LinkSample {
            // Half the 0.05 rad tx half-power beamwidth.
            tx_off_boresight_rad: 0.025,
            ..aligned
        };
        let a = budget.evaluate(&aligned);
        let b = budget.evaluate(&off_boresight);
        assert_eq!(a.tx_gain_dbi - b.tx_gain_dbi, 3.0);
        assert!((a.margin_db - b.margin_db - 3.0).abs() <= 1e-12);
    }

    #[test]
    fn construction_rejections() {
        fn assert_rejects(result: LeibnizResult<LinkBudget>, needle: &str) {
            let err = result.expect_err("expected a validation rejection");
            let msg = err.to_string();
            assert!(
                msg.contains(needle),
                "message '{msg}' should name '{needle}'"
            );
        }

        fn build(
            frequency_hz: f64,
            tx_power_w: f64,
            tx_line_loss_db: f64,
            tx_pattern: GainPattern,
            rx_line_loss_db: f64,
            bit_rate_bps: f64,
            required_ebn0_db: f64,
        ) -> LeibnizResult<LinkBudget> {
            LinkBudget::new(
                frequency_hz,
                tx_power_w,
                tx_line_loss_db,
                tx_pattern,
                Polarization::Rhcp,
                GainPattern::Gaussian {
                    peak_gain_dbi: 52.3,
                    half_power_beamwidth_rad: 0.01,
                },
                Polarization::Linear,
                ReceiverNoise::SystemNoiseTemperature { temp_k: 214.0 },
                rx_line_loss_db,
                bit_rate_bps,
                required_ebn0_db,
            )
        }
        let ok_tx = || gaussian(27.0, 0.05);

        // Frequency: zero / negative / NaN.
        for bad in [0.0, -8.4e9, f64::NAN] {
            assert_rejects(
                build(bad, 17.3, 1.7, ok_tx(), 0.35, 3.7e6, 4.4),
                "frequency_hz",
            );
        }
        // Power: zero / negative / NaN.
        for bad in [0.0, -2.0, f64::NAN] {
            assert_rejects(
                build(8.425e9, bad, 1.7, ok_tx(), 0.35, 3.7e6, 4.4),
                "tx_power_w",
            );
        }
        // Bit rate: zero / negative / NaN.
        for bad in [0.0, -1.0e6, f64::NAN] {
            assert_rejects(
                build(8.425e9, 17.3, 1.7, ok_tx(), 0.35, bad, 4.4),
                "bit_rate_bps",
            );
        }
        // Negative line losses.
        assert_rejects(
            build(8.425e9, 17.3, -0.1, ok_tx(), 0.35, 3.7e6, 4.4),
            "tx_line_loss_db",
        );
        assert_rejects(
            build(8.425e9, 17.3, 1.7, ok_tx(), -0.1, 3.7e6, 4.4),
            "rx_line_loss_db",
        );
        // NaN requirement.
        assert_rejects(
            build(8.425e9, 17.3, 1.7, ok_tx(), 0.35, 3.7e6, f64::NAN),
            "required_ebn0_db",
        );
        // Invalid pattern (Gaussian hpbw 0.0).
        assert_rejects(
            build(8.425e9, 17.3, 1.7, gaussian(27.0, 0.0), 0.35, 3.7e6, 4.4),
            "half_power_beamwidth_rad",
        );

        // from_ends: valid resolved ends, then bad direct arguments.
        let tx_antenna = AntennaSpec::new(
            "hga",
            [0.1, 0.0, 1.2],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            gaussian(27.0, 0.05),
            Polarization::Rhcp,
        )
        .expect("tx antenna should build");
        let rx_antenna = AntennaSpec::new(
            "dish",
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            gaussian(52.3, 0.01),
            Polarization::Linear,
        )
        .expect("rx antenna should build");
        let transmitter = TransmitterSpec::new("tx-x", 8.425e9, 17.3, 1.7, "hga")
            .expect("transmitter should build");
        let receiver = ReceiverSpec::new(
            "rx-x",
            "dish",
            ReceiverNoise::SystemNoiseTemperature { temp_k: 214.0 },
            0.35,
        )
        .expect("receiver should build");

        assert_rejects(
            LinkBudget::from_ends(&transmitter, &tx_antenna, &receiver, &rx_antenna, 0.0, 4.4),
            "bit_rate_bps",
        );
        assert_rejects(
            LinkBudget::from_ends(
                &transmitter,
                &tx_antenna,
                &receiver,
                &rx_antenna,
                3.7e6,
                f64::NAN,
            ),
            "required_ebn0_db",
        );
        // Happy path: from_ends copies exactly the chain of temp_budget().
        let from_ends = LinkBudget::from_ends(
            &transmitter,
            &tx_antenna,
            &receiver,
            &rx_antenna,
            3.7e6,
            4.4,
        )
        .expect("budget should build from ends");
        assert_eq!(from_ends, temp_budget());
    }
}
