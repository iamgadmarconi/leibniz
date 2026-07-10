//! Static Link Budget — the C1 dB chain walked end to end (SPICE-free).
//!
//! NUMBERING PARITY: rust examples 01-10 mirror the python examples
//! 01-10; numbers 11/12 are reserved for the in-flight ADCS milestones,
//! so the comms examples start at 13 (mirroring `13_link_budget.py`).
//!
//! FROZEN conventions restated (violations are defects):
//!   - dB discipline: every link chain is computed in dB via the named
//!     helpers in `comms/link/units.rs` (the single home). Frequencies
//!     are Hz, power W, temperatures K, rates bit/s, and range stays in
//!     km with the ONE named km-to-m conversion inside `fspl_db`.
//!   - Margin sign: `margin_db = achieved - required`; the link closes
//!     iff `margin_db >= closure_threshold_db`.
//!
//! Demonstrates:
//!   - Building an X-band downlink chain from the mission spec
//!     constructors (`mission/comms.rs`): a 20 W transmitter at
//!     8.425 GHz with 1.0 dB line loss feeding a 1.5 m parabolic dish
//!     (aperture efficiency 0.55, RHCP), received by a DSN-class ground
//!     terminal with a composite G/T of 61.0 dB/K (the DSN 810-005
//!     module 104 representative X-band 70 m figure).
//!   - `LinkBudget::from_ends` + `LinkSample` (ideal pointing,
//!     atmospheric 0.0) evaluated over a slant-range sweep.
//!   - `GainPattern::gain_dbi` rolloff (0, HPBW/2, HPBW) for a Gaussian
//!     pattern and the `fspl_db` closed form.
//!
//! MANUAL CHECK: at 2000 km slant range the printed margin is about
//! 91.97 dB (10 Mbit/s, required Eb/N0 2.5 dB). If that number moves,
//! the frozen C1 chain moved.
//!
//! Run with: `cargo run -p leibniz-examples --example 13_link_budget`

use native_core::{
    comms::link::{
        budget::{LinkBudget, LinkSample, fspl_db},
        pattern::GainPattern,
    },
    mission::comms::{AntennaSpec, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec},
};

/// X-band downlink carrier, Hz.
const FREQUENCY_HZ: f64 = 8.425e9;

/// Information bit rate, bit/s.
const BIT_RATE_BPS: f64 = 1.0e7;

/// Required Eb/N0, dB.
const REQUIRED_EBN0_DB: f64 = 2.5;

/// Slant-range sweep, km.
const RANGES_KM: [f64; 4] = [500.0, 1000.0, 2000.0, 2778.0];

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. The RF hardware, built through the mission spec constructors ─
    println!("=== X-Band Downlink Chain (mission/comms.rs specs) ===\n");

    // Spacecraft high-gain antenna: 1.5 m parabolic dish, 55% aperture
    // efficiency, RHCP. Antenna frame: {position_b, boresight_b,
    // reference_b} body-frame unit vectors.
    let sc_antenna = AntennaSpec::new(
        "hga",
        [0.0, 0.0, 1.2],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        GainPattern::Parabolic {
            diameter_m: 1.5,
            aperture_efficiency: 0.55,
        },
        Polarization::Rhcp,
    )?;

    // Spacecraft X-band transmitter: 20 W RF at 8.425 GHz, 1.0 dB of
    // line loss between the amplifier and the dish.
    let sc_transmitter = TransmitterSpec::new("x-tx", FREQUENCY_HZ, 20.0, 1.0, "hga")?;

    // Ground antenna: DSN-class 70 m aperture. With a composite G/T
    // receiver figure the boresight gain cancels out of the chain; the
    // pattern only supplies the off-boresight DELTA (zero here — ideal
    // pointing).
    let gs_antenna = AntennaSpec::new(
        "dss-70m",
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        GainPattern::Parabolic {
            diameter_m: 70.0,
            aperture_efficiency: 0.55,
        },
        Polarization::Rhcp,
    )?;

    // Ground receiver: composite boresight figure of merit G/T of
    // 61.0 dB/K — the DSN 810-005 module 104 representative X-band 70 m
    // figure (already cited in the python catalog). The composite figure
    // includes the receive line losses, so line_loss_db is informational.
    let gs_receiver = ReceiverSpec::new(
        "x-rx",
        "dss-70m",
        ReceiverNoise::GOverT {
            g_over_t_db_k: 61.0,
        },
        0.0,
    )?;

    println!(
        "TX: {} W at {:.3} GHz, line loss {} dB, into '{}'",
        sc_transmitter.rf_power_w(),
        sc_transmitter.frequency_hz() / 1.0e9,
        sc_transmitter.line_loss_db(),
        sc_transmitter.antenna(),
    );
    println!(
        "RX: '{}' with composite G/T 61.0 dB/K (DSN 810-005 module 104, X-band 70 m)",
        gs_receiver.name()
    );
    println!(
        "Rate: {:.1} Mbit/s, required Eb/N0 {} dB\n",
        BIT_RATE_BPS / 1.0e6,
        REQUIRED_EBN0_DB
    );

    // ── 2. The budget, resolved from the two link ends ──────────────────
    let budget = LinkBudget::from_ends(
        &sc_transmitter,
        &sc_antenna,
        &gs_receiver,
        &gs_antenna,
        BIT_RATE_BPS,
        REQUIRED_EBN0_DB,
    )?;

    // ── 3. The dB chain over the slant-range sweep ──────────────────────
    // LinkSample::ideal_free_space: both off-boresight angles 0.0 (ideal
    // pointing) and atmospheric loss exactly 0.0.
    println!("=== Budget Table (ideal pointing, atmospheric 0.0 dB) ===\n");

    let breakdowns: Vec<_> = RANGES_KM
        .iter()
        .map(|&range_km| {
            LinkSample::ideal_free_space(range_km).and_then(|sample| budget.evaluate(&sample))
        })
        .collect::<Result<_, _>>()?;

    // One row per chain term, one column per slant range.
    print!("{:<22}", "term");
    for &range_km in &RANGES_KM {
        print!("{:>14}", format!("{range_km:.0} km"));
    }
    println!();
    println!("{}", "-".repeat(22 + 14 * RANGES_KM.len()));

    type TermFn = fn(&native_core::comms::link::budget::LinkBudgetBreakdown) -> f64;
    let rows: [(&str, TermFn); 11] = [
        ("tx power (dBW)", |b| b.tx_power_dbw),
        ("tx line loss (dB)", |b| b.tx_line_loss_db),
        ("tx gain (dBi)", |b| b.tx_gain_dbi),
        ("EIRP (dBW)", |b| b.eirp_dbw),
        ("FSPL (dB)", |b| b.fspl_db),
        ("polarization (dB)", |b| b.polarization_db),
        ("G/T (dB/K)", |b| b.g_over_t_db_k),
        ("C/N0 (dB-Hz)", |b| b.cn0_dbhz),
        ("Eb/N0 (dB)", |b| b.ebn0_db),
        ("required (dB)", |b| b.required_ebn0_db),
        ("margin (dB)", |b| b.margin_db),
    ];
    for (label, getter) in rows {
        print!("{label:<22}");
        for breakdown in &breakdowns {
            print!("{:>14.3}", getter(breakdown));
        }
        println!();
    }
    println!(
        "\nMargin sign is FROZEN: margin_db = Eb/N0 achieved - required.\n\
         Manual check: margin at 2000 km should be about 91.97 dB.\n"
    );

    // ── 4. GainPattern rolloff: the Gaussian -3 dB oracle ───────────────
    println!("=== Gaussian Pattern Rolloff ===\n");
    let hpbw_rad = 2.0_f64.to_radians();
    let gaussian = GainPattern::Gaussian {
        peak_gain_dbi: 30.0,
        half_power_beamwidth_rad: hpbw_rad,
    };
    println!(
        "Gaussian pattern: peak 30.0 dBi, HPBW {:.1} deg",
        hpbw_rad.to_degrees()
    );
    for (label, theta_rad) in [
        ("boresight", 0.0),
        ("HPBW/2", hpbw_rad / 2.0),
        ("HPBW", hpbw_rad),
    ] {
        println!(
            "  gain at {:<10} ({:>5.2} deg off): {:>7.3} dBi",
            label,
            theta_rad.to_degrees(),
            gaussian.gain_dbi(theta_rad, FREQUENCY_HZ)?
        );
    }
    println!("  (exactly -3 dB at HPBW/2 and -12 dB at HPBW — the frozen Gaussian oracle)\n");

    // ── 5. FSPL closed form ──────────────────────────────────────────────
    // fspl_db = 20*log10(4*pi*d*f/c), with the ONE named km-to-m
    // conversion inside (the single-home dB discipline).
    println!("=== Free-Space Path Loss Closed Form ===\n");
    println!("FSPL = 20*log10(4*pi*d*f/c)  [d km -> m inside fspl_db]");
    for &range_km in &RANGES_KM {
        let identity_form =
            92.447_783_221_814_5 + 20.0 * range_km.log10() + 20.0 * (FREQUENCY_HZ / 1.0e9).log10();
        println!(
            "  d = {:>6.0} km, f = 8.425 GHz: fspl_db = {:>9.4} dB (identity form {:>9.4} dB)",
            range_km,
            fspl_db(range_km, FREQUENCY_HZ)?,
            identity_form
        );
    }

    Ok(())
}
