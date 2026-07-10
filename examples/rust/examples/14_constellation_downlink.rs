//! Constellation Downlink — scheduling and data flow (SPICE-free).
//!
//! NUMBERING PARITY: rust examples 01-10 mirror the python examples
//! 01-10; numbers 11/12 are reserved for the in-flight ADCS milestones,
//! so the comms examples start at 13 (this one mirrors
//! `14_constellation_downlink.py`).
//!
//! FROZEN conventions restated (violations are defects):
//!   - Time is TDB `et` seconds past J2000 everywhere; rates bit/s.
//!   - Throughput: achieved bits = the integral of `rate * (1 - FER)`
//!     over SCHEDULED intersect LINK-CLOSED intervals.
//!   - Greedy scheduling is fully deterministic (no RNG): priority
//!     descending, start ascending, then the id tie-breaks; busy
//!     intervals are the contact extended by setup/teardown; touching
//!     busy endpoints do not conflict; one transmit chain per
//!     spacecraft (never double-booked).
//!   - Data-flow conservation: generated = downlinked + stored +
//!     dropped (drop-new overflow policy).
//!
//! Demonstrates:
//!   - Hand-constructed overlapping contact windows for 4 spacecraft
//!     over 2 stations across a 6 h span (`analysis::access`
//!     `AccessPass` values).
//!   - `opportunities_from_windows` with distinct priorities, then
//!     `GreedyPriorityScheduler` against per-station `StationCapacity`
//!     (1 antenna, 60 s setup, 60 s teardown).
//!   - `StationUtilization` / `ScheduleMetrics` reporting.
//!   - The public `DataFlowSim::run` marched over one spacecraft's
//!     scheduled-intersect-closed intervals with a constant 2.0 Mbit/s
//!     generation profile and a 2 Gbit recorder, printing the
//!     conservation identity and a plot-ready backlog timeline.
//!
//! Run with:
//! `cargo run -p leibniz-examples --example 14_constellation_downlink`

use native_core::{
    analysis::{
        access::{AccessCharacterization, AccessPass},
        interval::EphemerisInterval,
    },
    comms::{
        contacts::ContactSamplePoint,
        intervals::intersect_windows,
        scheduling::{
            batch::opportunities_from_windows,
            metrics::ScheduleMetrics,
            opportunity::ContactOpportunity,
            scheduler::{ContactScheduler, GreedyPriorityScheduler, StationCapacity},
        },
        simulation::{
            flow::{DataFlowInput, DataFlowSim},
            profile::DataGenerationProfile,
        },
    },
    mission::comms::RecorderSpec,
};

/// Analysis span, TDB `et` seconds past J2000: 6 hours.
const SPAN: (f64, f64) = (0.0, 21_600.0);

/// Contact/march sample step, seconds.
const STEP_S: f64 = 60.0;

/// Constant onboard generation rate, bit/s.
const GENERATION_RATE_BPS: f64 = 2.0e6;

/// Onboard recorder capacity, bits (2 Gbit).
const RECORDER_CAPACITY_BITS: f64 = 2.0e9;

/// One hand-built pass: an `analysis::access::AccessPass` over
/// `[start, end]` with the midpoint as the (synthetic) TCA.
fn window(start_et_s: f64, end_et_s: f64) -> AccessPass {
    let interval = EphemerisInterval::new(start_et_s, end_et_s).expect("valid example interval");
    let characterization = AccessCharacterization::new(0.5 * (start_et_s + end_et_s), 1200.0, None)
        .expect("valid example characterization");
    AccessPass::new(interval, Some(characterization)).expect("characterization lies in interval")
}

/// A synthetic achieved-rate series over a window: samples every
/// `STEP_S` with a triangular rate profile peaking at the pass center
/// (low rungs at the horizon, the top rung at closest approach — the
/// shape an ACM ladder produces).
fn triangular_series(windows: &[AccessPass], peak_rate_bps: f64) -> Vec<ContactSamplePoint> {
    let mut series = Vec::new();
    for w in windows {
        let half_s = 0.5 * w.duration_s();
        let center = w.tca_epoch_et().expect("example pass is characterized");
        let mut t = w.start_epoch_et();
        while t <= w.end_epoch_et() {
            let fraction = 1.0 - (t - center).abs() / half_s;
            let rate_bps = peak_rate_bps * (0.25 + 0.75 * fraction);
            series.push(ContactSamplePoint {
                t_et_s: t,
                azimuth_rad: 0.0,
                elevation_rad: 0.5,
                range_km: 1200.0,
                range_rate_km_s: 0.0,
                doppler_hz: 0.0,
                doppler_rate_hz_s: 0.0,
                selected_modcod: None,
                achieved_info_rate_bps: Some(rate_bps),
                margin_db: 6.0,
                atmospheric_db: 0.0,
                off_boresight_rad: None,
                pointing_loss_db: None,
                above_min_elevation: true,
            });
            t += STEP_S;
        }
    }
    series
}

/// One constellation member's passes over one station.
struct PairPasses {
    spacecraft_id: &'static str,
    station_id: &'static str,
    priority: f64,
    peak_rate_bps: f64,
    windows: Vec<AccessPass>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. Hand-constructed contact geometry ────────────────────────────
    // 4 spacecraft x 2 single-antenna stations over 6 h, with deliberate
    // overlaps: sat-a/sat-b contend at gs-north around t ~ 4000 s,
    // sat-c/sat-d contend at both stations, and sat-a is visible from
    // BOTH stations at once (the spacecraft-exclusivity rule).
    println!("=== Constellation Contact Geometry (4 spacecraft, 2 stations, 6 h) ===\n");

    let pairs = [
        PairPasses {
            spacecraft_id: "sat-a",
            station_id: "gs-north",
            priority: 4.0,
            peak_rate_bps: 8.0e6,
            windows: vec![window(3600.0, 4200.0), window(15_000.0, 15_600.0)],
        },
        PairPasses {
            spacecraft_id: "sat-a",
            station_id: "gs-south",
            priority: 4.0,
            peak_rate_bps: 8.0e6,
            windows: vec![window(3800.0, 4400.0)],
        },
        PairPasses {
            spacecraft_id: "sat-b",
            station_id: "gs-north",
            priority: 3.0,
            peak_rate_bps: 6.0e6,
            windows: vec![window(3900.0, 4500.0)],
        },
        PairPasses {
            spacecraft_id: "sat-b",
            station_id: "gs-south",
            priority: 3.0,
            peak_rate_bps: 6.0e6,
            windows: vec![window(4200.0, 4800.0)],
        },
        PairPasses {
            spacecraft_id: "sat-c",
            station_id: "gs-north",
            priority: 2.0,
            peak_rate_bps: 4.0e6,
            windows: vec![window(9000.0, 9600.0)],
        },
        PairPasses {
            spacecraft_id: "sat-c",
            station_id: "gs-south",
            priority: 2.0,
            peak_rate_bps: 4.0e6,
            windows: vec![window(16_200.0, 16_800.0)],
        },
        PairPasses {
            spacecraft_id: "sat-d",
            station_id: "gs-north",
            priority: 1.0,
            peak_rate_bps: 2.0e6,
            windows: vec![window(9300.0, 9900.0)],
        },
        PairPasses {
            spacecraft_id: "sat-d",
            station_id: "gs-south",
            priority: 1.0,
            peak_rate_bps: 2.0e6,
            windows: vec![window(16_500.0, 17_100.0), window(19_800.0, 20_400.0)],
        },
    ];

    // ── 2. Windows -> schedulable opportunities ─────────────────────────
    // opportunities_from_windows reduces the per-sample achieved rates
    // (rate * (1 - FER) semantics) to per-window mean/peak, inclusive
    // window membership at both endpoints.
    let mut opportunities: Vec<ContactOpportunity> = Vec::new();
    for pair in &pairs {
        let series = triangular_series(&pair.windows, pair.peak_rate_bps);
        opportunities.extend(opportunities_from_windows(
            pair.spacecraft_id,
            pair.station_id,
            pair.priority,
            &pair.windows,
            &series,
            pair.peak_rate_bps,
        ));
    }
    println!(
        "{:<8} {:<10} {:>10} {:>10} {:>12} {:>12} {:>9}",
        "sat", "station", "start_s", "end_s", "mean_bps", "peak_bps", "priority"
    );
    for o in &opportunities {
        println!(
            "{:<8} {:<10} {:>10.0} {:>10.0} {:>12.0} {:>12.0} {:>9.1}",
            o.spacecraft_id,
            o.station_id,
            o.start_et_s,
            o.end_et_s,
            o.mean_rate_bps,
            o.peak_rate_bps,
            o.priority
        );
    }

    // ── 3. Greedy priority scheduling against station capacity ──────────
    println!("\n=== Greedy Priority Schedule (1 antenna, 60 s setup, 60 s teardown) ===\n");
    let stations = [
        StationCapacity {
            station_id: "gs-north".to_string(),
            antenna_count: 1,
            setup_s: 60.0,
            teardown_s: 60.0,
        },
        StationCapacity {
            station_id: "gs-south".to_string(),
            antenna_count: 1,
            setup_s: 60.0,
            teardown_s: 60.0,
        },
    ];
    let scheduler = GreedyPriorityScheduler::new();
    println!("strategy: {}\n", scheduler.strategy_id());
    let schedule = scheduler.schedule(&opportunities, &stations)?;

    println!("Scheduled contacts (emission order = frozen processing order):");
    println!(
        "  {:<8} {:<10} {:>4} {:>9} {:>9} {:>11} {:>11} {:>14}",
        "sat", "station", "ant", "start_s", "end_s", "busy_from", "busy_to", "volume_bits"
    );
    for c in &schedule.contacts {
        println!(
            "  {:<8} {:<10} {:>4} {:>9.0} {:>9.0} {:>11.0} {:>11.0} {:>14.3e}",
            c.spacecraft_id,
            c.station_id,
            c.antenna_index,
            c.start_et_s,
            c.end_et_s,
            c.busy_start_et_s,
            c.busy_end_et_s,
            c.scheduled_volume_bits
        );
    }
    println!("\nRejected opportunities (with reasons):");
    println!(
        "  {:<8} {:<10} {:>9} {:>9}   reason",
        "sat", "station", "start_s", "end_s"
    );
    for r in &schedule.rejected {
        println!(
            "  {:<8} {:<10} {:>9.0} {:>9.0}   {}",
            r.opportunity.spacecraft_id,
            r.opportunity.station_id,
            r.opportunity.start_et_s,
            r.opportunity.end_et_s,
            r.reason.as_str()
        );
    }

    // ── 4. Schedule quality metrics ──────────────────────────────────────
    println!("\n=== Schedule Metrics ===\n");
    let metrics = ScheduleMetrics::compute(&schedule, &stations, SPAN)?;
    println!(
        "scheduled {} / rejected {} (satisfied fraction {:.3}, conflicts {})",
        metrics.scheduled_count,
        metrics.rejected_count,
        metrics.satisfied_fraction,
        metrics.conflict_count
    );
    println!("\nStation utilization over the 6 h horizon:");
    println!(
        "  {:<10} {:>9} {:>10} {:>12}",
        "station", "contacts", "busy_s", "utilization"
    );
    for u in &metrics.station_utilization {
        println!(
            "  {:<10} {:>9} {:>10.0} {:>12.4}",
            u.station_id, u.scheduled_contacts, u.busy_s, u.utilization
        );
    }
    println!("\nPer-spacecraft scheduled volume:");
    println!("  {:<8} {:>9} {:>16}", "sat", "contacts", "volume_bits");
    for v in &metrics.spacecraft_volume {
        println!(
            "  {:<8} {:>9} {:>16.3e}",
            v.spacecraft_id, v.scheduled_contacts, v.scheduled_volume_bits
        );
    }

    // ── 5. Data flow for sat-a: scheduled INTERSECT link-closed ─────────
    // The frozen throughput convention: the recorder drains only over
    // scheduled intersect link-closed intervals. sat-a's closed
    // intervals are its access windows (all stations); the scheduled
    // intervals are its placed contacts; intersect through the
    // single-home interval math.
    println!("\n=== Data Flow: sat-a (2.0 Mbit/s generation, 2 Gbit recorder) ===\n");
    let closed_windows: Vec<AccessPass> = pairs
        .iter()
        .filter(|p| p.spacecraft_id == "sat-a")
        .flat_map(|p| p.windows.clone())
        .collect();
    let scheduled_windows: Vec<AccessPass> = schedule
        .contacts
        .iter()
        .filter(|c| c.spacecraft_id == "sat-a")
        .map(|c| window(c.start_et_s, c.end_et_s))
        .collect();
    let drain_windows = intersect_windows(&closed_windows, &scheduled_windows);
    println!("drain-eligible (scheduled intersect closed) intervals:");
    for w in &drain_windows {
        println!(
            "  [{:>8.0}, {:>8.0}] s",
            w.start_epoch_et(),
            w.end_epoch_et()
        );
    }

    // March grid: every 60 s across the 6 h span; the gate and drain
    // rate are evaluated at each step-start sample (ZOH). The drain rate
    // inside a scheduled contact is that contact's mean achieved rate.
    let n = ((SPAN.1 - SPAN.0) / STEP_S) as usize + 1;
    let times_s: Vec<f64> = (0..n).map(|i| SPAN.0 + i as f64 * STEP_S).collect();
    let link_closed: Vec<bool> = times_s
        .iter()
        .map(|&t| {
            drain_windows
                .iter()
                .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
        })
        .collect();
    let drain_rate_bps: Vec<f64> = times_s
        .iter()
        .map(|&t| {
            schedule
                .contacts
                .iter()
                .find(|c| c.spacecraft_id == "sat-a" && t >= c.start_et_s && t <= c.end_et_s)
                .map_or(0.0, |c| c.mean_rate_bps)
        })
        .collect();

    let profile = DataGenerationProfile::ConstantRate {
        rate_bps: GENERATION_RATE_BPS,
    };
    let recorder = RecorderSpec::new(RECORDER_CAPACITY_BITS, 0.0)?;
    let flow = DataFlowSim::run(&DataFlowInput {
        profile: &profile,
        recorder: &recorder,
        step_s: STEP_S,
        drain_rate_bps: &drain_rate_bps,
        link_closed: &link_closed,
        power: None,
    })?;

    // Conservation identity (frozen): generated = downlinked + stored +
    // dropped, where stored is the fill delta over the run.
    let last = n - 1;
    let generated = flow.cumulative_generated_bits[last];
    let downlinked = flow.cumulative_downlinked_bits[last];
    let dropped = flow.cumulative_dropped_bits[last];
    let stored = flow.fill_bits[last] - flow.fill_bits[0];
    let residual = generated - downlinked - stored - dropped;
    println!("\nConservation identity (generated = downlinked + stored + dropped):");
    println!("  generated  : {generated:>16.1} bits");
    println!("  downlinked : {downlinked:>16.1} bits");
    println!("  stored     : {stored:>16.1} bits");
    println!("  dropped    : {dropped:>16.1} bits");
    println!("  residual   : {residual:>16.6} bits");
    assert!(
        residual.abs() <= 1e-6 * generated.max(1.0),
        "conservation identity must hold"
    );

    // Plot-ready backlog timeline: aligned text columns, one row every
    // 20 minutes.
    println!(
        "\nBacklog timeline (every 20 min; fill vs capacity {RECORDER_CAPACITY_BITS:.1e} bits):"
    );
    println!(
        "  {:>8} {:>16} {:>14} {:>16} {:>16}",
        "t_s", "fill_bits", "drain_bps", "cum_down_bits", "cum_drop_bits"
    );
    for i in (0..n).step_by(20) {
        println!(
            "  {:>8.0} {:>16.0} {:>14.0} {:>16.0} {:>16.0}",
            times_s[i],
            flow.fill_bits[i],
            flow.downlink_rate_bps[i],
            flow.cumulative_downlinked_bits[i],
            flow.cumulative_dropped_bits[i]
        );
    }

    Ok(())
}
