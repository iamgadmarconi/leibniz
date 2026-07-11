use std::sync::atomic::{AtomicUsize, Ordering};

use native_core::{
    analysis::{
        access::{AccessConfig, AccessConstraint, StateProvider, compute_access},
        budget::{
            AnalysisBudget, CoverageGridDimensions, MAX_ACCESS_REFINEMENT_ITERATIONS,
            MAX_ANALYSIS_SAMPLES, MAX_ANALYSIS_WORK, MAX_COVERAGE_CELLS, SampleGrid,
        },
        coverage::{CoverageGridSpec, SensorSpec},
    },
    environment::{bodies::BodyRegistry, frames::Frame, spice::SpiceBackend},
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

#[test]
fn coverage_grid_accepts_exact_limits_and_rejects_limit_plus_one_before_allocation() {
    let exact = CoverageGridSpec::region(-62.5, 62.5, -62.5, 62.5, 0.125)
        .dimensions()
        .expect("a 1,000 by 1,000 grid is the exact supported cell limit");
    assert_eq!(exact.n_lat(), 1_000);
    assert_eq!(exact.n_lon(), 1_000);
    assert_eq!(exact.n_cells(), MAX_COVERAGE_CELLS);

    let limit_plus_one = CoverageGridSpec::region(-62.5, 62.5, -62.5, 62.625, 0.125);
    let error = limit_plus_one.dimensions().unwrap_err().to_string();
    assert!(error.contains("exceeds the supported limit"), "{error}");
}

#[test]
fn coverage_total_work_checked_arithmetic_rejects_overflow() {
    let unbounded = AnalysisBudget::new(usize::MAX, usize::MAX, usize::MAX, usize::MAX)
        .expect("nonzero limits form a valid custom budget");
    let error = unbounded
        .checked_total_work(&[("samples", usize::MAX), ("cells", 2)])
        .unwrap_err()
        .to_string();
    assert!(error.contains("arithmetic overflow"), "{error}");
}

#[test]
fn sample_and_total_work_exact_limits_are_inclusive() {
    let samples = SampleGrid::new((0.0, (MAX_ANALYSIS_SAMPLES - 1) as f64), 1.0)
        .expect("the exact sample limit must be accepted");
    assert_eq!(samples.sample_count(), MAX_ANALYSIS_SAMPLES);

    assert!(SampleGrid::new((0.0, MAX_ANALYSIS_SAMPLES as f64), 1.0).is_err());

    let budget = AnalysisBudget::default();
    assert_eq!(
        budget
            .checked_total_work(&[
                ("samples", MAX_ANALYSIS_SAMPLES),
                ("cells", MAX_COVERAGE_CELLS),
            ])
            .unwrap(),
        MAX_ANALYSIS_WORK
    );
    assert!(
        budget
            .checked_total_work(&[
                ("samples", MAX_ANALYSIS_SAMPLES),
                ("cells", MAX_COVERAGE_CELLS),
                ("assets", 2),
            ])
            .is_err()
    );
}

#[test]
fn default_budget_accepts_reference_access_and_coverage_profiles() {
    const THIRTY_DAYS_S: f64 = 30.0 * 86_400.0;
    let samples = SampleGrid::new((0.0, THIRTY_DAYS_S), 10.0)
        .expect("the 30-day access reference profile must fit the default budget");
    assert_eq!(samples.sample_count(), 259_201);

    let cells = CoverageGridSpec::region(-90.0, 90.0, -180.0, 180.0, 0.5)
        .dimensions()
        .expect("the global 0.5-degree grid must fit the default budget");
    assert_eq!(cells.n_cells(), 259_200);

    let work = AnalysisBudget::default()
        .checked_total_work(&[
            ("samples", samples.sample_count()),
            ("cells", cells.n_cells()),
            ("three assets with FOV and horizon leaves", 6),
        ])
        .expect("the three-asset reference coverage profile must fit the default work budget");
    assert_eq!(work, 403_109_395_200);
}

#[test]
fn explicit_small_budgets_still_reject_before_work() {
    let sample_limited = AnalysisBudget::new(
        250_000,
        MAX_COVERAGE_CELLS,
        MAX_ANALYSIS_WORK,
        MAX_ACCESS_REFINEMENT_ITERATIONS,
    )
    .unwrap();
    assert!(SampleGrid::with_budget((0.0, 30.0 * 86_400.0), 10.0, sample_limited).is_err());

    let work_limited = AnalysisBudget::new(
        MAX_ANALYSIS_SAMPLES,
        MAX_COVERAGE_CELLS,
        1_000_000_000,
        MAX_ACCESS_REFINEMENT_ITERATIONS,
    )
    .unwrap();
    assert!(
        work_limited
            .checked_total_work(&[("samples", 259_201), ("cells", 259_200), ("assets", 6)])
            .is_err()
    );
}

#[test]
fn sample_grid_and_coverage_dimensions_reject_zero_nan_and_invalid_geometry() {
    assert!(SampleGrid::new((0.0, 0.0), 1.0).is_err());
    assert!(SampleGrid::new((0.0, 1.0), 0.0).is_err());
    assert!(SampleGrid::new((0.0, f64::NAN), 1.0).is_err());
    assert!(SampleGrid::new((0.0, 1.0), f64::NAN).is_err());

    assert!(CoverageGridDimensions::new(0, 1).is_err());
    assert!(CoverageGridDimensions::new(1, 0).is_err());
    assert!(CoverageGridDimensions::new(usize::MAX, 2).is_err());
    assert!(
        CoverageGridSpec::region(-91.0, -90.0, 0.0, 1.0, 1.0)
            .dimensions()
            .is_err()
    );
    assert!(
        CoverageGridSpec::region(0.0, 1.0, 0.0, 1.0, 0.0)
            .dimensions()
            .is_err()
    );
    assert!(
        CoverageGridSpec::region(0.0, 1.0, 0.0, 1.0, f64::NAN)
            .dimensions()
            .is_err()
    );
}

#[test]
fn sample_grid_rejects_sub_ulp_steps_instead_of_emitting_duplicate_epochs() {
    let start = 1.0e16_f64;
    let end = f64::from_bits(start.to_bits() + 1);
    let step = (end - start) / 4.0;

    let error = SampleGrid::new((start, end), step)
        .expect_err("a sub-ULP step must not create repeated analysis epochs");
    assert!(error.to_string().contains("strictly increasing"));

    let accepted = SampleGrid::new((start, end), end - start)
        .expect("one representable interval should remain valid");
    assert_eq!(accepted.materialize().unwrap(), vec![start, end]);
}

#[test]
fn sample_grid_snaps_near_integral_ratio_without_duplicate_endpoint() {
    let end = 63.0 * 0.1;
    let grid = SampleGrid::new((0.0, end), 0.1)
        .expect("a common decimal cadence must not invent a duplicate endpoint");
    let times = grid.materialize().unwrap();

    assert_eq!(grid.sample_count(), 64);
    assert_eq!(times.first().copied(), Some(0.0));
    assert_eq!(times.last().copied(), Some(end));
    assert!(times.windows(2).all(|pair| pair[0] < pair[1]));
}

#[test]
fn access_controls_reject_nan_zero_and_unbounded_iterations() {
    for invalid in [
        AccessConfig {
            brent_tol_s: f64::NAN,
            ..AccessConfig::default()
        },
        AccessConfig {
            brent_tol_s: 0.0,
            ..AccessConfig::default()
        },
        AccessConfig {
            tca_tol_s: f64::INFINITY,
            ..AccessConfig::default()
        },
        AccessConfig {
            brent_max_iter: 0,
            ..AccessConfig::default()
        },
        AccessConfig {
            tca_max_iter: MAX_ACCESS_REFINEMENT_ITERATIONS + 1,
            ..AccessConfig::default()
        },
    ] {
        assert!(invalid.validate().is_err(), "accepted {invalid:?}");
    }

    assert!(
        AccessConfig {
            brent_max_iter: MAX_ACCESS_REFINEMENT_ITERATIONS,
            tca_max_iter: MAX_ACCESS_REFINEMENT_ITERATIONS,
            ..AccessConfig::default()
        }
        .validate()
        .is_ok()
    );
}

#[test]
fn invalid_sensor_specs_cannot_cross_the_validated_boundary() {
    assert!(SensorSpec::circular("camera", 0.0).validate().is_err());
    assert!(SensorSpec::circular("camera", f64::NAN).validate().is_err());
    assert!(
        SensorSpec::circular("camera", std::f64::consts::FRAC_PI_2)
            .validate()
            .is_err()
    );
}

#[test]
fn invalid_access_grid_is_rejected_before_provider_invocation() {
    let calls = AtomicUsize::new(0);
    let observer = CountingProvider { calls: &calls };
    let target = CountingProvider { calls: &calls };
    let constraint = AlwaysSatisfied;
    let constraints: [&dyn AccessConstraint; 1] = [&constraint];
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let context = Context::new(&spice, &bodies);

    let result = compute_access(
        &observer,
        &target,
        &constraints,
        (0.0, MAX_ANALYSIS_SAMPLES as f64),
        1.0,
        &AccessConfig::default(),
        &context,
    );

    assert!(result.is_err());
    assert_eq!(calls.load(Ordering::SeqCst), 0);
}

struct CountingProvider<'a> {
    calls: &'a AtomicUsize,
}

impl StateProvider for CountingProvider<'_> {
    fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        self.calls.fetch_add(1, Ordering::SeqCst);
        Ok([0.0; 6])
    }

    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

struct AlwaysSatisfied;

impl AccessConstraint for AlwaysSatisfied {
    fn g(
        &self,
        _epoch_et: f64,
        _observer: &[f64; 6],
        _target: &[f64; 6],
        _ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        Ok(-1.0)
    }

    fn name(&self) -> &str {
        "always-satisfied"
    }
}

struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        unreachable!("invalid analysis input must be rejected before SPICE work")
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        unreachable!("invalid analysis input must be rejected before SPICE work")
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        unreachable!("invalid analysis input must be rejected before SPICE work")
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        unreachable!("invalid analysis input must be rejected before SPICE work")
    }
}
