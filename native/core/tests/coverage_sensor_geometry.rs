use native_core::{
    analysis::{
        access::{StateProvider, compute_coverage_grid},
        coverage::{
            CoverageBatchItem, CoverageBatchItemResult, CoverageBatchService, CoverageGridSpec,
            CoverageSampleSeries, FootprintConfig, PointingMode, SensorSpec, compute_footprint,
        },
    },
    environment::{
        bodies::BodyRegistry,
        frames::Frame,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

const EARTH_RADIUS_KM: f64 = 6_378.137;

struct IdentityFrameSpice;

impl SpiceBackend for IdentityFrameSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        unreachable!("coverage-grid geometry does not load kernels")
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _epoch_et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _epoch_et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        unreachable!("coverage-grid geometry does not request state transforms")
    }

    fn spkezr(
        &self,
        _target: &str,
        _epoch_et: f64,
        _frame: &str,
        _aberration: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        unreachable!("coverage-grid geometry does not request ephemerides")
    }
}

#[derive(Clone, Copy)]
struct FixedObserver {
    state: [f64; 6],
}

impl StateProvider for FixedObserver {
    fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Ok(self.state)
    }

    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 1.0)
    }
}

#[test]
fn off_nadir_batch_grid_and_point_footprint_visibility_match() {
    let sensor = SensorSpec::circular("off-nadir", 8.0_f64.to_radians())
        .with_pointing(PointingMode::OffNadir {
            roll_rad: 12.0_f64.to_radians(),
            pitch_rad: 18.0_f64.to_radians(),
        })
        .validate()
        .unwrap();
    let position = [EARTH_RADIUS_KM + 500.0, 0.0, 0.0];
    let velocity = [0.0, 7.5, 0.0];
    let config = FootprintConfig::from_boundary_points(32).unwrap();
    let point = compute_footprint(&sensor, position, velocity, EARTH_RADIUS_KM, 0.0, &config)
        .unwrap()
        .expect("fixture boresight should intersect Earth");

    let center_lat_deg = point.center.lat_rad().to_degrees();
    let center_lon_deg = point.center.lon_rad().to_degrees();
    assert!(
        center_lat_deg > 0.0 && center_lon_deg < 0.0,
        "positive roll and pitch must move this equatorial fixture north and west; \
         transposing SensorToLvlh flips both signs, got ({center_lat_deg}, {center_lon_deg})"
    );
    let samples =
        CoverageSampleSeries::without_projection(vec![position], vec![velocity], vec![0.0])
            .unwrap();
    let response = CoverageBatchService::run_with_parallelism(
        vec![CoverageBatchItem {
            samples,
            sensor: sensor.clone(),
            body_radius_km: EARTH_RADIUS_KM,
            footprint_stride: 1,
            footprint_config: config,
        }],
        Some(1),
    )
    .unwrap();

    let CoverageBatchItemResult::Ok(item) = &response.results[0] else {
        panic!("off-nadir batch item failed")
    };
    assert_eq!(item.footprint_series.epochs.len(), 1);
    assert!((item.footprint_series.centers_lat_deg[0] - center_lat_deg).abs() <= 1.0e-12);
    assert!((item.footprint_series.centers_lon_deg[0] - center_lon_deg).abs() <= 1.0e-12);

    let resolution_deg = 0.01;
    let grid_spec = CoverageGridSpec::region(
        center_lat_deg - 0.5 * resolution_deg,
        center_lat_deg + 0.25 * resolution_deg,
        center_lon_deg - 0.5 * resolution_deg,
        center_lon_deg + 0.25 * resolution_deg,
        resolution_deg,
    );
    let spice = IdentityFrameSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    let grid = compute_coverage_grid(
        &[(
            Box::new(FixedObserver {
                state: [
                    position[0],
                    position[1],
                    position[2],
                    velocity[0],
                    velocity[1],
                    velocity[2],
                ],
            }) as Box<dyn StateProvider>,
            sensor,
        )],
        "earth",
        EARTH_RADIUS_KM,
        &grid_spec,
        &[],
        (0.0, 1.0),
        1.0,
        &ctx,
    )
    .expect("canonical coverage grid should accept the point-footprint center");

    assert_eq!(grid.cells.len(), 1);
    assert!((grid.cells[0].lat_deg - center_lat_deg).abs() <= 1.0e-12);
    assert!((grid.cells[0].lon_deg - center_lon_deg).abs() <= 1.0e-12);
    assert_eq!(
        grid.cells[0].num_passes, 1,
        "the canonical grid must see the exact off-nadir intercept shared by point and batch paths"
    );
}
