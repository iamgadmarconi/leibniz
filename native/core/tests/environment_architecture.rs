use std::{fs, path::Path};

use native_core::{
    analysis::coverage::{CoverageService, GroundTrackRequest},
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        frames::Frame,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

#[derive(Clone, Copy)]
struct MockSpice;

impl MockSpice {
    fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
        let naif_id = target.parse::<i32>().map_err(|_| {
            LeibnizError::validation(format!(
                "mock spice requires numeric NAIF ids, got '{target}'"
            ))
        })? as f64;
        Ok([
            naif_id * 10.0 + 1.0e-3 * et,
            naif_id * -5.0 + 2.0e-3 * et,
            naif_id * 2.5 - 5.0e-4 * et,
            1.0e-3,
            2.0e-3,
            -5.0e-4,
        ])
    }
}

impl SpiceBackend for MockSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::EphemerisStates)
            .with(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn pxform_batch(
        &self,
        _from_frame: &str,
        _to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
        Ok(vec![
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            ets.len()
        ])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok([
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ])
    }

    fn spkezr(
        &self,
        target: &str,
        et: f64,
        _frame: &str,
        _abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        let target_state = Self::absolute_state(target, et)?;
        let observer_state = Self::absolute_state(observer, et)?;
        Ok([
            target_state[0] - observer_state[0],
            target_state[1] - observer_state[1],
            target_state[2] - observer_state[2],
            target_state[3] - observer_state[3],
            target_state[4] - observer_state[4],
            target_state[5] - observer_state[5],
        ])
    }
}

fn body(id: &str) -> BodyRegistryKey {
    BodyRegistryKey::new(id).expect("body id should build")
}

fn test_context() -> Context<'static> {
    let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
    let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::default_solar_system()));
    Context::new(spice, bodies)
}

fn two_body_scenario() -> native_core::runtime::validation::Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(body("earth")),
        vec![body("earth"), body("moon"), body("sun")],
        Vec::new(),
    )
    .expect("scenario should build")
}

fn sample_trajectory() -> Trajectory {
    Trajectory::new(
        vec![0.0, 60.0, 120.0],
        vec![
            7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 450.0, 0.0, -0.5, 7.4, 0.0, 6960.0, 900.0,
            0.0, -1.0, 7.3, 0.0,
        ],
        6,
        Frame::body_j2000("earth"),
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: 2,
            rejected_steps: 0,
        },
        None,
    )
    .expect("trajectory should build")
}

fn visit_rust_sources(root: &Path, visit: &mut impl FnMut(&Path, &str)) {
    for entry in fs::read_dir(root).expect("production source directory should be readable") {
        let path = entry
            .expect("source directory entry should be readable")
            .path();
        if path.is_dir() {
            visit_rust_sources(&path, visit);
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            let source = fs::read_to_string(&path).expect("Rust source should be readable");
            visit(&path, &source);
        }
    }
}

#[test]
fn production_sources_have_no_body_id_compatibility_alias() {
    let native_dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("native/core should have the native workspace as its parent");
    for package in ["core", "config", "bindings", "cli"] {
        visit_rust_sources(
            &native_dir.join(package).join("src"),
            &mut |path, source| {
                assert!(
                    !source.contains("BodyId"),
                    "obsolete BodyId spelling survives in {}",
                    path.display()
                );
            },
        );
    }
}

#[test]
fn core_transfer_specs_have_no_raw_body_identity_storage() {
    let core_src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let spec_source = fs::read_to_string(core_src.join("dynamics/transfers/types.rs"))
        .expect("transfer spec source should be readable");
    for obsolete in [
        "departure_body: String",
        "arrival_body: String",
        "central_body: Option<String>",
        "body_names: Vec<String>",
        "flyby_candidates: Vec<String>",
        "sequence: Vec<String>",
    ] {
        assert!(
            !spec_source.contains(obsolete),
            "core transfer domain still stores raw body identity via `{obsolete}`"
        );
    }

    let request_source = fs::read_to_string(core_src.join("dynamics/transfers/request.rs"))
        .expect("transfer request source should be readable");
    assert!(
        !request_source.contains("fn parse_body_key"),
        "typed transfer specs must not be re-normalized inside the core request"
    );
}

#[test]
fn coverage_service_allows_reference_body_outside_scenario_body_ids_when_requirements_resolve_it() {
    let request = GroundTrackRequest {
        scenario: two_body_scenario(),
        trajectory: sample_trajectory(),
        reference_body: Some(body("mars")),
    };

    let track = CoverageService::ground_track(&request, test_context()).expect(
        "ground track should resolve a non-scenario reference body from runtime requirements",
    );

    assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
    assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
    assert_eq!(track.sc_r.len(), request.trajectory.n_points());
}
