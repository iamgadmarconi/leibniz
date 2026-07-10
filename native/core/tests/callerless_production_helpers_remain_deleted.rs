use std::{fs, path::Path};

fn source(relative_path: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(relative_path);
    fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()))
}

#[test]
fn callerless_production_helpers_remain_deleted() {
    let forbidden = [
        ("src/dynamics/dynamics/cr3bp.rs", "pub fn variational_rhs("),
        (
            "src/dynamics/cr3bp/systems.rs",
            "fn canonical_mass_ratio_from_bodies(",
        ),
        (
            "src/dynamics/center_manifold/types.rs",
            "fn extract(self, state: &[f64])",
        ),
        ("src/mission/objectives/seeds.rs", "fn circular_velocity("),
        (
            "src/dynamics/dynamics/providers/resolution.rs",
            "fn merge_from(&mut self, other: &Self)",
        ),
        (
            "src/dynamics/dynamics/providers/resolution.rs",
            "pub(crate) fn validate_addressable_body(",
        ),
        (
            "src/dynamics/dynamics/providers/resolution.rs",
            "pub(crate) fn validate_resolved_body_metadata(",
        ),
        (
            "src/dynamics/maneuvers/event_conditions.rs",
            "pub(crate) fn prepare_event_condition",
        ),
        (
            "src/dynamics/propagation/finite_burn.rs",
            "guidance: &'a PreparedFiniteGuidance",
        ),
        (
            "src/dynamics/propagation/request.rs",
            "pub fn build_event_fn(&self)",
        ),
        (
            "../bindings/src/types/dynamics/burn.rs",
            "pub(crate) fn to_core(self) -> CoreBurnFrame",
        ),
        (
            "src/dynamics/center_manifold/map.rs",
            "pub fn reduced_state_from_full(",
        ),
    ];

    for (relative_path, needle) in forbidden {
        assert!(
            !source(relative_path).contains(needle),
            "callerless production helper `{needle}` returned in {relative_path}"
        );
    }

    assert!(
        source("src/dynamics/dynamics/cr3bp.rs").contains("pub struct Cr3bpVariational"),
        "typed CR3BP variational dynamics must remain the sole variational authority"
    );
    assert!(
        source("src/dynamics/dynamics/providers/resolution.rs")
            .contains("impl super::EnvironmentQuery for ResolvedEnvironment"),
        "the resolved-environment facet authority must remain"
    );
    assert!(
        source("src/simulation/kernel/component.rs").contains("fn latest_typed<T>("),
        "the contract-scoped typed kernel reader must remain"
    );
    assert!(
        source("../bindings/src/types/dynamics/burn.rs").contains("pub(crate) fn parse_frame("),
        "validated burn-frame parsing authority must remain"
    );
    assert!(
        !source("../bindings/src/types/dynamics/burn.rs").contains("#[expect(dead_code)]"),
        "dead-code suppression must not conceal binding helpers"
    );
    assert!(
        source("src/dynamics/center_manifold/map.rs").contains("fn full_to_reduced_state("),
        "private full-to-reduced center-manifold authority must remain"
    );
    assert!(
        !source("src/dynamics/center_manifold/map.rs").contains("#[allow(dead_code)]"),
        "dead-code suppression must not conceal center-manifold helpers"
    );
}

#[test]
fn raw_nrlmsis_evaluator_is_not_publicly_addressable() {
    let module = source("src/environment/atmosphere/nrlmsis21/mod.rs");

    for implementation_module in [
        "calc",
        "constants",
        "dfn",
        "gfn",
        "parameter_adapter",
        "params",
        "state",
        "tfn",
        "utils",
    ] {
        assert!(
            module.contains(&format!("mod {implementation_module};")),
            "NRLMSIS implementation module `{implementation_module}` must remain private behind the validated model facade"
        );
        assert!(
            !module.contains(&format!("pub mod {implementation_module};"))
                && !module.contains(&format!("pub(crate) mod {implementation_module};")),
            "NRLMSIS implementation module `{implementation_module}` became publicly addressable"
        );
    }

    assert!(
        module.contains("pub use api::{MsisInput, MsisModel, MsisOutput, SpaceWeather};"),
        "the validated NRLMSIS model facade must remain the public evaluation authority"
    );
    assert!(
        module.contains("pub use error::Nrlmsis21Error;"),
        "the typed NRLMSIS error contract must remain public"
    );
}
