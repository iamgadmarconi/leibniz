pub(crate) mod budget;
pub(crate) mod equilibria;
pub(crate) mod families;
pub(crate) mod manifolds;
pub(crate) mod normal_form;
pub mod service;
pub mod systems;

pub use budget::{
    Cr3bpWorkBudget, MAX_CR3BP_AXIS_SAMPLES, MAX_CR3BP_FAMILY_MEMBERS, MAX_CR3BP_INTEGRATOR_WORK,
    MAX_CR3BP_SAMPLE_ROWS,
};
pub use equilibria::{Cr3bpEquilibriumPoint, Cr3bpLibrationPointId, Cr3bpLinearModes};
pub use families::{Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest};
pub use manifolds::{
    Cr3bpManifoldDirection, Cr3bpManifoldIntegrator, Cr3bpManifoldRequest, Cr3bpManifoldResult,
};
pub use normal_form::{
    MAX_NORMAL_FORM_DEGREE, MAX_NORMAL_FORM_MONOMIAL_WORK, MAX_NORMAL_FORM_MONOMIALS,
    MIN_NORMAL_FORM_DEGREE, NormalFormDegree, PreparedCr3bpCenterManifold,
};
pub use service::{
    Cr3bpCenterManifoldLiftRequest, Cr3bpCenterManifoldLiftResult, Cr3bpCenterManifoldMapRequest,
    Cr3bpCenterManifoldMapResult, Cr3bpCenterManifoldRequest, Cr3bpCenterManifoldResult,
    Cr3bpHeteroclinicConnectionsRequest, Cr3bpLibrationPointsRequest, Cr3bpLibrationPointsResult,
    Cr3bpOrbitFamilyMember, Cr3bpOrbitFamilyRequest, Cr3bpOrbitFamilyResult,
    Cr3bpOrbitFamilyTarget, Cr3bpService, Cr3bpStateGeometryRequest, Cr3bpStateGeometryResult,
};
pub use systems::{
    Cr3bpDynamicSystem, Cr3bpSystemDescriptor, Cr3bpSystemId, Cr3bpSystemRegistry,
    list_named_systems, named_system,
};

#[cfg(test)]
mod service_boundary_tests {
    use super::{
        Cr3bpDynamicSystem, Cr3bpLibrationPointId, Cr3bpPeriodicOrbitFamily, Cr3bpZenith,
        NormalFormDegree, OrbitFamilySeedRequest, named_system,
    };
    use crate::{
        dynamics::center_manifold::types::{CenterManifoldSeedingStrategy, CenterSectionCoord},
        environment::{
            bodies::{BodyRegistry, BodyRegistryKey},
            frames::{FrameAxes, FrameOrigin},
            spice::SpiceBackend,
        },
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
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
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

    #[test]
    fn orbit_family_service_propagates_members_through_shared_boundary() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let system = Cr3bpDynamicSystem::from_static(
            &named_system("earth_moon").expect("earth_moon should resolve"),
        )
        .expect("registered CR3BP system should validate");
        let request = super::service::Cr3bpOrbitFamilyRequest {
            system: system.clone(),
            seed: OrbitFamilySeedRequest {
                mu: system.mu.raw(),
                family: Cr3bpPeriodicOrbitFamily::Lyapunov,
                libration_point: Cr3bpLibrationPointId::L1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: Cr3bpZenith::Northern,
                target_jacobi: None,
            },
            target: super::service::Cr3bpOrbitFamilyTarget::Auto,
            target_parameter: None,
            step_size: 0.02,
            max_members: 2,
            propagation_steps: 32,
        };

        let result = super::service::Cr3bpService::generate_orbit_family(request, ctx)
            .expect("orbit-family service should succeed");

        assert!(!result.members.is_empty());
        let first = &result.members[0].trajectory;
        assert_eq!(
            first.frame().origin,
            FrameOrigin::SystemBarycenter {
                primary: BodyRegistryKey::from_static("earth"),
                secondary: BodyRegistryKey::from_static("moon"),
            }
        );
        assert!(matches!(first.frame().axes, FrameAxes::Synodic { .. }));
    }

    #[test]
    fn orbit_family_service_accepts_dynamic_systems_through_shared_boundary() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = bodies.get("earth").expect("earth should resolve");
        let moon = bodies.get("moon").expect("moon should resolve");
        let system = Cr3bpDynamicSystem::from_bodies(earth, moon, 384_400.0).unwrap();
        assert!(system.named_id.is_none(), "from_bodies must remain dynamic");
        let request = super::service::Cr3bpOrbitFamilyRequest {
            system: system.clone(),
            seed: OrbitFamilySeedRequest {
                mu: system.mu.raw(),
                family: Cr3bpPeriodicOrbitFamily::Lyapunov,
                libration_point: Cr3bpLibrationPointId::L1,
                amplitude_x: Some(0.01),
                amplitude_y: None,
                amplitude_z: None,
                zenith: Cr3bpZenith::Northern,
                target_jacobi: None,
            },
            target: super::service::Cr3bpOrbitFamilyTarget::Auto,
            target_parameter: None,
            step_size: 0.02,
            max_members: 2,
            propagation_steps: 32,
        };

        let result = super::service::Cr3bpService::generate_orbit_family(request, ctx)
            .expect("orbit-family service should accept typed dynamic systems");

        assert!(!result.members.is_empty());
        let first = &result.members[0].trajectory;
        assert_eq!(
            first.frame().origin,
            FrameOrigin::SystemBarycenter {
                primary: BodyRegistryKey::from_static("earth"),
                secondary: BodyRegistryKey::from_static("moon"),
            }
        );
        assert!(matches!(first.frame().axes, FrameAxes::Synodic { .. }));
    }

    #[test]
    fn center_manifold_map_service_runs_from_typed_request_boundary() {
        let request = super::service::Cr3bpCenterManifoldMapRequest {
            system: Cr3bpDynamicSystem::from_static(
                &named_system("earth_moon").expect("earth_moon should resolve"),
            )
            .expect("registered CR3BP system should validate"),
            libration_point: Cr3bpLibrationPointId::L1,
            degree: NormalFormDegree::new(4).unwrap(),
            energy: 0.7,
            section_coord: CenterSectionCoord::Q3,
            seeding_strategy: Some(CenterManifoldSeedingStrategy::AxisAligned),
            n_seeds: Some(6),
            iterations: Some(2),
        };

        let result = super::service::Cr3bpService::generate_center_manifold_map(request)
            .expect("center-manifold map service should succeed");

        assert_eq!(result.map.section_coord, CenterSectionCoord::Q3);
        assert!(result.map.seed_count > 0);
        assert!(!result.map.points.is_empty());
    }

    #[test]
    fn public_cr3bp_surface_omits_legacy_helper_reexports() {
        let source = include_str!("mod.rs");
        let public_surface = source.split("#[cfg(test)]").next().unwrap_or(source);
        for helper in [
            "collinear_point_data,",
            "libration_point,",
            "libration_points,",
            "triangular_point_data,",
            "corrected_initial_condition,",
            "halo_seed,",
            "lyapunov_seed,",
            "vertical_seed,",
            "generate_manifold,",
        ] {
            assert!(
                !public_surface.contains(helper),
                "legacy helper '{helper}' should not be re-exported from native_core::cr3bp"
            );
        }
    }
}
