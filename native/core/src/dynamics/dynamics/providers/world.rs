use std::{collections::BTreeSet, sync::Arc};

use super::spec::MAX_PROVIDER_SAMPLE_POINTS;
use crate::{
    environment::frames::frame::{FrameAxes, InertialAxes},
    mission::scenario::{BodyRegistryKey, ScenarioSpec},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_strictly_increasing,
    },
};

/// Deterministic provider facets needed by one prepared execution path.
///
/// Metadata, vector, and rotation requirements are intentionally separate:
/// resolving body facts does not imply an ephemeris query, and resolving a
/// rotation does not silently add a translational provider.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub(crate) struct ProviderRequirements {
    metadata_bodies: BTreeSet<BodyRegistryKey>,
    vector_bodies: BTreeSet<BodyRegistryKey>,
    rotation_bodies: BTreeSet<BodyRegistryKey>,
}

impl ProviderRequirements {
    pub(crate) fn extend(&mut self, other: &Self) {
        self.metadata_bodies
            .extend(other.metadata_bodies.iter().cloned());
        self.vector_bodies
            .extend(other.vector_bodies.iter().cloned());
        self.rotation_bodies
            .extend(other.rotation_bodies.iter().cloned());
    }

    pub(crate) fn with_metadata_body(mut self, body_id: &BodyRegistryKey) -> Self {
        self.metadata_bodies.insert(body_id.clone());
        self
    }

    pub(crate) fn with_vector_body(mut self, body_id: &BodyRegistryKey) -> Self {
        self.metadata_bodies.insert(body_id.clone());
        self.vector_bodies.insert(body_id.clone());
        self
    }

    pub(crate) fn with_rotation_body(mut self, body_id: &BodyRegistryKey) -> Self {
        self.metadata_bodies.insert(body_id.clone());
        self.rotation_bodies.insert(body_id.clone());
        self
    }

    pub(crate) fn metadata_bodies(&self) -> &BTreeSet<BodyRegistryKey> {
        &self.metadata_bodies
    }

    pub(crate) fn vector_bodies(&self) -> &BTreeSet<BodyRegistryKey> {
        &self.vector_bodies
    }

    pub(crate) fn rotation_bodies(&self) -> &BTreeSet<BodyRegistryKey> {
        &self.rotation_bodies
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.metadata_bodies.is_empty()
            && self.vector_bodies.is_empty()
            && self.rotation_bodies.is_empty()
    }
}

/// Narrow, force-model-free world needed to materialize runtime providers.
///
/// The ordered catalog preserves scenario identity for deterministic
/// projections. Provider requirements contain canonical body identities, so
/// positional/index semantics never cross this boundary.
#[derive(Debug, Clone)]
pub(crate) struct ProviderWorldSpec {
    inertial_axes: InertialAxes,
    epoch_et: Option<f64>,
    central_body_id: Option<BodyRegistryKey>,
    ordered_body_catalog: Arc<[BodyRegistryKey]>,
    sample_grid: Arc<[f64]>,
    requirements: ProviderRequirements,
}

impl ProviderWorldSpec {
    pub(crate) fn from_scenario(
        scenario: &ScenarioSpec,
        sample_grid: Arc<[f64]>,
        requirements: ProviderRequirements,
    ) -> LeibnizResult<Self> {
        scenario.validate()?;
        let inertial_axes = match FrameAxes::from_spice_name(scenario.frame()) {
            Ok(FrameAxes::Inertial(axes)) => axes,
            _ => {
                return Err(LeibnizError::validation(format!(
                    "provider world frame '{}' is not a recognised inertial frame",
                    scenario.frame()
                )));
            }
        };
        validate_sample_grid(&sample_grid)?;

        Ok(Self {
            inertial_axes,
            epoch_et: scenario.epoch_et(),
            central_body_id: scenario.central_body().cloned(),
            ordered_body_catalog: Arc::from(scenario.body_ids()),
            sample_grid,
            requirements,
        })
    }

    pub(crate) fn inertial_axes(&self) -> InertialAxes {
        self.inertial_axes
    }

    pub(crate) fn epoch_et(&self) -> Option<f64> {
        self.epoch_et
    }

    pub(crate) fn central_body_id(&self) -> Option<&BodyRegistryKey> {
        self.central_body_id.as_ref()
    }

    pub(crate) fn ordered_body_catalog(&self) -> &[BodyRegistryKey] {
        &self.ordered_body_catalog
    }

    pub(crate) fn sample_grid(&self) -> &[f64] {
        &self.sample_grid
    }

    pub(crate) fn requirements(&self) -> &ProviderRequirements {
        &self.requirements
    }
}

fn validate_sample_grid(sample_grid: &[f64]) -> LeibnizResult<()> {
    if sample_grid.is_empty() {
        return Err(LeibnizError::validation(
            "provider world sample_grid must contain at least one time",
        ));
    }
    if sample_grid.len() > MAX_PROVIDER_SAMPLE_POINTS {
        return Err(LeibnizError::validation(format!(
            "provider world sample_grid has {} entries, exceeding ceiling {MAX_PROVIDER_SAMPLE_POINTS}",
            sample_grid.len()
        )));
    }
    if sample_grid.len() == 1 && !sample_grid[0].is_finite() {
        return Err(LeibnizError::validation(
            "provider world sample_grid must contain only finite times",
        ));
    }
    require_strictly_increasing(sample_grid, "provider world sample_grid")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::scenario::DynamicsSpec;

    #[test]
    fn provider_requirements_iterate_in_canonical_order() {
        let requirements = ProviderRequirements::default()
            .with_vector_body(&BodyRegistryKey::from_static("sun"))
            .with_vector_body(&BodyRegistryKey::from_static("earth"))
            .with_vector_body(&BodyRegistryKey::from_static("moon"));

        let ordered = requirements
            .vector_bodies()
            .iter()
            .map(BodyRegistryKey::as_str)
            .collect::<Vec<_>>();

        assert_eq!(ordered, ["earth", "moon", "sun"]);
    }

    #[test]
    fn provider_requirements_extend_preserves_distinct_facets() {
        let earth = BodyRegistryKey::from_static("earth");
        let moon = BodyRegistryKey::from_static("moon");
        let mut requirements = ProviderRequirements::default().with_metadata_body(&earth);
        requirements.extend(&ProviderRequirements::default().with_rotation_body(&moon));

        assert!(requirements.metadata_bodies().contains(&earth));
        assert!(requirements.metadata_bodies().contains(&moon));
        assert!(requirements.rotation_bodies().contains(&moon));
        assert!(!requirements.vector_bodies().contains(&moon));
    }

    #[test]
    fn provider_world_preserves_original_body_catalog_order() {
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            None,
            Some(BodyRegistryKey::from_static("earth")),
            vec![
                BodyRegistryKey::from_static("earth"),
                BodyRegistryKey::from_static("sun"),
                BodyRegistryKey::from_static("moon"),
            ],
            Vec::new(),
        )
        .expect("scenario should validate");

        let world = ProviderWorldSpec::from_scenario(
            &scenario,
            Arc::from([0.0, 60.0]),
            ProviderRequirements::default(),
        )
        .expect("provider world should build");

        assert_eq!(world.ordered_body_catalog(), scenario.body_ids());
    }

    #[test]
    fn provider_world_rejects_oversized_sample_grid() {
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            None,
            Some(BodyRegistryKey::from_static("earth")),
            vec![BodyRegistryKey::from_static("earth")],
            Vec::new(),
        )
        .expect("scenario should validate");
        let sample_grid = Arc::<[f64]>::from(vec![0.0; MAX_PROVIDER_SAMPLE_POINTS + 1]);

        let error = ProviderWorldSpec::from_scenario(
            &scenario,
            sample_grid,
            ProviderRequirements::default(),
        )
        .expect_err("oversized provider work must fail");

        assert!(error.to_string().contains("exceeding ceiling"));
    }
}
