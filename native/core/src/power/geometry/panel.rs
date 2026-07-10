//! Panel-geometry spec home (P4): per-panel body-frame normals and
//! areas, plus the multi-panel array aggregate.
//!
//! FROZEN conventions: areas in m^2; `normal_b` is a body-frame UNIT
//! vector (the incidence single home in `power/geometry/incidence.rs`
//! consumes it per convention 9). Style follows `mission::power`:
//! private fields, `new(...)` returning `LeibnizResult<Self>` that
//! calls `validate()`, one getter per field. No serde/PyO3.

use crate::analysis::{LeibnizError, LeibnizResult};
use crate::mission::attitude::{validate_finite_positive, validate_name, validate_unit_vector};

/// A single solar panel: name, body-frame unit normal, collecting area.
///
/// `normal_b` is the panel unit normal expressed on BODY axes per frozen
/// convention 9: incidence = max(0, dot of `R(q_bi)` applied to
/// `normal_b` with the inertial sun direction), with `q_bi` the
/// scalar-first Hamilton body-to-inertial quaternion. Note that the
/// ANALYTIC pointing fallbacks in `power/geometry/pointing.rs`
/// deliberately ignore per-panel normals (legacy single-effective-normal
/// semantics — see that module's docs); because of that,
/// `evaluate_array_illumination` REJECTS a multi-panel array combined
/// with an analytic pointing source (it would over-collect power by
/// summing one shared incidence over every panel).
#[derive(Debug, Clone, PartialEq)]
pub struct PanelSpec {
    name: String,
    normal_b: [f64; 3],
    area_m2: f64,
}

impl PanelSpec {
    /// Build a validated panel spec.
    pub fn new(
        name: impl Into<String>,
        normal_b: [f64; 3],
        area_m2: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            name: name.into(),
            normal_b,
            area_m2,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate name, unit normal, and positive area.
    ///
    /// Reuses the shared `mission::attitude` validators: the name must
    /// be non-empty, `normal_b` must be a finite unit vector (built-in
    /// 1e-9 unit tolerance), and `area_m2` must be finite and strictly
    /// positive. Every rejection names the offending field and bound.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "panel")?;
        validate_unit_vector(self.normal_b, "panel normal_b")?;
        validate_finite_positive(self.area_m2, "panel area_m2")?;
        Ok(())
    }

    /// Panel name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Body-frame unit normal.
    pub fn normal_b(&self) -> [f64; 3] {
        self.normal_b
    }

    /// Collecting area, m^2.
    pub fn area_m2(&self) -> f64 {
        self.area_m2
    }
}

/// A multi-panel solar array: an ordered set of [`PanelSpec`]s.
#[derive(Debug, Clone, PartialEq)]
pub struct PanelArraySpec {
    panels: Vec<PanelSpec>,
}

impl PanelArraySpec {
    /// Build a validated panel array.
    pub fn new(panels: Vec<PanelSpec>) -> LeibnizResult<Self> {
        let spec = Self { panels };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the panel set (each panel plus aggregate constraints).
    ///
    /// The array must hold at least one panel; every member panel must
    /// itself validate; and panel names must be unique (mirroring the
    /// `LoadSpec` duplicate-transmitter rule in `mission::power`).
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.panels.is_empty() {
            return Err(LeibnizError::validation(
                "panel array must contain at least one panel".to_string(),
            ));
        }
        let mut seen: Vec<&str> = Vec::with_capacity(self.panels.len());
        for panel in &self.panels {
            panel.validate()?;
            let name = panel.name();
            if seen.contains(&name) {
                return Err(LeibnizError::validation(format!(
                    "duplicate panel name '{name}'"
                )));
            }
            seen.push(name);
        }
        Ok(())
    }

    /// The panels, in declaration order.
    pub fn panels(&self) -> &[PanelSpec] {
        &self.panels
    }

    /// Sum of the panel areas, m^2.
    ///
    /// Plain left-to-right accumulation in declaration order — fully
    /// deterministic (no RNG, no reordering), so replays are
    /// bit-identical.
    pub fn total_area_m2(&self) -> f64 {
        self.panels.iter().fold(0.0, |acc, p| acc + p.area_m2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_spec_round_trips_and_rejects_whitespace_name() {
        let panel = PanelSpec::new("px", [1.0, 0.0, 0.0], 2.5).expect("panel should build");
        assert_eq!(panel.name(), "px");
        assert_eq!(panel.normal_b(), [1.0, 0.0, 0.0]);
        assert_eq!(panel.area_m2(), 2.5);

        let err = PanelSpec::new("   ", [1.0, 0.0, 0.0], 2.5)
            .expect_err("whitespace-only name should reject")
            .to_string();
        assert!(err.contains("panel name"), "error '{err}' names the field");
    }

    /// The array cascade surfaces a bad member panel's OWN field
    /// message. A structurally bad `PanelSpec` cannot exist outside
    /// this module (constructor discipline), so the bad-member arm is
    /// exercised here with a struct literal.
    #[test]
    fn array_validate_cascade_surfaces_member_field_message() {
        let bad = PanelSpec {
            name: "bad".to_string(),
            normal_b: [0.0, 0.0, 2.0],
            area_m2: 1.0,
        };
        let array = PanelArraySpec { panels: vec![bad] };
        let err = array
            .validate()
            .expect_err("bad member should fail the cascade")
            .to_string();
        assert!(
            err.contains("panel normal_b"),
            "error '{err}' should carry the member's own field message"
        );
    }

    #[test]
    fn panel_array_preserves_declaration_order() {
        let a = PanelSpec::new("a", [1.0, 0.0, 0.0], 1.0).expect("a builds");
        let b = PanelSpec::new("b", [0.0, 1.0, 0.0], 2.0).expect("b builds");
        let array = PanelArraySpec::new(vec![a.clone(), b.clone()]).expect("array builds");
        assert_eq!(array.panels(), &[a, b]);
    }
}
