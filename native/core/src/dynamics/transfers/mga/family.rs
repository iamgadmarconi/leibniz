use crate::{
    dynamics::transfers::lambert::types::{MultiRevBranch, TransferPath},
    math::numerics::math::{cross3, dot3},
};

/// Discrete Lambert-family choice for a leg.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LambertFamily {
    pub revolutions: usize,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

impl LambertFamily {
    pub fn label(self) -> String {
        format!(
            "{} rev, {}, {}",
            self.revolutions,
            self.path.as_str(),
            self.branch.as_str(),
        )
    }
}

#[derive(Debug, Clone, Default)]
pub enum MgaLambertMode {
    #[default]
    GeometryDerived,
    AssignedFamilies(Vec<LambertFamily>),
}

#[derive(Debug, Clone)]
pub struct MgaFamilySearchOptions {
    pub max_revolutions: usize,
    pub allow_short_way: bool,
    pub allow_long_way: bool,
    pub allow_right_branch: bool,
    pub allow_left_branch: bool,
    pub max_family_combinations: usize,
}

impl Default for MgaFamilySearchOptions {
    fn default() -> Self {
        Self {
            max_revolutions: 0,
            allow_short_way: true,
            allow_long_way: false,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 256,
        }
    }
}

pub fn default_lambert_family() -> LambertFamily {
    LambertFamily {
        revolutions: 0,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    }
}

/// Derive the zero-revolution Lambert family whose arc continues the sense of
/// motion given by `orbit_normal` (an angular-momentum direction, `r x v`).
///
/// The prograde sense is measured against the physical orbit normal rather
/// than the working frame's +z axis, so the choice is frame-agnostic; for
/// near-ecliptic prograde bodies in ECLIPJ2000 it reproduces the PaGMO/GTOP
/// convention (prograde about ecliptic north). When the transfer plane is
/// perpendicular to `orbit_normal` (or the normal is degenerate) the sense is
/// genuinely ambiguous and the frame-z convention is kept as the tiebreak.
///
/// The solver labels ShortWay/LongWay relative to its own frame-z prograde
/// convention, which flips whenever `cross(r1, r2)` points below the frame's
/// equator; the mapping below compensates so the requested physical arc comes
/// back out.
pub fn geometry_derived_family(
    r1: [f64; 3],
    r2: [f64; 3],
    orbit_normal: [f64; 3],
) -> LambertFamily {
    let cross = cross3(r1, r2);
    let mut prograde_sense = dot3(cross, orbit_normal);
    if prograde_sense == 0.0 || !prograde_sense.is_finite() {
        prograde_sense = cross[2];
    }
    let wants_long_way = prograde_sense <= 0.0;
    let solver_flips = cross[2] < 0.0;
    let path = if wants_long_way == solver_flips {
        TransferPath::ShortWay
    } else {
        TransferPath::LongWay
    };
    LambertFamily {
        revolutions: 0,
        path,
        branch: MultiRevBranch::Right,
    }
}

pub fn enumerate_leg_families(search: &MgaFamilySearchOptions) -> Vec<LambertFamily> {
    let mut families = Vec::new();

    if search.allow_short_way {
        families.push(LambertFamily {
            revolutions: 0,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        });
    }
    if search.allow_long_way {
        families.push(LambertFamily {
            revolutions: 0,
            path: TransferPath::LongWay,
            branch: MultiRevBranch::Right,
        });
    }

    for revolutions in 1..=search.max_revolutions {
        for path in [TransferPath::ShortWay, TransferPath::LongWay] {
            let path_allowed = match path {
                TransferPath::ShortWay => search.allow_short_way,
                TransferPath::LongWay => search.allow_long_way,
            };
            if !path_allowed {
                continue;
            }
            for branch in [MultiRevBranch::Right, MultiRevBranch::Left] {
                let branch_allowed = match branch {
                    MultiRevBranch::Right => search.allow_right_branch,
                    MultiRevBranch::Left => search.allow_left_branch,
                };
                if branch_allowed {
                    families.push(LambertFamily {
                        revolutions,
                        path,
                        branch,
                    });
                }
            }
        }
    }

    families
}

pub fn enumerate_family_assignments(
    n_legs: usize,
    leg_families: &[LambertFamily],
    max_assignments: usize,
) -> Vec<Vec<LambertFamily>> {
    let limit = max_assignments.max(1);
    let mut assignments = Vec::new();
    let mut current = Vec::with_capacity(n_legs);
    enumerate_family_assignments_recursive(
        n_legs,
        leg_families,
        limit,
        &mut current,
        &mut assignments,
    );
    assignments
}

fn enumerate_family_assignments_recursive(
    n_legs: usize,
    leg_families: &[LambertFamily],
    max_assignments: usize,
    current: &mut Vec<LambertFamily>,
    assignments: &mut Vec<Vec<LambertFamily>>,
) {
    if assignments.len() >= max_assignments {
        return;
    }
    if current.len() == n_legs {
        assignments.push(current.clone());
        return;
    }
    for family in leg_families {
        if assignments.len() >= max_assignments {
            return;
        }
        current.push(*family);
        enumerate_family_assignments_recursive(
            n_legs,
            leg_families,
            max_assignments,
            current,
            assignments,
        );
        current.pop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const R1: [f64; 3] = [1.0, 0.0, 0.0];
    const R2: [f64; 3] = [0.0, 1.0, 0.1];

    #[test]
    fn prograde_orbit_normal_matches_frame_z_convention() {
        // cross(R1, R2) points up: short way both by geometry and by the
        // legacy frame-z rule.
        let family = geometry_derived_family(R1, R2, [0.0, 0.0, 1.0]);
        assert_eq!(family.path, TransferPath::ShortWay);
    }

    #[test]
    fn retrograde_orbit_normal_flips_the_path() {
        let prograde = geometry_derived_family(R1, R2, [0.0, 0.0, 1.0]);
        let retrograde = geometry_derived_family(R1, R2, [0.0, 0.0, -1.0]);
        assert_ne!(prograde.path, retrograde.path);
    }

    #[test]
    fn tilted_prograde_normal_matches_upright_normal() {
        // A realistic slightly-inclined orbit normal must not change the
        // family relative to the exact frame-z reference.
        let upright = geometry_derived_family(R1, R2, [0.0, 0.0, 1.0]);
        let tilted = geometry_derived_family(R1, R2, [0.05, -0.03, 1.0]);
        assert_eq!(upright.path, tilted.path);
    }

    #[test]
    fn degenerate_orbit_normal_falls_back_to_frame_z() {
        let fallback = geometry_derived_family(R1, R2, [0.0; 3]);
        let reference = geometry_derived_family(R1, R2, [0.0, 0.0, 1.0]);
        assert_eq!(fallback.path, reference.path);

        let non_finite = geometry_derived_family(R1, R2, [f64::NAN, 0.0, 0.0]);
        assert_eq!(non_finite.path, reference.path);
    }
}
