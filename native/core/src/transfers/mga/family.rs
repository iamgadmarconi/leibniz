use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

use super::propagation::cross3;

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

#[derive(Debug, Clone)]
pub enum MgaLambertMode {
    GeometryDerived,
    AssignedFamilies(Vec<LambertFamily>),
}

impl Default for MgaLambertMode {
    fn default() -> Self {
        Self::GeometryDerived
    }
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

pub fn geometry_derived_family(r1: [f64; 3], r2: [f64; 3]) -> LambertFamily {
    let cross_z = cross3(r1, r2)[2];
    let pagmo_long_way = cross_z <= 0.0;
    let solver_flips = cross_z < 0.0;
    let path = if pagmo_long_way == solver_flips {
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
