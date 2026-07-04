use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Block layout for `StateLayout::RigidBody` flat state vectors.
/// Canonical order: [r(3 km), v(3 km/s)] [m kg] [q(4), omega(3 rad/s)]
/// [h_wheels(N, N*m*s)] [delta_gimbals(M, rad)].
/// Attitude-only (`coupled == false`) drops the translational and mass blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RigidBodyLayout {
    coupled: bool,
    has_mass: bool,
    wheel_count: u8,
    gimbal_count: u8,
}

impl RigidBodyLayout {
    /// Build a layout. The mass block is only meaningful when the
    /// translational block is present, so `has_mass && !coupled` is rejected.
    /// Wheel/gimbal counts are validated at the dynamics layer (M1).
    pub fn new(
        coupled: bool,
        has_mass: bool,
        wheel_count: u8,
        gimbal_count: u8,
    ) -> LeibnizResult<Self> {
        if has_mass && !coupled {
            return Err(LeibnizError::validation(
                "rigid-body mass block requires coupled translational dynamics",
            ));
        }
        Ok(Self {
            coupled,
            has_mass,
            wheel_count,
            gimbal_count,
        })
    }

    pub const fn coupled(self) -> bool {
        self.coupled
    }

    pub const fn has_mass(self) -> bool {
        self.has_mass
    }

    pub const fn wheel_count(self) -> usize {
        self.wheel_count as usize
    }

    pub const fn gimbal_count(self) -> usize {
        self.gimbal_count as usize
    }

    /// Length of the leading translational block: 6 (+1 for mass) when
    /// coupled, 0 for attitude-only layouts.
    pub const fn translational_dim(self) -> usize {
        if self.coupled {
            6 + self.has_mass as usize
        } else {
            0
        }
    }

    /// Total flat-state dimension.
    pub const fn dim(self) -> usize {
        self.translational_dim() + 7 + self.wheel_count() + self.gimbal_count()
    }

    /// Index of the mass entry, present only for coupled layouts with a
    /// mass block.
    pub const fn mass_index(self) -> Option<usize> {
        if self.coupled && self.has_mass {
            Some(6)
        } else {
            None
        }
    }

    /// Offset of the quaternion block `[qw, qx, qy, qz]`.
    pub const fn quat_offset(self) -> usize {
        self.translational_dim()
    }

    /// Offset of the body angular rate block (rad/s).
    pub const fn omega_offset(self) -> usize {
        self.quat_offset() + 4
    }

    /// Offset of the wheel momenta block (N*m*s).
    pub const fn wheel_offset(self) -> usize {
        self.omega_offset() + 3
    }

    /// Offset of the gimbal angle block (rad).
    pub const fn gimbal_offset(self) -> usize {
        self.wheel_offset() + self.wheel_count()
    }
}

#[cfg(test)]
mod tests {
    use super::RigidBodyLayout;
    use crate::runtime::state_layout::StateLayout;

    #[test]
    fn layout_dims_and_offsets_cover_all_block_combinations() {
        for &(coupled, has_mass) in &[(true, false), (true, true), (false, false)] {
            for &wheel_count in &[0u8, 2, 4] {
                for &gimbal_count in &[0u8, 3] {
                    let layout = RigidBodyLayout::new(coupled, has_mass, wheel_count, gimbal_count)
                        .expect("valid layout combination should build");
                    let label = format!(
                        "coupled={coupled} has_mass={has_mass} wheels={wheel_count} \
                         gimbals={gimbal_count}"
                    );

                    // Hand-computed expectations, independent of the impl.
                    let translational = match (coupled, has_mass) {
                        (true, true) => 7,
                        (true, false) => 6,
                        (false, _) => 0,
                    };
                    let wheels = wheel_count as usize;
                    let gimbals = gimbal_count as usize;

                    assert_eq!(layout.coupled(), coupled, "{label}: coupled");
                    assert_eq!(layout.has_mass(), has_mass, "{label}: has_mass");
                    assert_eq!(layout.wheel_count(), wheels, "{label}: wheel_count");
                    assert_eq!(layout.gimbal_count(), gimbals, "{label}: gimbal_count");
                    assert_eq!(
                        layout.translational_dim(),
                        translational,
                        "{label}: translational_dim"
                    );
                    assert_eq!(
                        layout.dim(),
                        translational + 7 + wheels + gimbals,
                        "{label}: dim"
                    );
                    assert_eq!(
                        layout.mass_index(),
                        if coupled && has_mass { Some(6) } else { None },
                        "{label}: mass_index"
                    );
                    assert_eq!(layout.quat_offset(), translational, "{label}: quat_offset");
                    assert_eq!(
                        layout.omega_offset(),
                        translational + 4,
                        "{label}: omega_offset"
                    );
                    assert_eq!(
                        layout.wheel_offset(),
                        translational + 7,
                        "{label}: wheel_offset"
                    );
                    assert_eq!(
                        layout.gimbal_offset(),
                        translational + 7 + wheels,
                        "{label}: gimbal_offset"
                    );
                }
            }
        }

        // Spot checks with fully hand-computed literals.
        let coupled_mass_two_wheels =
            RigidBodyLayout::new(true, true, 2, 0).expect("layout should build");
        assert_eq!(coupled_mass_two_wheels.dim(), 16);
        assert_eq!(coupled_mass_two_wheels.quat_offset(), 7);
        assert_eq!(coupled_mass_two_wheels.omega_offset(), 11);
        assert_eq!(coupled_mass_two_wheels.wheel_offset(), 14);
        assert_eq!(coupled_mass_two_wheels.gimbal_offset(), 16);
        assert_eq!(coupled_mass_two_wheels.mass_index(), Some(6));

        let attitude_only = RigidBodyLayout::new(false, false, 0, 0).expect("layout should build");
        assert_eq!(attitude_only.dim(), 7);
        assert_eq!(attitude_only.quat_offset(), 0);
        assert_eq!(attitude_only.omega_offset(), 4);
        assert_eq!(attitude_only.wheel_offset(), 7);
        assert_eq!(attitude_only.gimbal_offset(), 7);
        assert_eq!(attitude_only.mass_index(), None);
    }

    #[test]
    fn layout_rejects_mass_without_coupling() {
        let err = RigidBodyLayout::new(false, true, 0, 0)
            .expect_err("mass block without coupling must be rejected");
        assert!(
            err.to_string().contains("coupled translational dynamics"),
            "unexpected error message: {err}"
        );
    }

    #[test]
    fn state_layout_expected_dim_delegates_to_rigid_body_layout() {
        let coupled = RigidBodyLayout::new(true, true, 2, 0).expect("layout should build");
        let attitude_only = RigidBodyLayout::new(false, false, 4, 3).expect("layout should build");

        assert_eq!(
            StateLayout::RigidBody(coupled).expected_dim(),
            Some(coupled.dim())
        );
        assert_eq!(StateLayout::RigidBody(coupled).expected_dim(), Some(16));
        assert_eq!(
            StateLayout::RigidBody(attitude_only).expected_dim(),
            Some(attitude_only.dim())
        );
        assert_eq!(
            StateLayout::RigidBody(attitude_only).expected_dim(),
            Some(14)
        );

        // Layouts with different counts are distinct under Eq.
        assert_ne!(
            StateLayout::RigidBody(coupled),
            StateLayout::RigidBody(attitude_only)
        );
        let two_wheels = RigidBodyLayout::new(true, true, 2, 0).expect("layout should build");
        let three_wheels = RigidBodyLayout::new(true, true, 3, 0).expect("layout should build");
        assert_eq!(coupled, two_wheels);
        assert_ne!(two_wheels, three_wheels);
    }
}
