use crate::{
    math::numerics::quaternion::{Quat, quat_normalize},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};

/// Decoded owned view of a rigid-body flat state (the only module besides
/// `runtime/rigid_body_layout.rs` allowed to know block offsets).
///
/// Conventions: `q_bi` is the scalar-first Hamilton body-to-inertial
/// quaternion `[qw, qx, qy, qz]` (home: `math/numerics/quaternion.rs`).
/// Units: position km, velocity km/s, mass kg, omega rad/s, wheel momenta
/// N*m*s, gimbal angles rad.
#[derive(Debug, Clone)]
pub(crate) struct RigidBodyState {
    pub position_km: [f64; 3],
    pub velocity_km_s: [f64; 3],
    pub mass_kg: Option<f64>,
    pub q_bi: Quat,
    pub omega_b_rad_s: [f64; 3],
    pub wheel_momenta_nms: Vec<f64>,
    pub gimbal_angles_rad: Vec<f64>,
}

impl RigidBodyState {
    /// Decode a flat state vector. Structural only: the quaternion is NOT
    /// required to be unit-norm (the RHS operates on drifting norms).
    /// Attitude-only layouts fill position/velocity with zeros and mass with
    /// `None`.
    pub(crate) fn decode(layout: RigidBodyLayout, y: &[f64]) -> LeibnizResult<Self> {
        if y.len() != layout.dim() {
            return Err(LeibnizError::validation(format!(
                "rigid-body state vector length {} does not match layout dimension {}",
                y.len(),
                layout.dim()
            )));
        }
        let (position_km, velocity_km_s, mass_kg) = if layout.coupled() {
            (
                [y[0], y[1], y[2]],
                [y[3], y[4], y[5]],
                layout.mass_index().map(|index| y[index]),
            )
        } else {
            ([0.0; 3], [0.0; 3], None)
        };
        let wheels = layout.wheel_offset();
        let gimbals = layout.gimbal_offset();
        Ok(Self {
            position_km,
            velocity_km_s,
            mass_kg,
            q_bi: read_quat(layout, y),
            omega_b_rad_s: read_omega(layout, y),
            wheel_momenta_nms: y[wheels..gimbals].to_vec(),
            gimbal_angles_rad: y[gimbals..layout.dim()].to_vec(),
        })
    }

    /// Encode into a freshly allocated flat state vector of `layout.dim()`.
    #[cfg(test)]
    pub(crate) fn encode(&self, layout: RigidBodyLayout) -> LeibnizResult<Vec<f64>> {
        let mut out = vec![0.0; layout.dim()];
        self.encode_into(layout, &mut out)?;
        Ok(out)
    }

    /// Encode into a caller-provided slice of exactly `layout.dim()` values.
    #[cfg(test)]
    pub(crate) fn encode_into(
        &self,
        layout: RigidBodyLayout,
        out: &mut [f64],
    ) -> LeibnizResult<()> {
        if out.len() != layout.dim() {
            return Err(LeibnizError::validation(format!(
                "rigid-body encode buffer length {} does not match layout dimension {}",
                out.len(),
                layout.dim()
            )));
        }
        if self.wheel_momenta_nms.len() != layout.wheel_count() {
            return Err(LeibnizError::validation(format!(
                "rigid-body wheel momenta length {} does not match layout wheel count {}",
                self.wheel_momenta_nms.len(),
                layout.wheel_count()
            )));
        }
        if self.gimbal_angles_rad.len() != layout.gimbal_count() {
            return Err(LeibnizError::validation(format!(
                "rigid-body gimbal angles length {} does not match layout gimbal count {}",
                self.gimbal_angles_rad.len(),
                layout.gimbal_count()
            )));
        }
        if self.mass_kg.is_some() != layout.has_mass() {
            return Err(LeibnizError::validation(
                "rigid-body mass presence must match the layout mass block",
            ));
        }
        if layout.coupled() {
            out[0..3].copy_from_slice(&self.position_km);
            out[3..6].copy_from_slice(&self.velocity_km_s);
            if let (Some(index), Some(mass_kg)) = (layout.mass_index(), self.mass_kg) {
                out[index] = mass_kg;
            }
        }
        let quat = layout.quat_offset();
        out[quat..quat + 4].copy_from_slice(&self.q_bi);
        let omega = layout.omega_offset();
        out[omega..omega + 3].copy_from_slice(&self.omega_b_rad_s);
        let wheels = layout.wheel_offset();
        out[wheels..wheels + layout.wheel_count()].copy_from_slice(&self.wheel_momenta_nms);
        let gimbals = layout.gimbal_offset();
        out[gimbals..gimbals + layout.gimbal_count()].copy_from_slice(&self.gimbal_angles_rad);
        Ok(())
    }
}

/// Zero-copy hot-path reader for the quaternion block. Assumes
/// `y.len() == layout.dim()` (callers validate once per RHS call).
#[inline]
pub(crate) fn read_quat(layout: RigidBodyLayout, y: &[f64]) -> Quat {
    debug_assert_eq!(y.len(), layout.dim());
    let offset = layout.quat_offset();
    [y[offset], y[offset + 1], y[offset + 2], y[offset + 3]]
}

/// Zero-copy hot-path reader for the body angular rate block (rad/s).
#[inline]
pub(crate) fn read_omega(layout: RigidBodyLayout, y: &[f64]) -> [f64; 3] {
    debug_assert_eq!(y.len(), layout.dim());
    let offset = layout.omega_offset();
    [y[offset], y[offset + 1], y[offset + 2]]
}

/// Zero-copy hot-path reader for the wheel momenta block (N*m*s).
#[inline]
pub(crate) fn read_wheel_momenta(layout: RigidBodyLayout, y: &[f64]) -> &[f64] {
    debug_assert_eq!(y.len(), layout.dim());
    &y[layout.wheel_offset()..layout.gimbal_offset()]
}

/// Zero-copy hot-path reader for the gimbal angle block (rad).
#[inline]
pub(crate) fn read_gimbal_angles(layout: RigidBodyLayout, y: &[f64]) -> &[f64] {
    debug_assert_eq!(y.len(), layout.dim());
    &y[layout.gimbal_offset()..layout.dim()]
}

/// Zero-copy view of the leading translational block: `None` for
/// attitude-only layouts, length 6 (or 7 with mass) when coupled.
#[inline]
pub(crate) fn translational_block(layout: RigidBodyLayout, y: &[f64]) -> Option<&[f64]> {
    debug_assert_eq!(y.len(), layout.dim());
    if layout.coupled() {
        Some(&y[..layout.translational_dim()])
    } else {
        None
    }
}

/// Read the quaternion block and project it onto the unit sphere; errors when
/// the stored norm is degenerate (zero or non-finite).
pub(crate) fn normalized_quat(layout: RigidBodyLayout, y: &[f64]) -> LeibnizResult<Quat> {
    quat_normalize(read_quat(layout, y))
        .ok_or_else(|| LeibnizError::validation("rigid-body quaternion norm is degenerate"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::quaternion::quat_norm;

    fn layout(coupled: bool, has_mass: bool, wheels: u8, gimbals: u8) -> RigidBodyLayout {
        RigidBodyLayout::new(coupled, has_mass, wheels, gimbals).expect("layout should build")
    }

    /// Distinct, exactly-representable values for every slot of `dim`.
    fn stimulus(dim: usize) -> Vec<f64> {
        (0..dim).map(|i| 1.0 + i as f64 * 0.25).collect()
    }

    fn assert_struct_matches_slice(
        state: &RigidBodyState,
        layout: RigidBodyLayout,
        y: &[f64],
        label: &str,
    ) {
        if layout.coupled() {
            assert_eq!(state.position_km, [y[0], y[1], y[2]], "{label}: position");
            assert_eq!(state.velocity_km_s, [y[3], y[4], y[5]], "{label}: velocity");
        } else {
            assert_eq!(
                state.position_km, [0.0; 3],
                "{label}: attitude-only position"
            );
            assert_eq!(
                state.velocity_km_s, [0.0; 3],
                "{label}: attitude-only velocity"
            );
        }
        assert_eq!(
            state.mass_kg,
            layout.mass_index().map(|index| y[index]),
            "{label}: mass"
        );
        assert_eq!(state.q_bi, read_quat(layout, y), "{label}: quaternion");
        assert_eq!(state.omega_b_rad_s, read_omega(layout, y), "{label}: omega");
        assert_eq!(
            state.wheel_momenta_nms.as_slice(),
            read_wheel_momenta(layout, y),
            "{label}: wheel momenta"
        );
        assert_eq!(
            state.gimbal_angles_rad.as_slice(),
            &y[layout.gimbal_offset()..],
            "{label}: gimbal angles"
        );
        match translational_block(layout, y) {
            Some(block) => {
                assert!(layout.coupled(), "{label}: block only when coupled");
                assert_eq!(
                    block.len(),
                    layout.translational_dim(),
                    "{label}: block len"
                );
                assert_eq!(&block[0..3], &state.position_km, "{label}: block position");
                assert_eq!(
                    &block[3..6],
                    &state.velocity_km_s,
                    "{label}: block velocity"
                );
            }
            None => assert!(!layout.coupled(), "{label}: no block when attitude-only"),
        }
    }

    #[test]
    fn codec_roundtrips_bit_exactly_for_all_modes() {
        let cases = [
            ("coupled+mass+wheels+gimbals", layout(true, true, 3, 2)),
            ("coupled without mass", layout(true, false, 2, 0)),
            ("attitude-only", layout(false, false, 0, 0)),
        ];
        for (label, layout) in cases {
            let y = stimulus(layout.dim());
            let state = RigidBodyState::decode(layout, &y).expect("decode should succeed");
            assert_struct_matches_slice(&state, layout, &y, label);

            // encode(decode(y)) == y bit-exactly.
            let encoded = state.encode(layout).expect("encode should succeed");
            assert_eq!(encoded, y, "{label}: encode/decode roundtrip");

            // encode_into agrees bit-exactly with encode.
            let mut buffer = vec![f64::NAN; layout.dim()];
            state
                .encode_into(layout, &mut buffer)
                .expect("encode_into should succeed");
            assert_eq!(buffer, y, "{label}: encode_into roundtrip");

            // decode(encode(state)) preserves every field bit-exactly.
            let round_tripped =
                RigidBodyState::decode(layout, &encoded).expect("re-decode should succeed");
            assert_eq!(round_tripped.position_km, state.position_km, "{label}");
            assert_eq!(round_tripped.velocity_km_s, state.velocity_km_s, "{label}");
            assert_eq!(round_tripped.mass_kg, state.mass_kg, "{label}");
            assert_eq!(round_tripped.q_bi, state.q_bi, "{label}");
            assert_eq!(round_tripped.omega_b_rad_s, state.omega_b_rad_s, "{label}");
            assert_eq!(
                round_tripped.wheel_momenta_nms, state.wheel_momenta_nms,
                "{label}"
            );
            assert_eq!(
                round_tripped.gimbal_angles_rad, state.gimbal_angles_rad,
                "{label}"
            );
        }
    }

    #[test]
    fn codec_rejects_wrong_length_and_mismatched_blocks() {
        let layout = layout(true, true, 2, 1);
        assert_eq!(layout.dim(), 17);

        // decode: wrong vector length (short and long).
        assert!(RigidBodyState::decode(layout, &stimulus(16)).is_err());
        assert!(RigidBodyState::decode(layout, &stimulus(18)).is_err());

        let valid = RigidBodyState::decode(layout, &stimulus(17)).expect("decode should succeed");

        // encode: wrong wheel Vec length.
        let mut wrong_wheels = valid.clone();
        wrong_wheels.wheel_momenta_nms = vec![0.1];
        let err = wrong_wheels
            .encode(layout)
            .expect_err("wheel length mismatch must fail");
        assert!(err.to_string().contains("wheel"), "unexpected error: {err}");

        // encode: wrong gimbal Vec length.
        let mut wrong_gimbals = valid.clone();
        wrong_gimbals.gimbal_angles_rad = Vec::new();
        assert!(wrong_gimbals.encode(layout).is_err());

        // encode: missing mass on a mass-carrying layout.
        let mut missing_mass = valid.clone();
        missing_mass.mass_kg = None;
        let err = missing_mass
            .encode(layout)
            .expect_err("missing mass must fail");
        assert!(err.to_string().contains("mass"), "unexpected error: {err}");

        // encode: mass supplied on a layout without a mass block.
        let massless = RigidBodyLayout::new(true, false, 2, 1).expect("layout should build");
        let mut extra_mass = valid.clone();
        extra_mass.mass_kg = Some(10.0);
        assert!(extra_mass.encode(massless).is_err());

        // encode_into: wrong output buffer length.
        let mut short_buffer = vec![0.0; 16];
        assert!(valid.encode_into(layout, &mut short_buffer).is_err());
    }

    #[test]
    fn normalized_quat_projects_and_rejects_degenerate() {
        let layout = layout(false, false, 0, 0);

        // A quaternion scaled by 1.5 projects back onto the unit sphere.
        let scale = 1.5;
        let y = [
            0.5 * scale,
            0.5 * scale,
            0.5 * scale,
            0.5 * scale,
            0.01,
            -0.02,
            0.003,
        ];
        let unit = normalized_quat(layout, &y).expect("scaled quat should normalize");
        assert!(
            (quat_norm(unit) - 1.0).abs() <= 1.0e-15,
            "normalized quat norm error {:e} > 1e-15",
            (quat_norm(unit) - 1.0).abs()
        );
        assert_eq!(unit, [0.5, 0.5, 0.5, 0.5]);

        // An all-zero quaternion block is degenerate.
        let zeros = [0.0, 0.0, 0.0, 0.0, 0.01, -0.02, 0.003];
        let err = normalized_quat(layout, &zeros).expect_err("zero quat must fail");
        assert!(
            err.to_string().contains("degenerate"),
            "unexpected error: {err}"
        );

        // decode is structural only: it must NOT reject non-unit quaternions.
        let decoded = RigidBodyState::decode(layout, &y).expect("decode accepts drifting norms");
        assert_eq!(decoded.q_bi, [0.75, 0.75, 0.75, 0.75]);
    }
}
