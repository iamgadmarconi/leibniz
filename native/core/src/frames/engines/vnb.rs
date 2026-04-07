use std::collections::HashMap;

use super::{
    super::spec::{
        FrameCapabilities, FrameDescriptor, FrameId, expect_no_frame_params, normalize_body_name,
    },
    FrameTransformResult,
};
use crate::{
    errors::LeibnizResult,
    frames::{FrameContext, FrameParamValue, FrameSpec, vnb_basis_from_rv},
    spice::SpiceBackend,
};

pub(crate) const fn descriptor() -> FrameDescriptor {
    FrameDescriptor {
        id: FrameId::Vnb,
        id_name: "vnb",
        accepted_params: &[],
        capabilities: FrameCapabilities {
            flat_transform: false,
            requires_time_context: true,
        },
        parse_spec,
        transform,
        flat_transform: None,
    }
}

fn parse_spec(
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
) -> LeibnizResult<FrameSpec> {
    expect_no_frame_params(FrameId::Vnb, frame_params)?;
    Ok(FrameSpec::Vnb {
        reference_body: normalize_body_name(reference_body, "reference_body")?,
    })
}

fn transform(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    super::local_orbital::transform_local_orbital("vnb", vnb_basis_from_rv, spice, spec, ctx)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::norm3;

    #[test]
    fn vnb_basis_is_orthonormal_for_circular_orbit() {
        // Circular orbit in x-y plane
        let r = [7000.0_f64, 0.0, 0.0];
        let v = [0.0, 7.5, 0.0];
        let basis = vnb_basis_from_rv(r, v);

        // Each row should be a unit vector
        for row in &basis {
            let n = norm3(*row);
            assert!((n - 1.0).abs() < 1e-12, "row norm = {n}");
        }

        // Rows should be mutually orthogonal
        let dot_vn =
            basis[0][0] * basis[1][0] + basis[0][1] * basis[1][1] + basis[0][2] * basis[1][2];
        let dot_vb =
            basis[0][0] * basis[2][0] + basis[0][1] * basis[2][1] + basis[0][2] * basis[2][2];
        let dot_nb =
            basis[1][0] * basis[2][0] + basis[1][1] * basis[2][1] + basis[1][2] * basis[2][2];
        assert!(dot_vn.abs() < 1e-12);
        assert!(dot_vb.abs() < 1e-12);
        assert!(dot_nb.abs() < 1e-12);
    }

    #[test]
    fn vnb_v_axis_aligns_with_velocity() {
        let r = [7000.0_f64, 0.0, 0.0];
        let v = [0.0, 7.5, 0.0];
        let basis = vnb_basis_from_rv(r, v);
        // V-hat should point along +y (velocity direction)
        assert!((basis[0][0]).abs() < 1e-12);
        assert!((basis[0][1] - 1.0).abs() < 1e-12);
        assert!((basis[0][2]).abs() < 1e-12);
    }

    #[test]
    fn vnb_identity_for_degenerate_velocity() {
        let r = [7000.0_f64, 0.0, 0.0];
        let v = [0.0, 0.0, 0.0];
        let basis = vnb_basis_from_rv(r, v);
        assert_eq!(basis, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }
}
