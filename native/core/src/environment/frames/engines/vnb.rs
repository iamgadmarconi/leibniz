use super::FrameTransformResult;
use crate::{
    runtime::context::Context,
    runtime::errors::LeibnizResult,
    environment::frames::{FrameContext, vnb_basis_from_rv},
};

#[allow(dead_code)]
pub(crate) fn transform(
    ctx: &Context<'_>,
    frame: &crate::environment::frames::Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    super::local_orbital::transform_local_orbital("vnb", vnb_basis_from_rv, ctx, frame, frame_ctx)
}

#[cfg(test)]
mod tests {
    use crate::{environment::frames::vnb_basis_from_rv, math::numerics::math::norm3};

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
