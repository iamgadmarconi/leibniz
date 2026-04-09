use std::sync::Arc;

use native_core::{
    dynamics::{
        DynamicsModel, DynamicsState, TranslationalState6, TypedDynamicsAdapter, cr3bp::Cr3bp,
        n_body::NBody, two_body::TwoBody,
    },
    state_layout::StateLayout,
};

fn rhs(model: &dyn DynamicsModel, t: f64, state: &[f64]) -> Vec<f64> {
    let mut dy = vec![0.0; model.dim()];
    model.rhs(t, state, &mut dy).expect("rhs should succeed");
    dy
}

#[test]
fn translational_state6_round_trips_through_flat_state() {
    let state = TranslationalState6 {
        position: [7000.0, -120.0, 35.0],
        velocity: [0.5, 7.4, -1.2],
    };

    let encoded = state.encode();
    let decoded = TranslationalState6::decode(&encoded).expect("state should decode");

    assert_eq!(TranslationalState6::DIM, 6);
    assert_eq!(TranslationalState6::layout(), StateLayout::Translational6);
    assert_eq!(decoded.position, state.position);
    assert_eq!(decoded.velocity, state.velocity);
    assert_eq!(decoded.encode(), encoded);
}

#[test]
fn typed_dynamics_adapter_preserves_two_body_rhs() {
    let direct = TwoBody::new(398600.4418);
    let adapted = TypedDynamicsAdapter::new(direct.clone());
    let state = [7000.0, 120.0, 20.0, -0.1, 7.5, 1.0];

    assert_eq!(adapted.name(), direct.name());
    assert_eq!(adapted.dim(), direct.dim());
    assert_eq!(adapted.context(), direct.context());
    assert_eq!(rhs(&adapted, 0.0, &state), rhs(&direct, 0.0, &state));
}

#[test]
fn typed_dynamics_adapter_preserves_cr3bp_rhs() {
    let direct = Cr3bp::new(
        0.0121505856,
        Some(native_core::dynamics::Cr3bpScaling {
            l_star: 384400.0,
            t_star: 375200.0,
        }),
    );
    let adapted = TypedDynamicsAdapter::new(direct.clone());
    let state = [0.8, 0.01, 0.05, -0.02, 0.2, 0.01];

    assert_eq!(adapted.name(), direct.name());
    assert_eq!(adapted.dim(), direct.dim());
    assert_eq!(adapted.context(), direct.context());
    assert_eq!(rhs(&adapted, 0.25, &state), rhs(&direct, 0.25, &state));
}

#[test]
fn typed_dynamics_adapter_preserves_n_body_rhs() {
    let direct = NBody::new(
        398600.4418,
        &[4902.800066, 42828.375214],
        Arc::<[f64]>::from(vec![
            384400.0,
            0.0,
            0.0,
            384405.0,
            10.0,
            -2.0,
            149_600_000.0,
            0.0,
            0.0,
            149_600_010.0,
            15.0,
            5.0,
        ]),
        Arc::<[f64]>::from(vec![0.0, 60.0]),
    )
    .expect("n-body model should construct");
    let adapted = TypedDynamicsAdapter::new(direct.clone());
    let state = [6678.0, 15.0, -5.0, -0.05, 7.7, 0.1];

    assert_eq!(adapted.name(), direct.name());
    assert_eq!(adapted.dim(), direct.dim());
    assert_eq!(adapted.context(), direct.context());
    assert_eq!(rhs(&adapted, 10.0, &state), rhs(&direct, 10.0, &state));
}
