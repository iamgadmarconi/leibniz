use native_core::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
        transfers::mga::{BodyEphemerisTable, MgaStateProvider, TableStateProvider},
    },
    environment::{
        bodies::BodyRegistryKey,
        coordinates::cr3bp::{dimensionalize_synodic_trajectory, dimensionalize_trajectory},
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    },
};

fn frame() -> Frame {
    Frame::new(
        FrameOrigin::CentralBody(BodyRegistryKey::from_static("earth")),
        FrameAxes::Inertial(InertialAxes::J2000),
    )
}

fn metadata(epoch_et: Option<f64>) -> TrajectoryMetadata {
    TrajectoryMetadata {
        epoch_et,
        state_layout: StateLayout::Translational6,
        accepted_steps: 0,
        rejected_steps: 0,
    }
}

fn states(point_count: usize) -> Vec<f64> {
    vec![0.0; point_count * 6]
}

#[test]
fn cr3bp_dimensionalization_rejects_every_malformed_series_shape() {
    let valid_states = vec![[0.0; 6], [1.0; 6]];

    assert!(dimensionalize_trajectory(&valid_states[..1], &[0.0, 1.0], 1.0, 1.0, 1.0).is_err());
    assert!(dimensionalize_synodic_trajectory(&valid_states, &[0.0, 0.0], 1.0, 1.0, 1.0,).is_err());
    assert!(dimensionalize_trajectory(&valid_states, &[0.0, f64::NAN], 1.0, 1.0, 1.0,).is_err());

    let mut nonfinite_state = valid_states;
    nonfinite_state[1][4] = f64::INFINITY;
    assert!(dimensionalize_trajectory(&nonfinite_state, &[0.0, 1.0], 1.0, 1.0, 1.0).is_err());
    assert!(dimensionalize_trajectory(&[[0.0; 6]], &[0.0], f64::INFINITY, 1.0, 1.0).is_err());
}

#[test]
fn body_ephemeris_rejects_bad_series_and_out_of_range_lookup() {
    let key = BodyRegistryKey::from_static("earth");
    let make = |times, positions, velocities| {
        BodyEphemerisTable::new(
            key.clone(),
            398_600.0,
            6_378.0,
            200.0,
            times,
            positions,
            velocities,
        )
    };

    assert!(make(vec![0.0, 1.0], vec![0.0; 3], vec![0.0; 6]).is_err());
    assert!(make(vec![0.0, 1.0], vec![0.0; 6], vec![0.0; 3]).is_err());
    assert!(make(vec![1.0, 1.0], vec![0.0; 6], vec![0.0; 6]).is_err());

    let table = make(
        vec![10.0, 20.0],
        vec![1.0, 2.0, 3.0, 3.0, 4.0, 5.0],
        vec![6.0, 7.0, 8.0, 8.0, 9.0, 10.0],
    )
    .expect("valid table");
    assert!(table.state_at(9.999).is_err());
    assert!(table.state_at(20.001).is_err());
    assert_eq!(
        table.state_at(15.0).expect("interpolated state"),
        [2.0, 3.0, 4.0, 7.0, 8.0, 9.0]
    );

    let provider = TableStateProvider::new(vec![table]);
    assert!(provider.state_at(0, 9.999).is_err());
    assert!(provider.state_at(1, 15.0).is_err());
}

#[test]
fn trajectory_rejects_nonfinite_series_values() {
    assert!(
        Trajectory::new(
            vec![f64::NAN],
            states(1),
            6,
            frame(),
            UnitSystem::DimensionalKm,
            metadata(None),
            None,
        )
        .is_err()
    );

    let mut nonfinite_state = states(2);
    nonfinite_state[7] = f64::INFINITY;
    assert!(
        Trajectory::new(
            vec![0.0, 1.0],
            nonfinite_state,
            6,
            frame(),
            UnitSystem::DimensionalKm,
            metadata(None),
            None,
        )
        .is_err()
    );

    let mut nonfinite_derivative = states(2);
    nonfinite_derivative[3] = f64::NAN;
    assert!(
        Trajectory::new(
            vec![0.0, 1.0],
            states(2),
            6,
            frame(),
            UnitSystem::DimensionalKm,
            metadata(None),
            Some(nonfinite_derivative),
        )
        .is_err()
    );
}

#[test]
fn trajectory_owns_the_checked_absolute_span_rule() {
    let raw = Trajectory::new(
        vec![10.0, 20.0],
        states(2),
        6,
        frame(),
        UnitSystem::DimensionalKm,
        metadata(None),
        None,
    )
    .expect("raw trajectory");
    assert_eq!(raw.absolute_time_span().expect("raw span"), (10.0, 20.0));

    let anchored = raw.clone().with_epoch_et(Some(500.0));
    assert_eq!(
        anchored.absolute_time_span().expect("anchored span"),
        (510.0, 520.0)
    );
    assert!(
        raw.clone()
            .with_epoch_et(Some(f64::NAN))
            .absolute_time_span()
            .is_err()
    );

    let overflowing = Trajectory::new(
        vec![f64::MAX / 2.0, f64::MAX * 0.75],
        states(2),
        6,
        frame(),
        UnitSystem::DimensionalKm,
        metadata(Some(f64::MAX)),
        None,
    )
    .expect("finite relative series");
    assert!(overflowing.absolute_time_span().is_err());
}
