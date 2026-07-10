use std::sync::atomic::{AtomicUsize, Ordering};

use native_core::{
    environment::spice::{SpiceBackend, offset_to_heliocentric_batch},
    runtime::errors::LeibnizResult,
};

fn identity6() -> [[f64; 6]; 6] {
    let mut matrix = [[0.0; 6]; 6];
    for (index, row) in matrix.iter_mut().enumerate() {
        row[index] = 1.0;
    }
    matrix
}

fn rotating_sxform(epoch_s: f64) -> [[f64; 6]; 6] {
    let angular_rate_rad_s = 0.25;
    let theta = angular_rate_rad_s * epoch_s;
    let (sin_theta, cos_theta) = theta.sin_cos();
    let rotation = [
        [cos_theta, -sin_theta, 0.0],
        [sin_theta, cos_theta, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let rotation_rate = [
        [
            -angular_rate_rad_s * sin_theta,
            -angular_rate_rad_s * cos_theta,
            0.0,
        ],
        [
            angular_rate_rad_s * cos_theta,
            -angular_rate_rad_s * sin_theta,
            0.0,
        ],
        [0.0, 0.0, 0.0],
    ];
    let mut transform = [[0.0; 6]; 6];
    for row in 0..3 {
        for column in 0..3 {
            transform[row][column] = rotation[row][column];
            transform[row + 3][column] = rotation_rate[row][column];
            transform[row + 3][column + 3] = rotation[row][column];
        }
    }
    transform
}

fn constant_inertial_sxform() -> [[f64; 6]; 6] {
    let mut transform = [[0.0; 6]; 6];
    // Exact signed permutation: [x,y,z,vx,vy,vz] -> [y,-x,z,vy,-vx,vz].
    transform[0][1] = 1.0;
    transform[1][0] = -1.0;
    transform[2][2] = 1.0;
    transform[3][4] = 1.0;
    transform[4][3] = -1.0;
    transform[5][5] = 1.0;
    transform
}

fn apply(matrix: &[[f64; 6]; 6], state: &[f64; 6]) -> [f64; 6] {
    std::array::from_fn(|row| {
        let mut value = 0.0;
        for column in 0..6 {
            value += matrix[row][column] * state[column];
        }
        value
    })
}

#[derive(Clone, Copy)]
enum TransformKind {
    Rotating,
    ConstantInertial,
}

struct MockSpice {
    transform_kind: TransformKind,
    sxform_calls: AtomicUsize,
    spkezr_calls: AtomicUsize,
}

impl MockSpice {
    fn new(transform_kind: TransformKind) -> Self {
        Self {
            transform_kind,
            sxform_calls: AtomicUsize::new(0),
            spkezr_calls: AtomicUsize::new(0),
        }
    }
}

impl SpiceBackend for MockSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        self.sxform_calls.fetch_add(1, Ordering::Relaxed);
        Ok(match self.transform_kind {
            TransformKind::Rotating => rotating_sxform(et),
            TransformKind::ConstantInertial => constant_inertial_sxform(),
        })
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        self.spkezr_calls.fetch_add(1, Ordering::Relaxed);
        Ok([0.0; 6])
    }
}

#[test]
fn heliocentric_batch_applies_epoch_specific_rotating_frame_transform() -> LeibnizResult<()> {
    let spice = MockSpice::new(TransformKind::Rotating);
    let epochs = [0.0, 2.0, 5.0];
    let states = [
        [1.0, 2.0, 0.5, 0.1, -0.2, 0.3],
        [2.0, -1.0, 1.5, -0.4, 0.5, -0.6],
        [-3.0, 0.25, 2.0, 0.7, -0.8, 0.9],
    ];

    let output =
        offset_to_heliocentric_batch(&spice, &states, &epochs, "SUN", "ROTATING", "J2000")?;

    assert_eq!(spice.sxform_calls.load(Ordering::Relaxed), epochs.len());
    for (index, ((actual, state), epoch_s)) in output
        .iter()
        .zip(states.iter())
        .zip(epochs.iter().copied())
        .enumerate()
    {
        let expected = apply(&rotating_sxform(epoch_s), state);
        for component in 0..6 {
            assert!(
                (actual[component] - expected[component]).abs() <= 1.0e-12,
                "sample {index} component {component}: {} != {}",
                actual[component],
                expected[component]
            );
        }
    }
    assert_ne!(
        output[0], output[1],
        "fixture must detect first-transform reuse"
    );
    Ok(())
}

#[test]
fn constant_inertial_batch_transform_remains_bit_identical() -> LeibnizResult<()> {
    let spice = MockSpice::new(TransformKind::ConstantInertial);
    let epochs = [10.0, 20.0, 30.0];
    let states = [
        [1.25, 2.5, 3.75, 4.0, 5.0, 6.0],
        [-2.0, 7.0, 0.5, 8.0, -9.0, 10.0],
        [11.0, -12.0, 13.0, -14.0, 15.0, -16.0],
    ];
    let prior_single_transform = constant_inertial_sxform();
    let expected: Vec<[f64; 6]> = states
        .iter()
        .map(|state| apply(&prior_single_transform, state))
        .collect();

    let actual =
        offset_to_heliocentric_batch(&spice, &states, &epochs, "SUN", "J2000", "ECLIPJ2000")?;

    for (actual, expected) in actual.iter().zip(&expected) {
        for component in 0..6 {
            assert_eq!(actual[component].to_bits(), expected[component].to_bits());
        }
    }
    Ok(())
}

#[derive(Clone, Copy)]
enum BrokenBatch {
    TransformCardinality,
    EphemerisCardinality,
}

struct BrokenBatchSpice(BrokenBatch);

impl SpiceBackend for BrokenBatchSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok(identity6())
    }

    fn sxform_batch(
        &self,
        _from_frame: &str,
        _to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 6]; 6]>> {
        let count = match self.0 {
            BrokenBatch::TransformCardinality => ets.len().saturating_sub(1),
            BrokenBatch::EphemerisCardinality => ets.len(),
        };
        Ok(vec![identity6(); count])
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }

    fn spkezr_batch(
        &self,
        _target: &str,
        ets: &[f64],
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        let count = match self.0 {
            BrokenBatch::TransformCardinality => ets.len(),
            BrokenBatch::EphemerisCardinality => ets.len().saturating_sub(1),
        };
        Ok(vec![[0.0; 6]; count])
    }
}

#[test]
fn heliocentric_batch_rejects_every_cardinality_mismatch() {
    let epochs = [0.0, 1.0];
    let states = [[1.0; 6], [2.0; 6]];

    let input_spice = MockSpice::new(TransformKind::Rotating);
    let input_error = offset_to_heliocentric_batch(
        &input_spice,
        &states[..1],
        &epochs,
        "SUN",
        "ROTATING",
        "J2000",
    )
    .expect_err("input cardinality mismatch must fail before SPICE");
    assert!(input_error.to_string().contains("sample count (1)"));
    assert_eq!(input_spice.sxform_calls.load(Ordering::Relaxed), 0);
    assert_eq!(input_spice.spkezr_calls.load(Ordering::Relaxed), 0);

    let transform_error = offset_to_heliocentric_batch(
        &BrokenBatchSpice(BrokenBatch::TransformCardinality),
        &states,
        &epochs,
        "SUN",
        "ROTATING",
        "J2000",
    )
    .expect_err("transform cardinality mismatch must fail");
    assert!(
        transform_error
            .to_string()
            .contains("matrix count (1) does not match epoch count (2)")
    );

    let ephemeris_error = offset_to_heliocentric_batch(
        &BrokenBatchSpice(BrokenBatch::EphemerisCardinality),
        &states,
        &epochs,
        "SUN",
        "ROTATING",
        "J2000",
    )
    .expect_err("ephemeris cardinality mismatch must fail");
    assert!(
        ephemeris_error
            .to_string()
            .contains("sample count (1) does not match time count (2)")
    );
}
