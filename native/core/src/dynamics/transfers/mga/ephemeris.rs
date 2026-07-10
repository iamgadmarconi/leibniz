use crate::{
    dynamics::{
        dynamics::sampled::{SampledSeries, validate_finite_slice, validate_sampled_series_len},
        transfers::budget::TransferWorkBudget,
    },
    environment::bodies::BodyRegistryKey,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Pre-computed ephemeris for a single body over a time window.
///
/// The sampled state is private and validated at construction, so a table
/// cannot represent mismatched time/position/velocity buffers, non-finite
/// samples, or non-monotonic epochs.
#[derive(Debug, Clone)]
pub struct BodyEphemerisTable {
    body_id: BodyRegistryKey,
    mu: f64,
    radius_km: f64,
    min_flyby_altitude_km: f64,
    states: SampledSeries<6>,
}

impl BodyEphemerisTable {
    /// Construct a validated body ephemeris table from flat position and
    /// velocity buffers.
    ///
    /// # Errors
    ///
    /// Returns an error unless metadata is physically valid and finite, both
    /// flat buffers contain exactly three components per time, and the sampled
    /// series is non-empty, finite, and strictly increasing in time.
    pub fn new(
        body_id: BodyRegistryKey,
        mu: f64,
        radius_km: f64,
        min_flyby_altitude_km: f64,
        times: Vec<f64>,
        positions: Vec<f64>,
        velocities: Vec<f64>,
    ) -> LeibnizResult<Self> {
        TransferWorkBudget::default().validate_axis_count(
            "MGA body ephemeris sample count",
            times.len(),
            1,
        )?;
        // Catalog targets can legitimately have unknown gravity represented by
        // zero. Departure, flyby, insertion, and time-to-AU paths validate
        // positive gravity when they actually use it; rendezvous and asteroid
        // terminal costs depend only on arrival v-infinity.
        require_nonnegative_finite(mu, "body ephemeris mu")?;
        require_positive_finite(radius_km, "body ephemeris radius_km")?;
        require_nonnegative_finite(
            min_flyby_altitude_km,
            "body ephemeris min_flyby_altitude_km",
        )?;

        let expected_components = times.len().checked_mul(3).ok_or_else(|| {
            LeibnizError::validation(format!(
                "body ephemeris shape overflow for {} samples",
                times.len()
            ))
        })?;
        validate_sampled_series_len(
            "body ephemeris positions",
            positions.len(),
            expected_components,
        )?;
        validate_sampled_series_len(
            "body ephemeris velocities",
            velocities.len(),
            expected_components,
        )?;
        validate_finite_slice(&positions, "body ephemeris positions")?;
        validate_finite_slice(&velocities, "body ephemeris velocities")?;

        let mut position_chunks = positions.chunks_exact(3);
        let mut velocity_chunks = velocities.chunks_exact(3);
        let mut states = Vec::with_capacity(times.len());
        for sample_index in 0..times.len() {
            let position = position_chunks.next().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "validated body ephemeris lost position sample {sample_index}"
                ))
            })?;
            let velocity = velocity_chunks.next().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "validated body ephemeris lost velocity sample {sample_index}"
                ))
            })?;
            states.push([
                position[0],
                position[1],
                position[2],
                velocity[0],
                velocity[1],
                velocity[2],
            ]);
        }

        Ok(Self {
            body_id,
            mu,
            radius_km,
            min_flyby_altitude_km,
            states: SampledSeries::new(times, states, "body ephemeris")?,
        })
    }

    pub fn body_id(&self) -> &BodyRegistryKey {
        &self.body_id
    }

    pub fn mu(&self) -> f64 {
        self.mu
    }

    pub fn radius_km(&self) -> f64 {
        self.radius_km
    }

    pub fn min_flyby_altitude_km(&self) -> f64 {
        self.min_flyby_altitude_km
    }

    pub fn times(&self) -> &[f64] {
        self.states.times()
    }

    /// Linearly interpolate position and velocity at a sampled ET.
    ///
    /// Queries outside the table interval fail instead of silently clamping
    /// to an endpoint state.
    pub fn state_at(&self, et: f64) -> LeibnizResult<[f64; 6]> {
        self.states.sample_at(et)
    }

    pub fn position_at(&self, et: f64) -> LeibnizResult<[f64; 3]> {
        let state = self.state_at(et)?;
        Ok([state[0], state[1], state[2]])
    }

    pub fn velocity_at(&self, et: f64) -> LeibnizResult<[f64; 3]> {
        let state = self.state_at(et)?;
        Ok([state[3], state[4], state[5]])
    }

    pub fn minimum_flyby_radius(&self) -> f64 {
        self.radius_km + self.min_flyby_altitude_km
    }
}

fn require_positive_finite(value: f64, label: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and greater than zero"
        )));
    }
    Ok(())
}

fn require_nonnegative_finite(value: f64, label: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and non-negative"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table(
        times: Vec<f64>,
        positions: Vec<f64>,
        velocities: Vec<f64>,
    ) -> LeibnizResult<BodyEphemerisTable> {
        BodyEphemerisTable::new(
            BodyRegistryKey::new("earth")?,
            398_600.0,
            6_378.0,
            200.0,
            times,
            positions,
            velocities,
        )
    }

    #[test]
    fn rejects_malformed_sample_buffers() {
        assert!(table(vec![0.0, 1.0], vec![0.0; 3], vec![0.0; 6]).is_err());
        assert!(table(vec![0.0, 1.0], vec![0.0; 6], vec![0.0; 3]).is_err());
        assert!(table(vec![0.0, f64::NAN], vec![0.0; 6], vec![0.0; 6]).is_err());
        assert!(table(vec![0.0, 0.0], vec![0.0; 6], vec![0.0; 6]).is_err());

        let mut nonfinite_positions = vec![0.0; 6];
        nonfinite_positions[4] = f64::INFINITY;
        assert!(table(vec![0.0, 1.0], nonfinite_positions, vec![0.0; 6]).is_err());

        let mut nonfinite_velocities = vec![0.0; 6];
        nonfinite_velocities[2] = f64::NAN;
        assert!(table(vec![0.0, 1.0], vec![0.0; 6], nonfinite_velocities).is_err());
    }

    #[test]
    fn lookup_is_fallible_and_never_clamps_out_of_range() {
        let table = table(
            vec![10.0, 20.0],
            vec![1.0, 2.0, 3.0, 3.0, 4.0, 5.0],
            vec![6.0, 7.0, 8.0, 8.0, 9.0, 10.0],
        )
        .expect("valid table");

        assert!(table.state_at(9.0).is_err());
        assert!(table.state_at(21.0).is_err());
        assert!(table.state_at(f64::NAN).is_err());
        assert_eq!(
            table.state_at(15.0).expect("interior interpolation"),
            [2.0, 3.0, 4.0, 7.0, 8.0, 9.0]
        );
    }

    #[test]
    fn permits_unknown_target_gravity_but_rejects_negative_gravity() {
        let build = |mu| {
            BodyEphemerisTable::new(
                BodyRegistryKey::new("ast_1").expect("test body key"),
                mu,
                1.0,
                0.0,
                vec![0.0, 1.0],
                vec![0.0; 6],
                vec![0.0; 6],
            )
        };

        assert!(
            build(0.0).is_ok(),
            "unknown catalog gravity must be representable"
        );
        assert!(build(-1.0).is_err(), "negative gravity remains invalid");
    }
}
