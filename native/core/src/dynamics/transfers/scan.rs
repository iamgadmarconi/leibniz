use std::sync::Arc;

use crate::{
    dynamics::transfers::{
        LambertRequest, LambertService, MultiRevBranch, TransferPath,
        lambert::porkchop::{
            LambertPorkchopRequest, build_departure_grid, find_best_cell, solve_porkchop,
        },
    },
    environment::bodies::BodyRegistryKey,
    math::numerics::math::{cross3, dot3, norm3, position, sub3, velocity},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_all_finite, require_positive_finite, require_strictly_increasing},
    },
};

pub(crate) const PLANNING_TRANSFER_GRID_POINTS: usize = 501;

/// Exact body states prepared at every arrival epoch used by one planning
/// transfer window.
///
/// This is deliberately a bounded value object rather than an interpolating
/// provider. Mission recipes may select among these samples, but they cannot
/// clamp, extrapolate, or invent an epoch that was not queried from the
/// authoritative body source during request preparation.
#[derive(Debug, Clone)]
pub(crate) struct PreparedBodyEphemeris {
    body: BodyRegistryKey,
    central_body: BodyRegistryKey,
    frame: String,
    earliest_epoch: f64,
    latest_epoch: f64,
    epochs: Arc<[f64]>,
    states: Arc<[[f64; 6]]>,
}

impl PreparedBodyEphemeris {
    #[allow(
        clippy::too_many_arguments,
        reason = "The constructor binds exact ephemeris provenance and its validated window."
    )]
    pub(crate) fn new(
        body: BodyRegistryKey,
        central_body: BodyRegistryKey,
        frame: String,
        earliest_epoch: f64,
        latest_epoch: f64,
        epochs: Vec<f64>,
        states: Vec<[f64; 6]>,
    ) -> LeibnizResult<Self> {
        validate_transfer_window(earliest_epoch, latest_epoch)?;
        if frame.trim().is_empty() {
            return Err(LeibnizError::validation(
                "prepared body ephemeris frame must not be empty",
            ));
        }
        if epochs.len() != states.len() {
            return Err(LeibnizError::validation(format!(
                "prepared body ephemeris has {} epochs but {} states",
                epochs.len(),
                states.len()
            )));
        }
        if epochs.len() < 2 {
            return Err(LeibnizError::validation(
                "prepared body ephemeris requires at least two exact samples",
            ));
        }
        require_all_finite(&epochs, "prepared body ephemeris epochs")?;
        require_strictly_increasing(&epochs, "prepared body ephemeris epochs")?;
        for (index, state) in states.iter().enumerate() {
            require_all_finite(state, &format!("prepared body ephemeris states[{index}]"))?;
        }
        if epochs.first().map(|epoch| epoch.to_bits()) != Some(earliest_epoch.to_bits())
            || epochs.last().map(|epoch| epoch.to_bits()) != Some(latest_epoch.to_bits())
        {
            return Err(LeibnizError::validation(format!(
                "prepared body ephemeris for '{body}' must exactly cover [{earliest_epoch}, {latest_epoch}]"
            )));
        }

        Ok(Self {
            body,
            central_body,
            frame,
            earliest_epoch,
            latest_epoch,
            epochs: Arc::from(epochs),
            states: Arc::from(states),
        })
    }

    pub(crate) fn matches(
        &self,
        body: &BodyRegistryKey,
        central_body: &BodyRegistryKey,
        earliest_epoch: f64,
        latest_epoch: f64,
    ) -> bool {
        &self.body == body
            && &self.central_body == central_body
            && self.earliest_epoch.to_bits() == earliest_epoch.to_bits()
            && self.latest_epoch.to_bits() == latest_epoch.to_bits()
    }

    pub(crate) fn body(&self) -> &BodyRegistryKey {
        &self.body
    }

    fn frame(&self) -> &str {
        &self.frame
    }

    fn epochs(&self) -> &[f64] {
        &self.epochs
    }

    fn states(&self) -> &[[f64; 6]] {
        &self.states
    }
}

pub(crate) fn planning_transfer_arrival_epochs(
    earliest_epoch: f64,
    latest_epoch: f64,
) -> LeibnizResult<Vec<f64>> {
    validate_transfer_window(earliest_epoch, latest_epoch)?;
    let denominator = (PLANNING_TRANSFER_GRID_POINTS - 1) as f64;
    let mut epochs = (0..PLANNING_TRANSFER_GRID_POINTS)
        .map(|index| earliest_epoch + (latest_epoch - earliest_epoch) * index as f64 / denominator)
        .collect::<Vec<_>>();
    // Preserve the declared domain endpoints bit-for-bit. This also makes
    // exact coverage an executable invariant of PreparedBodyEphemeris.
    epochs[0] = earliest_epoch;
    epochs[PLANNING_TRANSFER_GRID_POINTS - 1] = latest_epoch;
    require_strictly_increasing(&epochs, "planning transfer arrival epochs")?;
    Ok(epochs)
}

fn validate_transfer_window(earliest_epoch: f64, latest_epoch: f64) -> LeibnizResult<()> {
    if !earliest_epoch.is_finite() || !latest_epoch.is_finite() || latest_epoch <= earliest_epoch {
        return Err(LeibnizError::validation(format!(
            "planning transfer window must be finite and increasing, got [{earliest_epoch}, {latest_epoch}]"
        )));
    }
    Ok(())
}

pub(crate) struct PlanningBodyTransferScanRequest<'a> {
    pub state: [f64; 6],
    pub epoch: f64,
    pub mu: f64,
    pub earliest_epoch: f64,
    pub latest_epoch: f64,
    pub include_arrival_dv: bool,
    pub body_ephemeris: &'a PreparedBodyEphemeris,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct BodyTransferScan {
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub target_state: [f64; 6],
    pub inbound_v_inf: [f64; 3],
}

pub(crate) fn scan_state_to_body(
    request: PlanningBodyTransferScanRequest<'_>,
) -> LeibnizResult<BodyTransferScan> {
    require_all_finite(&request.state, "planning transfer state")?;
    require_positive_finite(request.mu, "planning transfer gravitational parameter")?;
    validate_transfer_window(request.earliest_epoch, request.latest_epoch)?;
    if request.body_ephemeris.earliest_epoch.to_bits() != request.earliest_epoch.to_bits()
        || request.body_ephemeris.latest_epoch.to_bits() != request.latest_epoch.to_bits()
    {
        return Err(LeibnizError::validation(format!(
            "planning transfer scan window [{}, {}] does not match exact ephemeris coverage [{}, {}]",
            request.earliest_epoch,
            request.latest_epoch,
            request.body_ephemeris.earliest_epoch,
            request.body_ephemeris.latest_epoch
        )));
    }
    if !request.epoch.is_finite() {
        return Err(LeibnizError::validation(format!(
            "planning transfer epoch must be finite, got {}",
            request.epoch
        )));
    }
    if request.epoch >= request.latest_epoch {
        return Err(LeibnizError::validation(format!(
            "planning transfer to '{}' has no future arrival epoch in [{}, {}]",
            request.body_ephemeris.body(),
            request.earliest_epoch,
            request.latest_epoch
        )));
    }

    let (r, v) = crate::math::numerics::math::split_pos_vel(&request.state);
    let departure_span =
        departure_grid_span(r, v, request.mu, request.latest_epoch - request.epoch)?;
    let (departure_states, departures) = build_departure_grid(
        r,
        v,
        request.mu,
        request.epoch,
        departure_span,
        PLANNING_TRANSFER_GRID_POINTS,
    )?;

    let mut arrival_states = Vec::with_capacity(request.body_ephemeris.states().len());
    let mut arrivals = Vec::with_capacity(request.body_ephemeris.epochs().len());
    for (&epoch, &state) in request
        .body_ephemeris
        .epochs()
        .iter()
        .zip(request.body_ephemeris.states())
    {
        if epoch >= request.earliest_epoch && epoch <= request.latest_epoch && epoch > request.epoch
        {
            arrivals.push(epoch);
            arrival_states.push(state);
        }
    }
    if arrivals.is_empty() {
        return Err(LeibnizError::validation(format!(
            "planning transfer to '{}' has no exact body states after departure epoch {}",
            request.body_ephemeris.body(),
            request.epoch
        )));
    }

    let porkchop = solve_porkchop(LambertPorkchopRequest {
        departure_states,
        arrival_states: arrival_states.clone(),
        departures: departures.clone(),
        arrivals: arrivals.clone(),
        mu: request.mu,
        revolutions: 0,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    })?;
    let best = find_best_cell(&porkchop, request.include_arrival_dv)?.ok_or_else(|| {
        LeibnizError::validation(format!(
            "planning transfer to '{}' in frame '{}' has no feasible finite Lambert cell",
            request.body_ephemeris.body(),
            request.body_ephemeris.frame()
        ))
    })?;
    let departure_epoch = departures[best.dep_idx];
    let arrival_epoch = arrivals[best.arr_idx];
    let best_tof = arrival_epoch - departure_epoch;
    let (departure_position, _) = crate::dynamics::transfers::kepler::propagate_kep(
        r,
        v,
        departure_epoch - request.epoch,
        request.mu,
    )?;
    let arrival_state = arrival_states[best.arr_idx];
    let selected_solution = LambertService::solve(LambertRequest {
        r1: departure_position,
        r2: position(&arrival_state),
        tof_seconds: best_tof,
        revolutions: 0,
        mu: request.mu,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    })?;
    let inbound_v_inf = sub3(selected_solution.v2(), velocity(&arrival_state));

    Ok(BodyTransferScan {
        departure_epoch,
        arrival_epoch,
        target_state: arrival_state,
        inbound_v_inf,
    })
}

fn departure_grid_span(r: [f64; 3], v: [f64; 3], mu: f64, maximum_span: f64) -> LeibnizResult<f64> {
    if norm3(cross3(r, v)) <= 1.0e-12 {
        return Err(LeibnizError::validation(
            "planning transfer departure requires non-degenerate orbital geometry",
        ));
    }
    let radius = norm3(r);
    if !radius.is_finite() || radius <= 0.0 {
        return Err(LeibnizError::validation(
            "planning transfer departure requires a finite nonzero radius",
        ));
    }
    let specific_energy = 0.5 * dot3(v, v) - mu / radius;
    if !specific_energy.is_finite() {
        return Err(LeibnizError::validation(format!(
            "planning transfer departure orbit has invalid specific energy {specific_energy}"
        )));
    }
    if specific_energy >= 0.0 {
        // Hyperbolic states have no period. The canonical propagator supports
        // them, so scan the remaining declared window; a parabolic state is
        // rejected by propagate_kep when the grid is evaluated.
        return Ok(maximum_span);
    }
    let semi_major_axis = -mu / (2.0 * specific_energy);
    let period = std::f64::consts::TAU * (semi_major_axis.powi(3) / mu).sqrt();
    if !period.is_finite() || period <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "planning transfer departure orbit has invalid period {period}"
        )));
    }
    Ok(period.min(maximum_span))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(value: &str) -> BodyRegistryKey {
        BodyRegistryKey::new(value).expect("test body key should validate")
    }

    #[test]
    fn arrival_epoch_grid_preserves_exact_window_endpoints() {
        let epochs = planning_transfer_arrival_epochs(10.0, 20.0).unwrap();
        assert_eq!(epochs.len(), PLANNING_TRANSFER_GRID_POINTS);
        assert_eq!(epochs.first().unwrap().to_bits(), 10.0_f64.to_bits());
        assert_eq!(epochs.last().unwrap().to_bits(), 20.0_f64.to_bits());
    }

    #[test]
    fn prepared_body_ephemeris_rejects_incomplete_coverage() {
        let error = PreparedBodyEphemeris::new(
            key("mars"),
            key("sun"),
            "ECLIPJ2000".to_string(),
            0.0,
            10.0,
            vec![1.0, 9.0],
            vec![[0.0; 6]; 2],
        )
        .expect_err("partial ephemeris coverage must not be clamped to the endpoints");

        assert!(error.to_string().contains("exactly cover"));
    }

    #[test]
    fn scan_rejects_degenerate_departure_geometry() {
        let epochs = planning_transfer_arrival_epochs(1.0, 100.0).unwrap();
        let states = epochs
            .iter()
            .map(|_| [8_000.0, 0.0, 0.0, 0.0, 7.0, 0.0])
            .collect();
        let ephemeris = PreparedBodyEphemeris::new(
            key("mars"),
            key("earth"),
            "J2000".to_string(),
            1.0,
            100.0,
            epochs,
            states,
        )
        .unwrap();

        let error = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: [7_000.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            epoch: 0.0,
            mu: 398_600.441_8,
            earliest_epoch: 1.0,
            latest_epoch: 100.0,
            include_arrival_dv: false,
            body_ephemeris: &ephemeris,
        })
        .expect_err("degenerate departure geometry must fail explicitly");

        assert!(error.to_string().contains("non-degenerate"));
    }

    #[test]
    fn scan_rejects_all_infeasible_grid_without_selecting_cell_zero() {
        let ephemeris = PreparedBodyEphemeris::new(
            key("mars"),
            key("earth"),
            "J2000".to_string(),
            100.0,
            200.0,
            vec![100.0, 200.0],
            vec![[0.0; 6]; 2],
        )
        .unwrap();

        let error = scan_state_to_body(PlanningBodyTransferScanRequest {
            state: [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            epoch: 0.0,
            mu: 398_600.441_8,
            earliest_epoch: 100.0,
            latest_epoch: 200.0,
            include_arrival_dv: true,
            body_ephemeris: &ephemeris,
        })
        .expect_err("an all-infeasible grid must not seed a recipe from cell zero");

        assert!(
            error
                .to_string()
                .contains("no feasible finite Lambert cell")
        );
    }
}
