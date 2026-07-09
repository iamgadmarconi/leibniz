//! SINGLE HOME for the input time-axis normalization rule (FROZEN time
//! convention: emitted trajectory sample times are RELATIVE to
//! `TrajectoryMetadata::epoch_et` when that anchor is set; absolute TDB
//! `et` seconds past J2000 are recovered as `epoch_et + times`).
//!
//! Callers may request the output grid (`t_eval`) on either axis:
//!
//! * epoch-RELATIVE seconds (`[0, .., span]`) — passed through unchanged;
//! * ABSOLUTE `et` seconds (`[epoch, .., epoch + span]`) — rebased onto the
//!   relative axis by subtracting the epoch at the request boundary, together
//!   with every other time-carrying input riding the same axis (maneuver-plan
//!   burn epochs and event windows, ZOH attitude command tick times).
//!
//! Detection is EXACT, not a heuristic: request validation pins the initial
//! state AT the scenario epoch (`scenario epoch_et must match spacecraft
//! state epoch`), and the integrator applies `y0` at `t_eval[0]`, so a grid
//! whose first sample equals the (non-zero) epoch is the absolute-axis
//! expression of "start at the state". A relative grid starts at 0 (or at an
//! offset that cannot equal the epoch without contradicting the
//! state-at-epoch invariant). When the epoch is 0.0 the two axes coincide and
//! the shift is the identity, so `None` is returned to skip the no-op.
//!
//! Payload times (maneuver epochs, ADCS guidance starts, ZOH ticks) are
//! rebased SELECTIVELY: only values that themselves ride the absolute axis
//! (`|t - epoch| < |t|`) shift. Relative-axis payloads (the common
//! Python/CLI form: burns at `t=30 s`, modes at `t=0/100 s`) pass through so
//! they still fire on the rebased clock when callers mix an absolute
//! `time_span` with relative component schedules.
//!
//! Normalizing at the input boundary (rather than relabeling outputs) keeps
//! ONE internal axis: environment/ephemeris providers anchor absolute lookups
//! as `epoch_et + t` (`dynamics/providers/resolution.rs`), so an absolute
//! grid that survived past the boundary would double-anchor the physics, and
//! the emitted trajectory would violate the frozen rule that
//! `support/time_span.rs` (python boundary) and every analysis default span
//! rely on.

/// Shift (seconds) that rebases an absolute-axis `t_eval` onto the
/// epoch-relative axis, i.e. the value to SUBTRACT from every time-carrying
/// input of the request.
///
/// Returns `Some(epoch)` iff an epoch anchor is set, the grid is non-empty,
/// and `t_eval[0]` equals the epoch exactly with a non-zero epoch (the only
/// self-consistent absolute-axis form; see module docs). Returns `None` when
/// the grid is already relative or no rebase is needed — including the
/// `epoch == 0.0` case, where both interpretations coincide and the shift
/// would be the identity.
pub(crate) fn absolute_axis_shift_s(epoch_et: Option<f64>, t_eval: &[f64]) -> Option<f64> {
    let epoch = epoch_et?;
    let first = *t_eval.first()?;
    (epoch != 0.0 && first == epoch).then_some(epoch)
}

/// Rebase a sample grid in place by subtracting `shift_s` from every sample.
pub(crate) fn rebase_times_in_place(times: &mut [f64], shift_s: f64) {
    for time in times.iter_mut() {
        *time -= shift_s;
    }
}

/// Whether a single clock-carrying payload time rides the ABSOLUTE `et` axis
/// for a pending rebase of `shift_s` (the non-zero scenario epoch).
///
/// Absolute-axis times are dominated by the epoch (`epoch + offset`);
/// subtracting `shift_s` therefore shrinks their magnitude. Relative-axis
/// times are O(mission span) and fail that test, so they must NOT be shifted
/// when `t_eval` alone was absolute — otherwise a burn at relative `t=30 s`
/// becomes `30 - epoch` and never fires on the rebased clock, and an ADCS
/// mode switch at relative `t=100 s` collapses onto the always-active branch.
///
/// Requires `shift_s != 0.0` (the absolute/relative axes coincide at zero and
/// [`absolute_axis_shift_s`] already skips that case).
pub(crate) fn is_absolute_axis_time(time: f64, shift_s: f64) -> bool {
    debug_assert!(shift_s != 0.0);
    (time - shift_s).abs() < time.abs()
}

/// Subtract `shift_s` from `time` only when it rides the absolute axis.
pub(crate) fn rebase_time_if_absolute(time: f64, shift_s: f64) -> f64 {
    if is_absolute_axis_time(time, shift_s) {
        time - shift_s
    } else {
        time
    }
}

#[cfg(test)]
mod tests {
    use super::{
        absolute_axis_shift_s, is_absolute_axis_time, rebase_time_if_absolute, rebase_times_in_place,
    };

    /// FROZEN detection rule: the grid rides the absolute axis iff its first
    /// sample equals a non-zero epoch anchor exactly.
    #[test]
    fn absolute_grid_starting_at_the_epoch_is_rebased() {
        let epoch = 8.0e8;
        let t_eval = [8.0e8, 8.0e8 + 300.0, 8.0e8 + 600.0];
        assert_eq!(absolute_axis_shift_s(Some(epoch), &t_eval), Some(epoch));
    }

    #[test]
    fn relative_grid_passes_through_unshifted() {
        assert_eq!(absolute_axis_shift_s(Some(8.0e8), &[0.0, 600.0]), None);
        // Offset relative grids keep their existing pass-through semantics.
        assert_eq!(absolute_axis_shift_s(Some(8.0e8), &[100.0, 700.0]), None);
    }

    /// With `epoch == 0.0` the absolute and relative axes coincide: the shift
    /// would be the identity, so the rule reports "no rebase needed".
    #[test]
    fn zero_epoch_is_the_identity_and_reports_no_shift() {
        assert_eq!(absolute_axis_shift_s(Some(0.0), &[0.0, 600.0]), None);
    }

    #[test]
    fn missing_anchor_or_empty_grid_reports_no_shift() {
        assert_eq!(absolute_axis_shift_s(None, &[8.0e8, 8.0e8 + 600.0]), None);
        assert_eq!(absolute_axis_shift_s(Some(8.0e8), &[]), None);
    }

    /// Rebasing is idempotent through the rule: once shifted the grid starts
    /// at 0.0, which can never equal a non-zero epoch again.
    #[test]
    fn rebase_is_idempotent_through_the_detection_rule() {
        let epoch = 8.0e8;
        let mut t_eval = vec![8.0e8, 8.0e8 + 600.0];
        let shift = absolute_axis_shift_s(Some(epoch), &t_eval).expect("absolute grid detected");
        rebase_times_in_place(&mut t_eval, shift);
        assert_eq!(t_eval, vec![0.0, 600.0]);
        assert_eq!(absolute_axis_shift_s(Some(epoch), &t_eval), None);
    }

    /// Negative (pre-J2000) epochs follow the same exact-equality rule.
    #[test]
    fn negative_epoch_grids_are_rebased() {
        let epoch = -3.0e7;
        let t_eval = [-3.0e7, -3.0e7 + 60.0];
        assert_eq!(absolute_axis_shift_s(Some(epoch), &t_eval), Some(epoch));
    }

    /// Payload times: absolute (`epoch + offset`) rebase; relative (O(span))
    /// pass through even when `t_eval` itself was absolute.
    #[test]
    fn absolute_payload_times_rebase_relative_payload_times_do_not() {
        let epoch = 8.0e8;
        assert!(is_absolute_axis_time(epoch, epoch));
        assert!(is_absolute_axis_time(epoch + 30.0, epoch));
        assert!(!is_absolute_axis_time(0.0, epoch));
        assert!(!is_absolute_axis_time(30.0, epoch));
        assert!(!is_absolute_axis_time(100.0, epoch));
        assert_eq!(rebase_time_if_absolute(epoch + 30.0, epoch), 30.0);
        assert_eq!(rebase_time_if_absolute(30.0, epoch), 30.0);

        let neg = -3.0e7;
        assert!(is_absolute_axis_time(neg + 60.0, neg));
        assert!(!is_absolute_axis_time(60.0, neg));
        assert_eq!(rebase_time_if_absolute(neg + 60.0, neg), 60.0);
        assert_eq!(rebase_time_if_absolute(60.0, neg), 60.0);
    }
}
