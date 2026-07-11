//! One fallible switching-window finder for access, coverage, and relay.
//!
//! A switching function follows the access convention `g < 0` = inside the
//! window and `g >= 0` = outside. The finder owns the complete algorithm:
//! coarse sign scanning, fallible crossing refinement, recovery of windows
//! narrower than the coarse sample step, chronological ordering, and a
//! fallible caller-supplied characterization step.

use crate::{
    analysis::{
        access::ValidatedAccessConfig,
        budget::SampleGrid,
        interval::{EphemerisInterval, coalesce_connected_intervals},
    },
    math::numerics::rootfinding,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Where the shared finder is evaluating the switching function.
///
/// Coverage-grid uses the sample form for its conservative cap cull and the
/// segment form for O(1) interpolation of cached states and rotations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum SwitchingEvaluation {
    Sample { index: usize, epoch_et: f64 },
    Segment { index: usize, epoch_et: f64 },
}

impl SwitchingEvaluation {
    pub(crate) const fn epoch_et(self) -> f64 {
        match self {
            Self::Sample { epoch_et, .. } | Self::Segment { epoch_et, .. } => epoch_et,
        }
    }
}

/// Find and characterize all closed intervals of a fallible switching
/// function.
///
/// The evaluator receives indexed coarse samples and indexed segment-interior
/// points. It is fallible, and every error is propagated without substituting
/// a state or objective value. The finder streams coarse samples, so
/// coverage-grid callers do not allocate one sample vector per cell.
///
/// Evaluators normally return finite values. Positive infinity is reserved for
/// a conservative out-of-window cull (used by the coverage-grid spatial cap)
/// and therefore cannot create access. NaN and negative infinity are errors.
pub(crate) fn find_switching_windows<T>(
    grid: SampleGrid,
    config: &ValidatedAccessConfig,
    mut evaluate: impl FnMut(SwitchingEvaluation) -> LeibnizResult<f64>,
    mut characterize: impl FnMut(EphemerisInterval) -> LeibnizResult<T>,
) -> LeibnizResult<Vec<T>> {
    let mut intervals = Vec::new();
    let mut g_prev_prev = None;
    let mut g_prev = checked_eval(
        &mut evaluate,
        SwitchingEvaluation::Sample {
            index: 0,
            epoch_et: grid.start_s(),
        },
    )?;
    let mut window_start = (g_prev < 0.0).then_some(grid.start_s());
    let mut last_sub_sample_end = None;

    for index in 1..grid.sample_count() {
        let epoch_et = grid.time_at(index).expect("validated sample-grid index");
        let previous_epoch = grid
            .time_at(index - 1)
            .expect("validated sample-grid index");
        let g_current = checked_eval(
            &mut evaluate,
            SwitchingEvaluation::Sample { index, epoch_et },
        )?;

        if g_prev >= 0.0 && g_current < 0.0 {
            window_start = Some(refine_crossing(
                &mut evaluate,
                previous_epoch,
                epoch_et,
                config,
                |_| index - 1,
            )?);
        } else if g_prev < 0.0
            && g_current >= 0.0
            && let Some(start) = window_start.take()
        {
            let end = refine_crossing(&mut evaluate, previous_epoch, epoch_et, config, |_| {
                index - 1
            })?;
            intervals.push(EphemerisInterval::new(start, end)?);
        }

        // A fully positive/nonnegative sampled triple can still contain a
        // negative interior dip. Probe its continuous minimum and recover both
        // crossings when the dip opens a sub-sample window.
        if let Some(g_left) = g_prev_prev {
            let g_center = g_prev;
            let g_right = g_current;
            let t_left = grid
                .time_at(index - 2)
                .expect("validated sample-grid index");
            let t_center = previous_epoch;
            let t_right = epoch_et;
            let probe_not_suppressed = match last_sub_sample_end {
                Some(previous_end) => t_left >= previous_end,
                None => true,
            };
            if probe_not_suppressed
                && g_center.is_finite()
                && g_left >= 0.0
                && g_center >= 0.0
                && g_right >= 0.0
                && g_center <= g_left
                && g_center <= g_right
                && (g_left > g_center || g_center < g_right)
            {
                let t_min = {
                    let mut objective = |epoch| {
                        let segment = if epoch <= t_center {
                            index - 2
                        } else {
                            index - 1
                        };
                        checked_eval(
                            &mut evaluate,
                            SwitchingEvaluation::Segment {
                                index: segment,
                                epoch_et: epoch,
                            },
                        )
                        .map(|g| -g)
                    };
                    rootfinding::golden_section_max_checked(
                        &mut objective,
                        t_left,
                        t_right,
                        config.brent_tol_s(),
                        config.tca_max_iter(),
                    )?
                    .ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "switching-window minimum search failed to converge inside [{t_left}, {t_right}]"
                        ))
                    })?
                };
                let minimum_segment = if t_min <= t_center {
                    index - 2
                } else {
                    index - 1
                };
                if checked_eval(
                    &mut evaluate,
                    SwitchingEvaluation::Segment {
                        index: minimum_segment,
                        epoch_et: t_min,
                    },
                )? < 0.0
                {
                    let start = refine_crossing(&mut evaluate, t_left, t_min, config, |epoch| {
                        if epoch <= t_center {
                            index - 2
                        } else {
                            index - 1
                        }
                    })?;
                    let end = refine_crossing(&mut evaluate, t_min, t_right, config, |epoch| {
                        if epoch <= t_center {
                            index - 2
                        } else {
                            index - 1
                        }
                    })?;
                    intervals.push(EphemerisInterval::new(start, end)?);
                    last_sub_sample_end = Some(end);
                }
            }
        }

        g_prev_prev = Some(g_prev);
        g_prev = g_current;
    }

    if let Some(start) = window_start {
        intervals.push(EphemerisInterval::new(start, grid.end_s())?);
    }

    coalesce_connected_intervals(&intervals)
        .into_iter()
        .map(&mut characterize)
        .collect()
}

fn checked_eval(
    evaluate: &mut impl FnMut(SwitchingEvaluation) -> LeibnizResult<f64>,
    point: SwitchingEvaluation,
) -> LeibnizResult<f64> {
    let value = evaluate(point)?;
    if value.is_nan() || value == f64::NEG_INFINITY {
        return Err(LeibnizError::runtime(format!(
            "switching evaluator returned invalid switching value {value} at epoch {}",
            point.epoch_et()
        )));
    }
    Ok(value)
}

fn refine_crossing(
    evaluate: &mut impl FnMut(SwitchingEvaluation) -> LeibnizResult<f64>,
    t_lo: f64,
    t_hi: f64,
    config: &ValidatedAccessConfig,
    mut segment_at: impl FnMut(f64) -> usize,
) -> LeibnizResult<f64> {
    let mut checked = |epoch_et| {
        checked_eval(
            evaluate,
            SwitchingEvaluation::Segment {
                index: segment_at(epoch_et),
                epoch_et,
            },
        )
    };
    rootfinding::brent_try(
        &mut checked,
        t_lo,
        t_hi,
        config.brent_tol_s(),
        config.brent_max_iter(),
    )?
    .ok_or_else(|| {
        LeibnizError::runtime(format!(
            "switching-window crossing failed to converge inside [{t_lo}, {t_hi}]"
        ))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::access::AccessConfig;

    #[test]
    fn recovers_a_window_narrower_than_the_sample_step() {
        let g = |time: f64| (time - 100.0).abs() - 5.0;
        let grid = SampleGrid::new((0.0, 200.0), 40.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();
        let windows =
            find_switching_windows(grid, &config, |point| Ok(g(point.epoch_et())), Ok).unwrap();

        assert_eq!(windows.len(), 1);
        assert!((windows[0].start_epoch_et() - 95.0).abs() < 0.01);
        assert!((windows[0].end_epoch_et() - 105.0).abs() < 0.01);
    }

    #[test]
    fn recovers_a_window_narrower_than_the_default_tca_tolerance() {
        let g = |time: f64| (time - 39.0).abs() - 0.1;
        let grid = SampleGrid::new((0.0, 80.0), 40.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();

        let windows =
            find_switching_windows(grid, &config, |point| Ok(g(point.epoch_et())), Ok).unwrap();

        assert_eq!(windows.len(), 1);
        assert!((windows[0].start_epoch_et() - 38.9).abs() < 0.01);
        assert!((windows[0].end_epoch_et() - 39.1).abs() < 0.01);
    }

    #[test]
    fn coalesces_touching_switching_intervals_before_characterization() {
        let grid = SampleGrid::new((0.0, 20.0), 10.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();
        let mut characterization_count = 0;

        let windows = find_switching_windows(
            grid,
            &config,
            |point| Ok(-(point.epoch_et() - 10.0).powi(2)),
            |interval| {
                characterization_count += 1;
                Ok(interval)
            },
        )
        .unwrap();

        assert_eq!(characterization_count, 1);
        assert_eq!(windows.len(), 1);
        assert_eq!(windows[0], EphemerisInterval::new(0.0, 20.0).unwrap());
    }

    #[test]
    fn evaluator_failure_is_never_replaced_with_a_sentinel() {
        let grid = SampleGrid::new((0.0, 20.0), 10.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();
        let error = find_switching_windows(
            grid,
            &config,
            |point| match point {
                SwitchingEvaluation::Sample { index: 1, .. } => Ok(-1.0),
                SwitchingEvaluation::Sample { .. } => Ok(1.0),
                SwitchingEvaluation::Segment { epoch_et, .. } if epoch_et > 5.0 => {
                    Err(LeibnizError::runtime("provider failed"))
                }
                SwitchingEvaluation::Segment { .. } => Ok(1.0),
            },
            Ok,
        )
        .unwrap_err();

        assert!(error.to_string().contains("provider failed"));
    }

    #[test]
    fn nan_evaluator_is_rejected_before_window_creation() {
        let grid = SampleGrid::new((0.0, 10.0), 10.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();

        let error = find_switching_windows(grid, &config, |_| Ok(f64::NAN), Ok).unwrap_err();

        assert!(matches!(error, LeibnizError::Runtime(_)));
        let message = error.to_string();
        assert!(message.contains("invalid switching value NaN"));
        assert!(message.contains("epoch 0"));
    }

    #[test]
    fn negative_infinity_evaluator_cannot_create_access() {
        let grid = SampleGrid::new((0.0, 10.0), 10.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();

        let error =
            find_switching_windows(grid, &config, |_| Ok(f64::NEG_INFINITY), Ok).unwrap_err();

        assert!(matches!(error, LeibnizError::Runtime(_)));
        assert!(error.to_string().contains("invalid switching value -inf"));
    }

    #[test]
    fn positive_infinity_is_an_explicit_out_of_window_cull() {
        let grid = SampleGrid::new((0.0, 10.0), 10.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();

        let windows = find_switching_windows(grid, &config, |_| Ok(f64::INFINITY), Ok).unwrap();

        assert!(windows.is_empty());
    }

    #[test]
    fn characterization_failure_is_propagated() {
        let grid = SampleGrid::new((0.0, 10.0), 10.0).unwrap();
        let config = AccessConfig::default().validate().unwrap();
        let error = find_switching_windows(
            grid,
            &config,
            |_| Ok(-1.0),
            |_| Err::<EphemerisInterval, _>(LeibnizError::runtime("characterization failed")),
        )
        .unwrap_err();

        assert!(error.to_string().contains("characterization failed"));
    }

    #[test]
    fn narrow_window_minimum_iteration_exhaustion_is_an_error() {
        let grid = SampleGrid::new((0.0, 200.0), 40.0).unwrap();
        let config = AccessConfig {
            tca_tol_s: 1.0e-12,
            tca_max_iter: 1,
            ..AccessConfig::default()
        }
        .validate()
        .unwrap();
        let error = find_switching_windows(
            grid,
            &config,
            |point| Ok((point.epoch_et() - 100.0).abs() - 5.0),
            Ok,
        )
        .unwrap_err();

        assert!(
            error
                .to_string()
                .contains("switching-window minimum search failed to converge")
        );
    }
}
