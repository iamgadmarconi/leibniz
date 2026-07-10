use super::types::{ContinuationDiagnosticsOptions, ContinuationPointDiagnostics};
use crate::{
    dynamics::dynamics::cr3bp::compute_monodromy,
    math::linalg::stability_indices,
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) fn compute_cr3bp_diagnostics(
    initial_state: &[f64; 6],
    full_period: f64,
    mu: f64,
    options: ContinuationDiagnosticsOptions,
) -> LeibnizResult<Option<ContinuationPointDiagnostics>> {
    if !options.include_monodromy && !options.include_stability {
        return Ok(None);
    }

    let monodromy = compute_monodromy(initial_state, full_period, mu)?;
    Ok(Some(diagnostics_from_monodromy(monodromy, options)?))
}

fn diagnostics_from_monodromy(
    monodromy: [f64; 36],
    options: ContinuationDiagnosticsOptions,
) -> LeibnizResult<ContinuationPointDiagnostics> {
    if monodromy.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(
            "continuation diagnostics require a finite monodromy matrix",
        ));
    }
    let (stability, eigenvalues) = if options.include_stability {
        let (indices, eigenvalues) = stability_indices(&monodromy, options.stability_tolerance)?;
        (Some(indices), Some(eigenvalues))
    } else {
        (None, None)
    };

    Ok(ContinuationPointDiagnostics {
        monodromy: options.include_monodromy.then_some(monodromy),
        stability_indices: stability,
        eigenvalues,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn continuation_stability_diagnostics_never_succeed_with_nonfinite_values() {
        let mut monodromy = [0.0; 36];
        for index in 0..6 {
            monodromy[index * 6 + index] = 1.0;
        }
        monodromy[13] = f64::NAN;
        let options = ContinuationDiagnosticsOptions {
            include_monodromy: true,
            include_stability: true,
            stability_tolerance: 1.0e-6,
        };

        let error = diagnostics_from_monodromy(monodromy, options)
            .expect_err("non-finite diagnostics must fail atomically");
        assert!(error.to_string().contains("finite monodromy matrix"));
    }
}
