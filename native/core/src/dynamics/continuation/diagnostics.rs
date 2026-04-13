use super::types::{ContinuationDiagnosticsOptions, ContinuationPointDiagnostics};
use crate::{
    dynamics::dynamics::cr3bp::compute_monodromy, math::linalg::stability_indices,
    runtime::errors::LeibnizResult,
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
    let (stability, eigenvalues) = if options.include_stability {
        let (indices, eigenvalues) = stability_indices(&monodromy, options.stability_tolerance);
        (Some(indices), Some(eigenvalues))
    } else {
        (None, None)
    };

    Ok(Some(ContinuationPointDiagnostics {
        monodromy: options.include_monodromy.then_some(monodromy),
        stability_indices: stability,
        eigenvalues,
    }))
}
