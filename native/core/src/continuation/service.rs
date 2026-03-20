use crate::errors::LeibnizResult;
use crate::validation::Validated;

use super::cr3bp::trace_periodic_orbit_family;
use super::request::ContinuationRequest;
use super::types::ContinuationResult;

pub struct ContinuationService;

impl ContinuationService {
    pub fn run(validated: Validated<ContinuationRequest>) -> LeibnizResult<ContinuationResult> {
        let prepared = Self::prepare(validated)?;
        prepared.run()
    }

    pub fn prepare(
        validated: Validated<ContinuationRequest>,
    ) -> LeibnizResult<PreparedContinuation> {
        let request = validated.into_inner();
        Ok(PreparedContinuation { request })
    }
}

pub struct PreparedContinuation {
    request: ContinuationRequest,
}

impl PreparedContinuation {
    fn run(self) -> LeibnizResult<ContinuationResult> {
        match self.request {
            ContinuationRequest::Cr3bpPeriodicOrbit(request) => {
                trace_periodic_orbit_family(&request)
            }
        }
    }
}
