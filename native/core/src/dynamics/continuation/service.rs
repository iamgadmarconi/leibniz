use super::{
    cr3bp::trace_periodic_orbit_family, request::ContinuationRequest, types::ContinuationResult,
};
use crate::{runtime::errors::LeibnizResult, runtime::validation::Validated};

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
