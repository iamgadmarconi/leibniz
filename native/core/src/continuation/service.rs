use crate::errors::LeibnizResult;

use super::cr3bp::trace_periodic_orbit_family;
use super::request::ContinuationRequest;
use super::types::ContinuationResult;

pub struct ContinuationService;

impl ContinuationService {
    pub fn run(request: ContinuationRequest) -> LeibnizResult<ContinuationResult> {
        let prepared = Self::prepare(request)?;
        prepared.run()
    }

    pub fn prepare(request: ContinuationRequest) -> LeibnizResult<PreparedContinuation> {
        request.validate()?;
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
