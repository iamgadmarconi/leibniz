use crate::errors::LeibnizResult;

use super::cr3bp::correct_periodic_orbit;
use super::request::CorrectionRequest;
use super::types::CorrectionResult;

pub struct CorrectionService;

impl CorrectionService {
    pub fn run(request: CorrectionRequest) -> LeibnizResult<CorrectionResult> {
        let prepared = Self::prepare(request)?;
        prepared.run()
    }

    pub fn prepare(request: CorrectionRequest) -> LeibnizResult<PreparedCorrection> {
        request.validate()?;
        Ok(PreparedCorrection { request })
    }
}

pub struct PreparedCorrection {
    request: CorrectionRequest,
}

impl PreparedCorrection {
    fn run(self) -> LeibnizResult<CorrectionResult> {
        match self.request {
            CorrectionRequest::Cr3bpPeriodicOrbit(request) => correct_periodic_orbit(&request),
        }
    }
}
