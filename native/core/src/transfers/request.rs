use crate::errors::LeibnizResult;

use super::manifold_connections::{ManifoldConnectionsRequest, ManifoldConnectionsSpec};
use super::types::{TransferSpec, TransferStrategySpec};

#[derive(Debug, Clone)]
pub struct TransferRequest {
    pub(crate) strategy: PreparedTransferRequest,
}

#[derive(Debug, Clone)]
pub(crate) enum PreparedTransferRequest {
    ManifoldConnections(ManifoldConnectionsRequest),
}

impl TransferRequest {
    pub fn from_spec(spec: TransferSpec) -> LeibnizResult<Self> {
        let request = Self {
            strategy: match spec.strategy {
                TransferStrategySpec::ManifoldConnections(spec) => {
                    PreparedTransferRequest::ManifoldConnections(
                        ManifoldConnectionsRequest::from_spec(spec)?,
                    )
                }
            },
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        match &self.strategy {
            PreparedTransferRequest::ManifoldConnections(request) => request.validate(),
        }
    }
}

impl From<ManifoldConnectionsSpec> for TransferSpec {
    fn from(value: ManifoldConnectionsSpec) -> Self {
        TransferSpec::manifold_connections(value)
    }
}
