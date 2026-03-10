use std::collections::BTreeMap;

use super::manifold::ManifoldConnectionsSpec;
use super::registry::TransferStrategyId;

#[derive(Debug, Clone)]
pub struct TransferSpec {
    pub strategy: TransferStrategySpec,
}

impl TransferSpec {
    pub fn manifold_connections(spec: ManifoldConnectionsSpec) -> Self {
        Self {
            strategy: TransferStrategySpec::ManifoldConnections(spec),
        }
    }
}

#[derive(Debug, Clone)]
pub enum TransferStrategySpec {
    ManifoldConnections(ManifoldConnectionsSpec),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferKind {
    Ballistic,
    Impulsive,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransferArcSummary {
    pub state: Vec<f64>,
    pub trajectory_index: usize,
    pub sample_index: Option<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransferCandidate {
    pub kind: TransferKind,
    pub delta_v: f64,
    pub point2d: Option<[f64; 2]>,
    pub source: TransferArcSummary,
    pub target: TransferArcSummary,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TransferDiagnostics {
    pub metadata: BTreeMap<String, usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TransferResult {
    pub strategy: TransferStrategyId,
    pub candidates: Vec<TransferCandidate>,
    pub source_points2d: Vec<[f64; 2]>,
    pub target_points2d: Vec<[f64; 2]>,
    pub projection_labels: Option<(String, String)>,
    pub diagnostics: TransferDiagnostics,
}
