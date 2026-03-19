from ..base import LeibnizBaseModel
from ..models.diagnostics import AccelerationDiagnostics


class DiagnosticsResponse(LeibnizBaseModel):
    accepted_steps: int
    rejected_steps: int
    wall_time_ms: float


class AccelerationDiagnosticsResponse(AccelerationDiagnostics):
    """Response wrapper — inherits all fields from AccelerationDiagnostics model."""
    pass
