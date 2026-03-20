from typing import Optional

from ..base import LeibnizBaseModel
from ..models.diagnostics import AccelerationDiagnostics
from ..models.simulation import SimulationResult
from ..responses.diagnostics import DiagnosticsResponse


class SimulationResponse(LeibnizBaseModel):
    simulation: SimulationResult
    diagnostics: DiagnosticsResponse
    acceleration_diagnostics: Optional[AccelerationDiagnostics] = None
