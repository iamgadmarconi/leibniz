from ..base import LeibnizBaseModel

class AccelerationDiagnosticsRequest(LeibnizBaseModel):
    enabled: bool = False
    max_points: int = 4000

