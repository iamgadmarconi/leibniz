from pydantic import field_validator

from ..base import LeibnizBaseModel
from ...core.errors import ValidationError

# Must match native/core propagation::diagnostics::MAX_DIAGNOSTIC_STATE_VALUES
_MAX_DIAGNOSTIC_STATE_VALUES = 12_000_000
_MODEL_DIM = 6
_MAX_DIAGNOSTIC_POINTS = _MAX_DIAGNOSTIC_STATE_VALUES // _MODEL_DIM


class AccelerationDiagnosticsConfig(LeibnizBaseModel):
    """Configuration for acceleration diagnostics output."""
    enabled: bool = False
    max_points: int = 4000

    @field_validator("max_points")
    @classmethod
    def _cap_max_points(cls, v: int) -> int:
        if v < 1:
            raise ValidationError(f"max_points must be >= 1, got {v}")
        if v > _MAX_DIAGNOSTIC_POINTS:
            raise ValidationError(
                f"max_points {v} exceeds native buffer limit of {_MAX_DIAGNOSTIC_POINTS}"
            )
        return v
