from enum import Enum
from typing import Any

from pydantic import field_validator

from ..base import LeibnizBaseModel
from ...core.errors import ValidationError

class IntegratorMethod(str, Enum):
    RK4 = "rk4"
    RK6 = "rk6"
    RK8 = "rk8"
    RK45 = "rk45"
    DOP853 = "dop853"


class IntegratorConfig(LeibnizBaseModel):
    method: IntegratorMethod = IntegratorMethod.DOP853
    rtol: float = 1e-12
    atol: float = 1e-12
    max_step: float = 1e300
    min_step: float = 1e-15
    max_steps: int = 10_000_000
    order: int = 4

    @field_validator("rtol", "atol")
    @classmethod
    def _positive_tolerance(cls, v: float, info: Any) -> float:
        if v <= 0:
            raise ValidationError(f"{info.field_name} must be positive, got {v}")
        return v

    @field_validator("max_step")
    @classmethod
    def _positive_max_step(cls, v: float) -> float:
        if v <= 0:
            raise ValidationError(f"max_step must be positive, got {v}")
        return v

    @field_validator("max_steps")
    @classmethod
    def _bounded_max_steps(cls, v: int) -> int:
        if v < 1 or v > 100_000_000:
            raise ValidationError(f"max_steps must be between 1 and 100_000_000, got {v}")
        return v

    @field_validator("order")
    @classmethod
    def _bounded_order(cls, v: int) -> int:
        if v not in [4, 5, 6, 7, 8]:
            raise ValidationError(f"order must be 4, 5, 6, 7, or 8, got {v}")
        return v