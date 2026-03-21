from __future__ import annotations

from typing import Any

from pydantic import Field, field_validator, model_validator

from ..base import LeibnizBaseModel
from ...catalog.bodies import infer_central_body
from ...core.errors import ValidationError
from ..models.epoch import Epoch
from ..models.lambert import LambertBranch, LambertDirection, LambertPath


class BaseLambertRequest(LeibnizBaseModel):
    departure_body: str
    arrival_body: str
    departure_epoch: Epoch
    arrival_epoch: Epoch
    central_body: str = Field(
        default="sun",
        description="Overwritten after validation: inferred from departure/arrival (e.g. Earth-Moon → earth, Io-Europa → jupiter).",
    )
    direction: LambertDirection = LambertDirection.PROGRADE
    path: LambertPath = LambertPath.SHORT
    branch: LambertBranch = LambertBranch.RIGHT
    revolutions: int = Field(default=0, ge=0)

    @field_validator("departure_body", "arrival_body", "central_body")
    @classmethod
    def _normalize_body(cls, v: str) -> str:
        return v.strip().lower()

    @model_validator(mode="after")
    def _validate(self) -> BaseLambertRequest:
        if self.departure_body == self.arrival_body:
            raise ValidationError("departure_body and arrival_body must be different")
        if self.arrival_epoch.value <= self.departure_epoch.value:
            raise ValidationError("arrival_epoch must be later than departure_epoch")
        self.central_body = infer_central_body(
            self.departure_body, self.arrival_body
        )
        return self


class LambertTransferRequest(BaseLambertRequest):
    n_samples: int = Field(default=400, ge=2)


class LambertPorkchopRequest(BaseLambertRequest):
    departure_window_days: float = Field(default=120.0, gt=0)
    arrival_window_days: float = Field(default=120.0, gt=0)
    departure_grid_size: int = Field(default=31, ge=5, le=81)
    arrival_grid_size: int = Field(default=31, ge=5, le=81)

    @model_validator(mode="before")
    @classmethod
    def _coerce_legacy_grid_size(cls, data: Any) -> Any:
        """Accept legacy ``grid_size`` when the new fields are omitted."""
        if not isinstance(data, dict):
            return data
        merged = dict(data)
        if "grid_size" in merged:
            gs = merged["grid_size"]
            if "departure_grid_size" not in merged:
                merged["departure_grid_size"] = gs
            if "arrival_grid_size" not in merged:
                merged["arrival_grid_size"] = gs
        return merged
