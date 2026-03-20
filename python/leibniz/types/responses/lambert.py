from __future__ import annotations

from ..base import LeibnizBaseModel
from ..models.lambert import LambertPorkchop, LambertTransfer


class LambertTransferResponse(LeibnizBaseModel):
    solver: str
    accepted_steps: int
    rejected_steps: int
    transfer: LambertTransfer


class LambertPorkchopResponse(LeibnizBaseModel):
    porkchop: LambertPorkchop
