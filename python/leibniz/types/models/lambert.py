from __future__ import annotations

from enum import Enum


class LambertPath(str, Enum):
    SHORT = "short"
    LONG = "long"


class LambertBranch(str, Enum):
    RIGHT = "right"
    LEFT = "left"


class LambertDirection(str, Enum):
    PROGRADE = "prograde"
    RETROGRADE = "retrograde"


# LambertArc Pydantic model has been collapsed into the native
# LambertTransferSolution type (leibniz._native).
