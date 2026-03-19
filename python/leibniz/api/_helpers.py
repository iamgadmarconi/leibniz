from typing import Any, Optional

import numpy as np

from ..catalog.bodies import BODY_CATALOG, LeibnizBody
from ..core.errors import ValidationError


def resolve_body(name: str) -> tuple[str, LeibnizBody]:
    """Resolve a body name to its catalog key and entry. Fails fast if unknown."""
    key = name.strip().lower()
    entry = BODY_CATALOG.get(key)
    if entry is None:
        raise ValidationError(f"Unknown body '{name}'.")
    return key, entry


def nullable_grid(grid: Any) -> list[list[Optional[float]]]:
    """Convert a numpy grid to a nested list, replacing non-finite values with None."""
    arr = np.asarray(grid, dtype=np.float64)
    return [
        [None if not np.isfinite(v) else float(v) for v in row]
        for row in arr
    ]


def safe_float(value: Any) -> Optional[float]:
    """Convert to float, returning None if the value is None or non-finite."""
    if value is None:
        return None
    f = float(value)
    return None if not np.isfinite(f) else f
