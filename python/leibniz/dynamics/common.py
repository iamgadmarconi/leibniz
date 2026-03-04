from __future__ import annotations

from typing import Any, Mapping

_NO_OFFSET_MODELS = {"cr3bp"}
_MISSING = object()


def _field(obj: Any, name: str, default: Any = _MISSING) -> Any:
    if isinstance(obj, Mapping):
        if default is _MISSING:
            return obj[name]
        return obj.get(name, default)
    if default is _MISSING:
        return getattr(obj, name)
    return getattr(obj, name, default)


def _dynamics_kind(dynamics: Any) -> str | None:
    kind = _field(dynamics, "type", None)
    if isinstance(kind, str):
        return kind.lower()
    if _field(dynamics, "model_id", None) is not None:
        return "builtin"
    if _field(dynamics, "equations", None) is not None:
        return "custom"
    if _field(dynamics, "bodies", None) is not None:
        return "nbody"
    return None


def is_cr3bp_builtin(req: Any) -> bool:
    dynamics = _field(req, "dynamics")
    return (
        _dynamics_kind(dynamics) == "builtin"
        and str(_field(dynamics, "model_id", "")).lower() == "cr3bp"
    )
