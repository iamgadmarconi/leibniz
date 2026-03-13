from __future__ import annotations

from typing import Any, Mapping

from .common import _field

# Must match native/core propagation::diagnostics::MAX_DIAGNOSTIC_STATE_VALUES
MAX_DIAGNOSTIC_STATE_VALUES = 12_000_000


def acceleration_diagnostics_request(req: Any) -> tuple[bool, int]:
    cfg = _field(req, "acceleration_diagnostics", None)
    if cfg is None:
        return False, 4000
    enabled = bool(_field(cfg, "enabled", False))
    try:
        max_points = int(_field(cfg, "max_points", 4000))
    except Exception:
        max_points = 4000
    return enabled, max(1, max_points)


def cap_max_steps_for_diagnostics(max_steps: int, model_dim: int) -> int:
    """When acceleration diagnostics are enabled, max_steps * model_dim must not exceed
    MAX_DIAGNOSTIC_STATE_VALUES. Returns min(max_steps, allowed_max).
    """
    if model_dim <= 0:
        return max_steps
    allowed = MAX_DIAGNOSTIC_STATE_VALUES // model_dim
    return min(max_steps, allowed) if allowed > 0 else max_steps


def normalize_acceleration_diagnostics(raw: Any) -> dict[str, Any] | None:
    if raw is None or not isinstance(raw, Mapping):
        return None

    sample_times_raw = raw.get("sample_times")
    term_ids_raw = raw.get("term_ids")
    values_flat_raw = raw.get("values_flat")
    if not isinstance(sample_times_raw, (list, tuple)):
        return None
    if not isinstance(term_ids_raw, (list, tuple)):
        return None
    if not isinstance(values_flat_raw, (list, tuple)):
        return None

    try:
        sample_times = [float(v) for v in sample_times_raw]
        term_ids = [str(v) for v in term_ids_raw]
        values_flat = [float(v) for v in values_flat_raw]
    except Exception:
        return None

    n_samples = len(sample_times)
    n_terms = len(term_ids)
    if n_samples == 0 or n_terms == 0:
        return None

    expected_len = n_samples * n_terms * 3
    if len(values_flat) < expected_len:
        return None
    if len(values_flat) > expected_len:
        values_flat = values_flat[:expected_len]

    values_by_term: dict[str, list[list[float]]] = {tid: [] for tid in term_ids}
    k = 0
    for _ in range(n_samples):
        for term_id in term_ids:
            values_by_term[term_id].append(
                [values_flat[k], values_flat[k + 1], values_flat[k + 2]]
            )
            k += 3

    frame = str(raw.get("frame", "propagation"))
    units = str(raw.get("units", "model_acceleration_units"))
    sample_source = str(raw.get("sample_source", "internal_accepted_steps"))
    return {
        "frame": frame,
        "units": units,
        "sample_source": sample_source,
        "sample_times": sample_times,
        "term_ids": term_ids,
        "values_by_term": values_by_term,
    }
