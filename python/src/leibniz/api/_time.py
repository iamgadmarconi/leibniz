"""Shared time-grid helpers for Python API builders."""

from __future__ import annotations


def tick_count_from_span(
    *,
    start_s: float,
    end_s: float,
    control_dt_s: float,
    label: str,
) -> int:
    if control_dt_s <= 0.0:
        raise ValueError(f"{label} control_dt_s must be positive")
    duration_s = end_s - start_s
    if duration_s <= 0.0:
        raise ValueError(f"{label} time_span must have positive duration")
    exact = duration_s / control_dt_s
    rounded = round(exact)
    if abs(exact - rounded) > 1.0e-9:
        raise ValueError(
            f"{label} time_span duration must be an integer multiple of control_dt_s"
        )
    return int(rounded)
