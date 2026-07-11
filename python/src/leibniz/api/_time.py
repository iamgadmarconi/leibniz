"""Shared time-grid helpers for Python API builders."""

from __future__ import annotations

import math
from operator import index


def validated_integer(
    value: object,
    *,
    label: str,
    minimum: int | None = None,
    maximum: int | None = None,
) -> int:
    """Return an exact integer without bool or lossy numeric coercion."""
    if isinstance(value, bool):
        raise ValueError(f"{label} must be an integer, not bool")
    try:
        resolved = index(value)
    except TypeError as error:
        raise ValueError(f"{label} must be an integer") from error
    if minimum is not None and resolved < minimum:
        raise ValueError(f"{label} must be at least {minimum}, got {resolved}")
    if maximum is not None and resolved > maximum:
        raise ValueError(f"{label} must not exceed {maximum}, got {resolved}")
    return resolved


def tick_count_from_span(
    *,
    start_s: float,
    end_s: float,
    control_dt_s: float,
    label: str,
) -> int:
    if not math.isfinite(control_dt_s) or control_dt_s <= 0.0:
        raise ValueError(f"{label} control_dt_s must be finite and positive")
    if not math.isfinite(start_s) or not math.isfinite(end_s):
        raise ValueError(f"{label} time_span endpoints must be finite")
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


def resolve_fsw_clock_inputs(
    *,
    time_span: tuple[float, float] | None,
    tick_count: int | None,
    control_dt_s: float,
    label: str,
    required: bool = False,
) -> tuple[int | None, float | None]:
    """Resolve one FSW clock declaration with a single conflict rule.

    When both ``time_span`` and ``tick_count`` are supplied, they must name
    the same number of control intervals. The returned start time is populated
    only when a span was supplied; embedded component specs may deliberately
    discard it because their parent simulation owns the absolute clock.
    """

    resolved_tick_count: int | None = None
    if tick_count is not None:
        try:
            resolved_tick_count = validated_integer(
                tick_count,
                label=f"{label} tick_count",
                minimum=1,
            )
        except ValueError as error:
            raise ValueError(
                f"{label} tick_count must be a positive integer"
            ) from error

    start_s: float | None = None
    if time_span is not None:
        if len(time_span) != 2:
            raise ValueError(f"{label} time_span must be a two-item tuple")
        start_s = float(time_span[0])
        end_s = float(time_span[1])
        derived_tick_count = tick_count_from_span(
            start_s=start_s,
            end_s=end_s,
            control_dt_s=float(control_dt_s),
            label=label,
        )
        if (
            resolved_tick_count is not None
            and resolved_tick_count != derived_tick_count
        ):
            raise ValueError(
                f"{label} tick_count does not match time_span and control_dt_s"
            )
        resolved_tick_count = derived_tick_count

    if required and resolved_tick_count is None:
        raise ValueError(f"{label} clock requires tick_count or time_span")

    return resolved_tick_count, start_s
