from __future__ import annotations

import pytest

from leibniz.api._time import resolve_fsw_clock_inputs


@pytest.mark.parametrize("label", ["ADCS", "RPO"])
def test_fsw_clock_resolver_rejects_conflicting_declarations_identically(
    label: str,
) -> None:
    with pytest.raises(ValueError) as caught:
        resolve_fsw_clock_inputs(
            time_span=(10.0, 70.0),
            tick_count=59,
            control_dt_s=1.0,
            label=label,
        )

    assert str(caught.value) == (
        f"{label} tick_count does not match time_span and control_dt_s"
    )


@pytest.mark.parametrize("label", ["ADCS", "RPO"])
def test_fsw_clock_resolver_derives_the_same_grid(label: str) -> None:
    assert resolve_fsw_clock_inputs(
        time_span=(10.0, 70.0),
        tick_count=30,
        control_dt_s=2.0,
        label=label,
        required=True,
    ) == (30, 10.0)


@pytest.mark.parametrize(
    ("time_span", "tick_count", "message"),
    [
        ((0.0, float("nan")), None, "time_span endpoints must be finite"),
        ((0.0, 1.0), True, "tick_count must be a positive integer"),
        (None, 1.5, "tick_count must be a positive integer"),
    ],
)
def test_fsw_clock_resolver_rejects_invalid_scalar_inputs(
    time_span: tuple[float, float] | None,
    tick_count: int | float | bool | None,
    message: str,
) -> None:
    with pytest.raises(ValueError, match=message):
        resolve_fsw_clock_inputs(
            time_span=time_span,
            tick_count=tick_count,  # type: ignore[arg-type]
            control_dt_s=1.0,
            label="FSW",
        )
