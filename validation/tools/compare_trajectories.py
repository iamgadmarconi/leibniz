"""Small trajectory comparison helper for validation baselines.

The script intentionally accepts plain CSV-like arrays so it can be used with
Orekit, GMAT, SPICE-generated, or `leibniz` exported histories.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path


def _read_matrix(path: Path) -> list[list[float]]:
    with path.open(newline="") as f:
        reader = csv.reader(f)
        rows: list[list[float]] = []
        for row in reader:
            if not row or row[0].strip().startswith("#"):
                continue
            rows.append([float(value) for value in row])
        return rows


def _rss(values: list[float]) -> float:
    return math.sqrt(sum(value * value for value in values))


def read_matrix(path: Path) -> list[list[float]]:
    return _read_matrix(path)


def compare(actual: list[list[float]], expected: list[list[float]]) -> tuple[float, float, float]:
    if len(actual) != len(expected):
        raise ValueError(f"row count mismatch: actual={len(actual)} expected={len(expected)}")
    if not actual:
        raise ValueError("empty trajectories cannot be compared")

    max_time_abs = 0.0
    max_position_rss = 0.0
    max_velocity_rss = 0.0
    for row_index, (a_row, e_row) in enumerate(zip(actual, expected)):
        if len(a_row) != len(e_row):
            raise ValueError(
                f"column count mismatch at row {row_index}: "
                f"actual={len(a_row)} expected={len(e_row)}"
            )
        if len(a_row) < 7:
            raise ValueError("trajectory rows must contain time plus 6 state components")
        max_time_abs = max(max_time_abs, abs(a_row[0] - e_row[0]))
        state_delta = [a - e for a, e in zip(a_row[1:7], e_row[1:7])]
        max_position_rss = max(max_position_rss, _rss(state_delta[:3]))
        max_velocity_rss = max(max_velocity_rss, _rss(state_delta[3:6]))
    return max_time_abs, max_position_rss, max_velocity_rss


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("actual", type=Path)
    parser.add_argument("expected", type=Path)
    parser.add_argument("--time-abs-s", type=float, default=math.inf)
    parser.add_argument("--position-rss-km", type=float, required=True)
    parser.add_argument("--velocity-rss-km-s", type=float, required=True)
    args = parser.parse_args()

    max_time_abs, max_position_rss, max_velocity_rss = compare(
        _read_matrix(args.actual),
        _read_matrix(args.expected),
    )
    print(f"max_time_abs_s={max_time_abs:.16e}")
    print(f"max_position_rss_km={max_position_rss:.16e}")
    print(f"max_velocity_rss_km_s={max_velocity_rss:.16e}")
    if max_time_abs > args.time_abs_s:
        raise SystemExit("time absolute tolerance exceeded")
    if max_position_rss > args.position_rss_km:
        raise SystemExit("position RSS tolerance exceeded")
    if max_velocity_rss > args.velocity_rss_km_s:
        raise SystemExit("velocity RSS tolerance exceeded")


if __name__ == "__main__":
    main()
