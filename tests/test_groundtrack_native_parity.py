from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "python"))

from leibniz.frames import transforms


def _sample_ephemeris():
    n = 48
    t = np.linspace(0.0, 2.0 * np.pi, n, dtype=np.float64)
    sun = np.zeros((n, 3), dtype=np.float64)
    earth = np.column_stack(
        [
            1.0e8 * np.cos(t),
            1.0e8 * np.sin(t),
            3.0e6 * np.sin(0.5 * t),
        ]
    )
    moon = earth + np.column_stack(
        [
            3.8e5 * np.cos(12.0 * t),
            3.8e5 * np.sin(12.0 * t),
            8.0e4 * np.sin(9.0 * t),
        ]
    )
    return {
        "sun": sun.tolist(),
        "earth": earth.tolist(),
        "moon": moon.tolist(),
    }


def _assert_groundtrack_close(actual: dict, expected: dict) -> None:
    np.testing.assert_allclose(
        np.asarray(actual["subsolar_lon"], dtype=np.float64),
        np.asarray(expected["subsolar_lon"], dtype=np.float64),
        rtol=1e-9,
        atol=1e-7,
    )
    np.testing.assert_allclose(
        np.asarray(actual["subsolar_lat"], dtype=np.float64),
        np.asarray(expected["subsolar_lat"], dtype=np.float64),
        rtol=1e-9,
        atol=1e-7,
    )
    np.testing.assert_allclose(
        np.asarray(actual["lon"], dtype=np.float64),
        np.asarray(expected["lon"], dtype=np.float64),
        rtol=1e-9,
        atol=1e-7,
    )
    np.testing.assert_allclose(
        np.asarray(actual["lat"], dtype=np.float64),
        np.asarray(expected["lat"], dtype=np.float64),
        rtol=1e-9,
        atol=1e-7,
    )


@pytest.mark.parametrize("frame_type", ["sun_inertial", "body_inertial", "body_orbital_rotating"])
def test_native_groundtrack_matches_legacy(monkeypatch: pytest.MonkeyPatch, frame_type: str):
    if not transforms._native_frame_backend_available():
        pytest.skip("native ground-track backend is unavailable")

    body_ephemeris = _sample_ephemeris()
    n_times = 40

    monkeypatch.setenv("LEIBNIZ_FRAME_PY_FALLBACK", "1")
    legacy = transforms.compute_ground_track_terminator(
        body_ephemeris,
        "earth",
        frame_type,
        n_times,
    )
    monkeypatch.delenv("LEIBNIZ_FRAME_PY_FALLBACK", raising=False)
    native = transforms.compute_ground_track_terminator(
        body_ephemeris,
        "earth",
        frame_type,
        n_times,
    )
    assert native is not None
    assert legacy is not None
    _assert_groundtrack_close(native, legacy)


def test_groundtrack_returns_none_for_missing_data(monkeypatch: pytest.MonkeyPatch):
    monkeypatch.delenv("LEIBNIZ_FRAME_PY_FALLBACK", raising=False)
    assert transforms.compute_ground_track_terminator(None, "earth", "sun_inertial", 20) is None
    assert (
        transforms.compute_ground_track_terminator(
            {"earth": [[1.0, 0.0, 0.0]]},
            "earth",
            "sun_inertial",
            20,
        )
        is None
    )
