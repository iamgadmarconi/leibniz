from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "python"))

from leibniz.frames import transforms
from server.schemas import ReframeRequest


def _stub_transform_frame(positions_flat, ref_positions_flat, n_points, frame_type):
    pos = np.asarray(positions_flat, dtype=np.float64).reshape(n_points, 3)
    ref = np.asarray(ref_positions_flat, dtype=np.float64).reshape(n_points, 3)
    if frame_type == "sun_inertial":
        out = pos.copy()
    elif frame_type == "body_inertial":
        out = pos - ref
    elif frame_type in {"body_rotating", "body_orbital_rotating"}:
        rel = pos - ref
        out = np.empty_like(rel)
        for i in range(n_points):
            theta = -np.arctan2(ref[i, 1], ref[i, 0])
            s = np.sin(theta)
            c = np.cos(theta)
            out[i, 0] = rel[i, 0] * c - rel[i, 1] * s
            out[i, 1] = rel[i, 0] * s + rel[i, 1] * c
            out[i, 2] = rel[i, 2]
    else:
        raise ValueError(f"unsupported frame_type {frame_type}")
    return out.reshape(-1)


def _sample_inputs():
    n = 24
    t = np.linspace(0.0, 2.0 * np.pi, n, dtype=np.float64)
    sun = np.zeros((n, 3), dtype=np.float64)
    earth = np.column_stack(
        [
            1.0e8 * np.cos(t),
            1.0e8 * np.sin(t),
            5.0e6 * np.sin(0.3 * t),
        ]
    )
    moon = earth + np.column_stack(
        [
            3.8e5 * np.cos(13.0 * t),
            3.8e5 * np.sin(13.0 * t),
            5.0e4 * np.cos(7.0 * t),
        ]
    )
    body_ephemeris = {
        "sun": sun.tolist(),
        "earth": earth.tolist(),
        "moon": moon.tolist(),
    }

    traj = np.column_stack(
        [
            earth[:, 0] + 5000.0 * np.cos(2.0 * t),
            earth[:, 1] + 5000.0 * np.sin(2.0 * t),
            earth[:, 2] + 1000.0 * np.sin(1.7 * t),
            -7.0 * np.sin(2.0 * t),
            7.0 * np.cos(2.0 * t),
            0.3 * np.cos(1.7 * t),
        ]
    )
    sample_times_et = np.linspace(0.0, 7200.0, n, dtype=np.float64).tolist()
    return body_ephemeris, traj.tolist(), sample_times_et


def _assert_transform_results_close(actual: dict, expected: dict) -> None:
    assert set(actual["body_ephemeris"].keys()) == set(expected["body_ephemeris"].keys())
    for body in actual["body_ephemeris"]:
        np.testing.assert_allclose(
            np.asarray(actual["body_ephemeris"][body], dtype=np.float64),
            np.asarray(expected["body_ephemeris"][body], dtype=np.float64),
            rtol=1e-10,
            atol=1e-7,
        )
    np.testing.assert_allclose(
        np.asarray(actual["trajectory_states"], dtype=np.float64),
        np.asarray(expected["trajectory_states"], dtype=np.float64),
        rtol=1e-10,
        atol=1e-7,
    )


@pytest.mark.parametrize(
    "frame_type",
    ["sun_inertial", "body_inertial", "body_orbital_rotating"],
)
def test_native_matches_legacy_for_core_frames(frame_type: str):
    if not transforms._native_frame_backend_available():
        pytest.skip("native frame bundle backend is unavailable")

    body_ephemeris, trajectory_states, sample_times_et = _sample_inputs()
    legacy = transforms.apply_frame(
        body_ephemeris,
        trajectory_states,
        frame_type,
        "earth",
        transform_frame_fn=_stub_transform_frame,
        sample_times_et=sample_times_et,
        trajectory_times_et=sample_times_et,
    )
    native = transforms.apply_frame(
        body_ephemeris,
        trajectory_states,
        frame_type,
        "earth",
        sample_times_et=sample_times_et,
        trajectory_times_et=sample_times_et,
    )
    _assert_transform_results_close(native, legacy)


def test_body_rotating_alias_compatibility():
    body_ephemeris, trajectory_states, sample_times_et = _sample_inputs()
    orbital = transforms.apply_frame(
        body_ephemeris,
        trajectory_states,
        "body_orbital_rotating",
        "earth",
        transform_frame_fn=_stub_transform_frame,
        sample_times_et=sample_times_et,
        trajectory_times_et=sample_times_et,
    )
    alias = transforms.apply_frame(
        body_ephemeris,
        trajectory_states,
        "body_rotating",
        "earth",
        transform_frame_fn=_stub_transform_frame,
        sample_times_et=sample_times_et,
        trajectory_times_et=sample_times_et,
    )
    _assert_transform_results_close(alias, orbital)


def test_reframe_schema_supports_frame_params_and_cr3bp_ids():
    req_default = ReframeRequest()
    assert req_default.frame_params == {}

    req = ReframeRequest(
        frame_type="cr3bp_center_modal",
        reference_body="earth",
        frame_params={"mode": "linear", "mu": 0.0121505856},
    )
    assert req.frame_type == "cr3bp_center_modal"
    assert req.frame_params["mode"] == "linear"


def test_reserved_cr3bp_frame_reports_not_implemented():
    if not transforms._native_frame_backend_available():
        pytest.skip("native frame bundle backend is unavailable")

    body_ephemeris, trajectory_states, sample_times_et = _sample_inputs()
    with pytest.raises(ValueError, match="reserved for future CR3BP support"):
        transforms.apply_frame(
            body_ephemeris,
            trajectory_states,
            "cr3bp_center_modal",
            "earth",
            sample_times_et=sample_times_et,
            trajectory_times_et=sample_times_et,
            frame_params={"mode": "linear"},
        )
