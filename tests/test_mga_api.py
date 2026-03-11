from __future__ import annotations

import math
import sys
import unittest
from datetime import UTC, datetime, timedelta
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "python"))

from server.app import mga_optimize, mga_propagate  # noqa: E402
from server.schemas import MGAOptimizeRequest, MGAPropagateRequest  # noqa: E402
from leibniz.transfers import mga as mga_module  # noqa: E402

MU_SUN = 132_712_440_041.94
AU_KM = 149_597_870.7
BASE_EPOCH = datetime(2026, 1, 1, tzinfo=UTC)
BODY_RADII = {
    "sun": 0.0,
    "earth": AU_KM,
    "venus": 108_208_000.0,
    "mars": 227_939_200.0,
    "ast_433": 240_000_000.0,
}
BODY_PHASES = {
    "sun": 0.0,
    "earth": 0.1,
    "venus": 0.9,
    "mars": 1.7,
    "ast_433": 2.3,
}


def _fake_epoch_to_et(value: str | float) -> float:
    if isinstance(value, (int, float)):
        return float(value)
    text = str(value).strip()
    try:
        return float(text)
    except ValueError:
        dt = datetime.fromisoformat(text.replace("Z", "+00:00"))
        return (dt - BASE_EPOCH).total_seconds()


def _fake_et_to_utc(et: float) -> str:
    return (BASE_EPOCH + timedelta(seconds=float(et))).strftime("%Y-%m-%dT%H:%M:%SZ")


def _fake_get_body_state(body_name: str, et: float) -> list[float]:
    if body_name == "sun":
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    radius = BODY_RADII[body_name]
    theta = BODY_PHASES[body_name] + math.sqrt(MU_SUN / radius**3) * float(et)
    speed = math.sqrt(MU_SUN / radius)
    return [
        radius * math.cos(theta),
        radius * math.sin(theta),
        0.0,
        -speed * math.sin(theta),
        speed * math.cos(theta),
        0.0,
    ]


def _fake_get_body_positions(
    body_names: list[str],
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
) -> dict:
    steps = max(n_samples - 1, 1)
    sample_times = [
        float(epoch_et + t0_offset + (tf_offset - t0_offset) * idx / steps)
        for idx in range(max(n_samples, 1))
    ]
    return {
        "sample_times": sample_times,
        "bodies": {
            body_name: {
                "positions": [
                    _fake_get_body_state(body_name, sample_et)[:3]
                    for sample_et in sample_times
                ],
            }
            for body_name in body_names
        },
    }


class MgaApiTests(unittest.TestCase):
    def test_optimize_and_propagate_patched_conic_solution(self) -> None:
        with (
            patch.object(mga_module, "load_kernels", return_value=None),
            patch.object(mga_module, "epoch_to_et", side_effect=_fake_epoch_to_et),
            patch.object(mga_module, "et_to_utc", side_effect=_fake_et_to_utc),
            patch.object(mga_module, "get_body_state", side_effect=_fake_get_body_state),
            patch.object(mga_module, "get_body_positions", side_effect=_fake_get_body_positions),
        ):
            optimize_result = mga_optimize(MGAOptimizeRequest(
                sequence=["earth", "mars"],
                launch_window=["2026-01-01T00:00:00Z", "2026-03-01T00:00:00Z"],
                launch_vinf_bounds_kms=[0.5, 4.0],
                tof_bounds_days=[180.0, 320.0],
                max_total_tof_days=360.0,
                mission_mode="total_dv_orbit_insertion",
                departure_altitude_km=200.0,
                arrival_altitude_km=300.0,
                arrival_eccentricity=0.0,
                max_revolutions=0,
                allow_short_way=True,
                allow_long_way=False,
                allow_right_branch=True,
                allow_left_branch=False,
                population_size=24,
                generations=3,
            ))

            self.assertTrue(optimize_result["converged"], optimize_result)
            self.assertGreater(len(optimize_result["solutions"]), 0)
            solution = optimize_result["solutions"][0]
            self.assertEqual(solution["mission_mode"], "total_dv_orbit_insertion")
            self.assertEqual(len(solution["departure_state"]), 6)
            self.assertGreater(len(solution["legs"]), 0)
            self.assertIn("decision", solution)

            propagate_result = mga_propagate(MGAPropagateRequest(
                sequence=optimize_result["sequence"],
                launch_epoch_et=solution["launch_epoch_et"],
                launch_epoch_utc=solution["launch_epoch_utc"],
                total_tof_days=solution["total_tof_days"],
                departure_state=solution["departure_state"],
                legs=solution["legs"],
                samples_per_leg=80,
            ))

            self.assertGreater(len(propagate_result["times"]), 10)
            self.assertEqual(len(propagate_result["times"]), len(propagate_result["states"]))
            self.assertIn("earth", propagate_result["body_ephemeris"])
            self.assertIn("mars", propagate_result["body_ephemeris"])

    def test_asteroid_target_mode_accepts_builtin_asteroid_ids(self) -> None:
        with (
            patch.object(mga_module, "load_kernels", return_value=None),
            patch.object(mga_module, "epoch_to_et", side_effect=_fake_epoch_to_et),
            patch.object(mga_module, "et_to_utc", side_effect=_fake_et_to_utc),
            patch.object(mga_module, "get_body_state", side_effect=_fake_get_body_state),
            patch.object(mga_module, "get_body_positions", side_effect=_fake_get_body_positions),
        ):
            result = mga_optimize(MGAOptimizeRequest(
                sequence=["earth", "ast_433"],
                launch_window=["2026-01-01T00:00:00Z", "2026-03-01T00:00:00Z"],
                launch_vinf_bounds_kms=[0.5, 4.0],
                tof_bounds_days=[180.0, 320.0],
                mission_mode="asteroid_target",
                max_revolutions=0,
                allow_short_way=True,
                allow_long_way=False,
                allow_right_branch=True,
                allow_left_branch=False,
                population_size=24,
                generations=3,
            ))

            self.assertTrue(result["converged"], result)
            self.assertGreater(len(result["solutions"]), 0)
            solution = result["solutions"][0]
            self.assertEqual(solution["mission_mode"], "asteroid_target")
            self.assertEqual(solution["legs"][-1]["arrival_body"], "ast_433")
            self.assertGreaterEqual(solution["arrival_dv"], 0.0)


if __name__ == "__main__":
    unittest.main()
