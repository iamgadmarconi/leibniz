#!/usr/bin/env python
"""Build a marengo-viz "marengo-viz/2" scene JSON from leibniz envelopes.

Run with the leibniz venv python (has numpy + spiceypy):

    /Users/gad/Documents/Code/Work/leibniz/.venv/bin/python \
        scripts/make_viz_scene.py \
        --simulate scripts/examples/viz_demo_simulate.json \
        --comms scripts/examples/viz_demo_comms.json \
        --body earth \
        -o /tmp/viz_demo/scene.json

See ``make_viz_scene.md`` next to this file for the envelope-authoring
conventions and the full worked-example / verification recipe.

Design summary
---------------
* The **numerics** (spacecraft trajectory + ADCS telemetry, ground-station
  RF contact windows) come EXCLUSIVELY from running the caller's envelopes
  through the real ``leibniz`` CLI binary (``target/release/leibniz``, or
  ``$LEIBNIZ_CLI`` if set) as a subprocess -- this script never re-derives
  physics.
* The ``--simulate`` result MUST be a SimulationRun with output
  ``schema_version == "3"`` -- there is deliberately no legacy raw-result
  fallback (the request envelope itself stays ``schema_version: "1"``; output
  and request schema versions are distinct numbers on purpose). Per-lane
  visualization truth is ``object_state_samples[*].time_s`` (relative seconds
  anchored at ``trajectory.metadata.epoch_et``) and
  ``object_state_samples[*].state.state_vector``, sliced ONLY through the
  lane's stable ``object_state_layout`` offsets. ``trajectory.metadata.
  state_layout`` (a Debug-formatted string) and ``trajectory.states``/
  ``trajectory.times`` are NEVER read as state truth; ``trajectory`` is kept
  only for ``units``, ``frame`` axes/origin, and ``metadata.epoch_et``.
* The **schema/validation** helpers (``channel``, ``build_adcs_block``,
  ``validate_v2_extras``, ``validate_adcs_block``, ``attach_frame_presets``,
  frame-preset builders, pole/pm channel builder) are imported directly from
  the marengo-viz tools tree (``tools/scene_channels.py``) via a
  ``sys.path`` insert -- that module is pure numpy with no marengo-viz-only
  dependencies, so importing it is not brittle. This script does NOT import
  ``tools/make_mission.py`` (it depends on ``jpl_sbdb``, a network-calling,
  marengo-viz-specific module) -- the handful of small dict-builders that
  live there (``spacecraft_entry``, ``body_entry``, ``catalog_body_entry``,
  ``validate_scene``, the J2000<->ECLIPJ2000 rotation, the RigidBody
  ``state_layout`` regex parser, ``normalize_times``) are REPLICATED locally
  below (clearly marked) rather than imported.
* Body/ground-station ephemeris and body-fixed pole/prime-meridian frames
  come from ``spiceypy`` called DIRECTLY (not via ``leibniz``'s own Python
  bindings): in this checkout ``import leibniz._native`` resolves to a
  *different* sibling repo's stale compiled extension (verified via
  ``leibniz._native.__file__``), so it is unsafe to depend on here. SPICE
  itself is the same CSPICE toolkit / kernel set the leibniz CLI's
  ``--cspice``/``--kernels-dir`` flags point at (spiceypy ships the same
  ``libcspice.dylib`` referenced in the leibniz README), so results are
  bit-for-bit the same physics -- this is a Python-binding substitution,
  not a physics reimplementation. A tiny adapter (``_SpiceCtx``) exposes the
  ``ctx.native.body_states_batch`` / ``ctx.native.pxform_batch`` surface
  ``scene_channels.pole_pm_channels`` expects, so that helper is reused
  unmodified.
"""

from __future__ import annotations

import argparse
import glob as _glob
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

LEIBNIZ_ROOT = Path(__file__).resolve().parents[1]
# LEIBNIZ_CLI overrides the CLI executable path without editing this script
# (e.g. pointing at a different build); LEIBNIZ_ROOT is honored by
# --leibniz-cli/--kernels-dir/--data-dir's own defaults via this constant.
DEFAULT_CLI = Path(
    os.environ.get("LEIBNIZ_CLI", str(LEIBNIZ_ROOT / "target" / "release" / "leibniz"))
)
DEFAULT_KERNELS_DIR = LEIBNIZ_ROOT / "data" / "kernels"
DEFAULT_DATA_DIR = LEIBNIZ_ROOT / "data"
DEFAULT_SCHEMA_TOOLS_DIR = Path("/Users/gad/Documents/Code/Work/marengo-viz/tools")

# ---------------------------------------------------------------------------
# Obliquity rotation (J2000 -> ECLIPJ2000), REPLICATED from marengo-viz
# tools/make_mission.py (SPICE IAU-1980 value, NOT the IAU-2006 value).
# ---------------------------------------------------------------------------
_EPS_RAD = math.radians(84381.448 / 3600.0)
_COS_EPS = math.cos(_EPS_RAD)
_SIN_EPS = math.sin(_EPS_RAD)
# Quaternion (wxyz) taking J2000 coords to ECLIPJ2000 coords (active
# rotation Rx(-eps)); IDENTICAL constant to scene_channels._Q_J2000_TO_ECLIP
# (aliased below once the schema module is imported) so track quats and
# star-tracker measurement quats never disagree on frame.
_Q_J2000_TO_ECLIP = np.array(
    [math.cos(_EPS_RAD / 2.0), -math.sin(_EPS_RAD / 2.0), 0.0, 0.0]
)


def j2000_to_eclipj2000(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, dtype=np.float64)
    out = np.empty_like(v)
    out[..., 0] = v[..., 0]
    out[..., 1] = _COS_EPS * v[..., 1] + _SIN_EPS * v[..., 2]
    out[..., 2] = -_SIN_EPS * v[..., 1] + _COS_EPS * v[..., 2]
    return out


def _quat_mul_wxyz(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2[..., 0], q2[..., 1], q2[..., 2], q2[..., 3]
    return np.stack(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        axis=-1,
    )


def quats_body_to_eclip(q_body_to_j2000: np.ndarray) -> np.ndarray:
    return _quat_mul_wxyz(
        _Q_J2000_TO_ECLIP, np.asarray(q_body_to_j2000, dtype=np.float64)
    )


def normalize_times(
    times: np.ndarray, metadata_epoch_et: float
) -> tuple[np.ndarray, float]:
    """Leibniz frozen time convention: ``object_state_samples[*].time_s``
    values are RELATIVE seconds anchored at ``trajectory.metadata.epoch_et``
    (absolute ET = epoch_et + time_s). If the first sample is not zero, this
    rebases it to relative t=0 and advances the epoch anchor by the same
    amount, so the returned series always starts at 0. Returns
    ``(rel_s, anchor_et)``."""
    times = np.asarray(times, dtype=np.float64)
    t0 = float(times[0])
    return times - t0, metadata_epoch_et + t0


def et_to_utc_approx(et: float) -> str:
    """Frozen display-only ET->UTC rule (tools/README.md); used only if
    SPICE init fails for some reason (``--no-spice-ctx``)."""
    from datetime import datetime, timezone

    unix_s = (946727935816 + et * 1000.0) / 1000.0
    return datetime.fromtimestamp(unix_s, tz=timezone.utc).strftime(
        "%Y-%m-%dT%H:%M:%S.%f"
    )[:-3]


# ---------------------------------------------------------------------------
# Minimal scene dict-builders, REPLICATED from make_mission.py (that module
# is not imported: it depends on jpl_sbdb, a network-calling, marengo-viz
# specific module unrelated to this exporter).
# ---------------------------------------------------------------------------


def default_model_ref() -> dict:
    return {"file": "models/default/satellite.obj", "scale_m": 0.022}


def body_entry(
    name, kind, radius_km, color, times_s=None, positions_km=None, vectors=None
):
    entry = {
        "name": name,
        "kind": kind,
        "radius_km": float(radius_km),
        "color": color,
        "times_s": None if times_s is None else [float(t) for t in times_s],
        "positions_km": None
        if positions_km is None
        else [[float(x) for x in row] for row in np.asarray(positions_km)],
    }
    if vectors:
        entry["vectors"] = vectors
    return entry


BODY_RADIUS_KM = {
    "sun": 696000.0,
    "mercury": 2439.7,
    "venus": 6051.8,
    "earth": 6371.0,
    "moon": 1737.4,
    "mars": 3389.5,
    "jupiter": 69911.0,
    "saturn": 58232.0,
}
BODY_COLOR = {
    "sun": "#ffc84f",
    "mercury": "#9c8f84",
    "venus": "#e6c98a",
    "earth": "#4f8fd9",
    "moon": "#b8b8b8",
    "mars": "#d97b52",
    "jupiter": "#d9a26b",
    "saturn": "#e0cba8",
}
DEFAULT_BODY_COLOR = "#aaaaaa"
DEFAULT_BODY_RADIUS_KM = 1.0  # small bodies (asteroids/custom) with no catalog radius


def catalog_body_entry(name, times_s=None, positions_km=None, vectors=None):
    key = name.lower()
    kind = "star" if key == "sun" else "planet"
    return body_entry(
        name=key,
        kind=kind,
        radius_km=BODY_RADIUS_KM.get(key, DEFAULT_BODY_RADIUS_KM),
        color=BODY_COLOR.get(key, DEFAULT_BODY_COLOR),
        times_s=times_s,
        positions_km=positions_km,
        vectors=vectors,
    )


def spacecraft_entry(
    name,
    color,
    times_s,
    positions_km,
    quats_wxyz=None,
    events=None,
    model=None,
    vectors=None,
    adcs=None,
):
    entry = {
        "name": name,
        "color": color,
        "times_s": [float(t) for t in times_s],
        "positions_km": [[float(x) for x in row] for row in np.asarray(positions_km)],
        "quats_wxyz": None
        if quats_wxyz is None
        else [[float(x) for x in row] for row in np.asarray(quats_wxyz)],
        "events": events or [],
    }
    if model:
        entry["model"] = model
    if vectors:
        entry["vectors"] = vectors
    if adcs:
        entry["adcs"] = adcs
    return entry


def _check_track(label: str, times, positions):
    t = np.asarray(times, dtype=np.float64)
    p = np.asarray(positions, dtype=np.float64)
    if t.ndim != 1 or p.shape != (t.size, 3):
        raise ValueError(f"{label}: bad track shapes times{t.shape} positions{p.shape}")
    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(p)):
        raise ValueError(f"{label}: non-finite values in track")
    if t.size >= 2 and not np.all(np.diff(t) > 0.0):
        raise ValueError(f"{label}: times not strictly ascending")


def validate_scene_basics(scene: dict, sch) -> None:
    """Loud pre-write validation: track shapes/quats (replicated from
    make_mission.py's ``validate_scene``) plus the imported v2-extras check.
    """
    meta = scene["meta"]
    for key in ("epoch_et", "t0_s", "t1_s"):
        if not math.isfinite(float(meta[key])):
            raise ValueError(f"meta.{key} not finite")
    for b in scene["bodies"]:
        if (b["times_s"] is None) != (b["positions_km"] is None):
            raise ValueError(f"body {b['name']}: times/positions null mismatch")
        if b["times_s"] is not None:
            _check_track(f"body {b['name']}", b["times_s"], b["positions_km"])
    for sc in scene["spacecraft"]:
        _check_track(f"spacecraft {sc['name']}", sc["times_s"], sc["positions_km"])
        if sc["quats_wxyz"] is not None:
            q = np.asarray(sc["quats_wxyz"], dtype=np.float64)
            if q.shape != (len(sc["times_s"]), 4) or not np.all(np.isfinite(q)):
                raise ValueError(f"spacecraft {sc['name']}: bad quats")
            norm_err = np.abs(np.linalg.norm(q, axis=1) - 1.0)
            if np.any(norm_err > 1e-6):
                raise ValueError(
                    f"spacecraft {sc['name']}: non-unit quaternions "
                    f"(max |norm-1| = {float(np.max(norm_err)):.3e})"
                )
    sch.validate_v2_extras(scene)


# ---------------------------------------------------------------------------
# SPICE (spiceypy, DIRECT -- see module docstring for why not leibniz._native)
# ---------------------------------------------------------------------------


class _SpiceCtx:
    """Adapter exposing the ``ctx.native.body_states_batch`` /
    ``ctx.native.pxform_batch`` surface ``scene_channels`` helpers expect,
    backed by spiceypy called directly."""

    def __init__(self, kernels_dir: Path):
        import spiceypy as spice

        self._spice = spice
        self._custom_naif: dict[str, str] = {}
        for pattern in ("*.tls", "*.tpc", "*.bsp", "*.bpc", "*.tf"):
            for kf in sorted(kernels_dir.glob(pattern)):
                spice.furnsh(str(kf))
        self.native = self  # so callers can do ctx.native.X(...)

    def add_body(self, name: str, naif_id: int, kernel: str | None = None) -> None:
        """Register a custom body's NAIF ID (and optionally furnsh a kernel
        that provides its ephemeris) so it becomes resolvable by name."""
        if kernel:
            self._spice.furnsh(str(kernel))
        self._custom_naif[name.strip().lower()] = str(int(naif_id))

    def _target(self, name: str) -> str:
        key = name.strip().lower()
        return self._custom_naif.get(key, name)

    def body_states_batch(self, names, times, observer="10", frame="ECLIPJ2000"):
        out = {}
        for name in names:
            targ = self._target(name)
            rows = [
                self._spice.spkezr(targ, float(et), frame, "NONE", observer)[0]
                for et in times
            ]
            out[name] = np.asarray(rows, dtype=np.float64)
        return out

    def pxform_batch(self, from_frame: str, to_frame: str, ets):
        return np.asarray(
            [self._spice.pxform(from_frame, to_frame, float(et)) for et in ets],
            dtype=np.float64,
        )

    def et_to_utc(self, et: float) -> str:
        return self._spice.et2utc(float(et), "ISOC", 3)

    def epoch_to_et(self, utc: str) -> float:
        return float(self._spice.str2et(utc))


# DSN dish id convention: "dss-NN" -> NAIF ID 399000+NN (confirmed against
# data/kernels/earthstns_itrf93_201023.bsp's spkobj listing for DSS-14/-24/
# -34/etc.). Anything else needs an explicit --station-naif override.
_DSS_RE = re.compile(r"^dss-?(\d+)$", re.IGNORECASE)


def guess_station_naif_id(station_id: str) -> int | None:
    m = _DSS_RE.match(station_id.strip())
    return 399000 + int(m.group(1)) if m else None


# ---------------------------------------------------------------------------
# leibniz CLI subprocess execution
# ---------------------------------------------------------------------------


class LeibnizCli:
    def __init__(
        self, cli_path: Path, cspice: str | None, kernels_dir: Path, data_dir: Path
    ):
        self.cli_path = cli_path
        self.cspice = cspice
        self.kernels_dir = kernels_dir
        self.data_dir = data_dir

    def _backend_args(self) -> list[str]:
        if not self.cspice:
            return []
        return [
            "--cspice",
            self.cspice,
            "--kernels-dir",
            str(self.kernels_dir),
            "--data-dir",
            str(self.data_dir),
        ]

    def run_spec(self, subcommand: list[str], spec: dict, fmt: str = "json") -> str:
        """Write ``spec`` to a temp file and run
        ``leibniz <subcommand...> <spec-file> --format <fmt> --quiet``.
        Returns raw stdout (verbatim -- callers parse json or ndjson)."""
        with tempfile.NamedTemporaryFile(
            "w", suffix=".spec.json", prefix="make_viz_scene_", delete=False
        ) as f:
            json.dump(spec, f)
            spec_path = f.name
        cmd = [
            str(self.cli_path),
            *subcommand,
            spec_path,
            "--format",
            fmt,
            "--quiet",
            *self._backend_args(),
        ]
        proc = subprocess.run(cmd, capture_output=True)
        Path(spec_path).unlink(missing_ok=True)
        if proc.returncode != 0:
            raise RuntimeError(
                f"leibniz CLI failed (rc={proc.returncode}): {' '.join(cmd)}\n"
                f"stderr: {proc.stderr.decode(errors='replace')}\n"
                f"stdout: {proc.stdout.decode(errors='replace')[:4000]}"
            )
        return proc.stdout.decode()


def load_envelope(path: str) -> tuple[dict, str | None]:
    """Load an envelope JSON file. Returns (spec, operation). Accepts either
    a full ``{schema_version, operation, spec}`` envelope or a bare spec
    (operation ``None`` in that case -- caller must already know it)."""
    obj = json.loads(Path(path).read_text())
    if "spec" in obj and "operation" in obj:
        return obj["spec"], obj["operation"]
    return obj, None


# ---------------------------------------------------------------------------
# Simulate result -> spacecraft track + ADCS block
# ---------------------------------------------------------------------------


class _WheelSpec:
    __slots__ = ("name", "max_momentum_nms")

    def __init__(self, name: str, max_momentum_nms: float):
        self.name = name
        self.max_momentum_nms = max_momentum_nms


def _wheel_specs_from_spec(sim_spec: dict, spacecraft_id: str) -> list[_WheelSpec]:
    for sc in sim_spec.get("spacecraft", []):
        if sc["id"] == spacecraft_id:
            rws = (
                sc.get("spacecraft", {}).get("attitude", {}).get("reaction_wheels", [])
            )
            return [_WheelSpec(rw["name"], rw["max_momentum_nms"]) for rw in rws]
    return []


def require_schema_v3_simulate_result(result: dict, source: str) -> None:
    """Hard-reject any raw leibniz result that is not an ``ok`` SimulationRun
    at output ``schema_version == "3"``. There is deliberately no fallback
    for older/legacy raw-result shapes -- callers must re-run through a
    current CLI build. (The *request* envelope schema_version, "1", is a
    different number on purpose and is not checked here.)"""
    if not result.get("ok", False):
        raise RuntimeError(f"{source}: leibniz result not ok: {result.get('error')}")
    if result.get("operation") != "simulate":
        raise ValueError(
            f"{source}: expected a leibniz 'simulate' result, got "
            f"operation={result.get('operation')!r}"
        )
    schema_version = result.get("schema_version")
    if schema_version != "3":
        raise ValueError(
            f"{source}: unsupported leibniz SimulationRun schema_version "
            f"{schema_version!r}; make_viz_scene.py requires output "
            "schema_version \"3\" and has NO legacy raw-result fallback -- "
            "rebuild/rerun with a current leibniz CLI."
        )


def _layout_offset(
    layout: dict, key: str, width: int, dim: int, sc_id: str, *, required: bool
) -> int | None:
    """Read one nullable numeric offset off a lane's stable
    ``object_state_layout`` descriptor, bounds-checked against ``dim``.
    Position/velocity are required to render; quat/omega are optional
    (``None`` there means "no such track", e.g. no attitude)."""
    value = layout.get(key)
    if value is None:
        if required:
            raise ValueError(
                f"spacecraft {sc_id!r}: object_state_layout.{key} is required to render "
                "(missing position/velocity offset)"
            )
        return None
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(
            f"spacecraft {sc_id!r}: object_state_layout.{key} must be an integer or null"
        )
    if value < 0 or value + width > dim:
        raise ValueError(
            f"spacecraft {sc_id!r}: object_state_layout.{key}={value} with width {width} "
            f"is outside dim={dim}"
        )
    return value


def extract_spacecraft_track(sc_result: dict) -> dict:
    """Parse one schema-v3 ``simulate`` CLI result spacecraft lane into a
    normalized ECLIPJ2000 track.

    Per-lane visualization truth is ``object_state_samples[*].time_s``
    (ascending, relative seconds anchored at ``trajectory.metadata.epoch_et``;
    rebased to t=0 by ``normalize_times`` if the first sample is nonzero) and
    ``object_state_samples[*].state.state_vector``, sliced ONLY via the
    lane's stable ``object_state_layout`` descriptor (nullable numeric
    ``position_offset``/``velocity_offset``/``quat_offset``/``omega_offset``,
    ``dim``, optional ``mass_index``). This NEVER parses
    ``trajectory.metadata.state_layout`` (a Debug-formatted string) and NEVER
    treats ``trajectory.states``/``trajectory.times`` as state truth --
    ``trajectory`` is consulted only for ``units``, ``frame`` axes/origin, and
    ``metadata.epoch_et``. A null ``quat_offset`` simply means the lane has no
    attitude track (not an error); missing position/velocity offsets are
    rejected loudly since the lane would have nothing renderable.
    """
    sc_id = sc_result.get("id")
    traj = sc_result.get("trajectory")
    if not isinstance(traj, dict):
        raise ValueError(f"spacecraft {sc_id!r}: trajectory is required (units/frame/epoch)")
    if traj.get("units") != "dimensional_km":
        raise ValueError(
            f"spacecraft {sc_id!r}: trajectory.units must be 'dimensional_km', "
            f"got {traj.get('units')!r}"
        )
    frame = traj.get("frame") or {}
    axes = (frame.get("axes") or "j2000").lower()
    metadata = traj.get("metadata") or {}
    if metadata.get("epoch_et") is None:
        raise ValueError(f"spacecraft {sc_id!r}: trajectory.metadata.epoch_et is required")
    epoch_et = float(metadata["epoch_et"])

    layout = sc_result.get("object_state_layout")
    if not isinstance(layout, dict):
        raise ValueError(f"spacecraft {sc_id!r}: object_state_layout is required")
    dim = layout.get("dim")
    if isinstance(dim, bool) or not isinstance(dim, int) or dim <= 0:
        raise ValueError(f"spacecraft {sc_id!r}: object_state_layout.dim must be a positive int")

    position_offset = _layout_offset(layout, "position_offset", 3, dim, sc_id, required=True)
    velocity_offset = _layout_offset(layout, "velocity_offset", 3, dim, sc_id, required=True)
    quat_offset = _layout_offset(layout, "quat_offset", 4, dim, sc_id, required=False)
    omega_offset = _layout_offset(layout, "omega_offset", 3, dim, sc_id, required=False)

    samples = sc_result.get("object_state_samples")
    if not isinstance(samples, list) or len(samples) < 2:
        raise ValueError(
            f"spacecraft {sc_id!r}: object_state_samples must be an array with >= 2 rows"
        )

    times_list: list[float] = []
    rows: list[list[float]] = []
    for i, sample in enumerate(samples):
        state = (sample or {}).get("state") or {}
        vector = state.get("state_vector")
        if not isinstance(vector, list) or len(vector) != dim:
            raise ValueError(
                f"spacecraft {sc_id!r}: object_state_samples[{i}].state.state_vector "
                f"must have dim={dim} values"
            )
        try:
            time_s = float(sample["time_s"])
            row = [float(v) for v in vector]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(
                f"spacecraft {sc_id!r}: object_state_samples[{i}] has a non-numeric "
                "time_s or state_vector"
            ) from exc
        times_list.append(time_s)
        rows.append(row)

    times = np.asarray(times_list, dtype=np.float64)
    if (
        times.size < 2
        or not np.all(np.isfinite(times))
        or not np.all(np.diff(times) > 0.0)
    ):
        raise ValueError(
            f"spacecraft {sc_id!r}: object_state_samples[*].time_s must be finite and "
            "strictly ascending"
        )
    states = np.asarray(rows, dtype=np.float64)
    if not np.all(np.isfinite(states)):
        raise ValueError(f"spacecraft {sc_id!r}: object_state_samples contain non-finite values")

    rel_s, anchor_et = normalize_times(times, epoch_et)

    pos = states[:, position_offset : position_offset + 3]
    vel = states[:, velocity_offset : velocity_offset + 3]
    quats = None if quat_offset is None else states[:, quat_offset : quat_offset + 4]
    omega = None if omega_offset is None else states[:, omega_offset : omega_offset + 3]

    if axes == "j2000":
        pos = j2000_to_eclipj2000(pos)
        vel = j2000_to_eclipj2000(vel)
        if quats is not None:
            quats = quats_body_to_eclip(quats)
    elif axes == "eclipj2000":
        pass
    else:
        raise ValueError(f"unsupported trajectory frame axes: {axes!r}")

    return {
        "id": sc_id,
        "rel_s": rel_s,
        "anchor_et": anchor_et,
        "positions_km": pos,
        "velocities_km_s": vel,
        "quats_wxyz": quats,
        "omega_b_rad_s": omega,
        "origin": (frame.get("origin") or "sun").lower(),
    }


class _AdcsPayloadAdapter:
    """Wrap the CLI's raw ``AdcsResponseDto`` JSON payload
    (``spacecraft[i].components.<id>.payload``) with the attribute surface
    ``scene_channels.build_adcs_block`` expects (mirroring
    ``leibniz.api.adcs.results.AdcsResult``). Drops the terminal lifecycle
    row from the top-level telemetry series (control ticks + 1 terminal
    row); nav/sensor grids are already tick-grid with NO terminal row, so
    they are used verbatim. ``sensors``/``mode_transitions``/``desat_events``
    already carry the exact JSON keys ``build_adcs_block`` reads, so they
    pass through unmodified.
    """

    def __init__(self, payload: dict):
        tel = payload["telemetry"]
        nav = payload["nav"]
        n_total = len(tel["times_s"])
        keep = slice(0, max(n_total - 1, 0))  # drop the terminal row

        def series3(values):
            if not values:
                return None
            return np.asarray(values, dtype=np.float64)[keep]

        self.times_s = np.asarray(tel["times_s"], dtype=np.float64)[keep]
        self.omega_true = series3(tel["omega_true_b_rad_s"])
        self.omega_ref = series3(tel.get("omega_ref_b_rad_s"))
        self.torque_cmd = series3(tel.get("torque_cmd_b_nm"))
        self.torque_achieved = series3(tel.get("torque_achieved_b_nm"))
        self.mtq_dipole_cmd = series3(tel.get("mtq_dipole_cmd_b_a_m2"))

        wheel_count = int(tel.get("wheel_count") or 0)

        def wheel_matrix(flat):
            if not flat or wheel_count == 0:
                return None
            arr = np.asarray(flat, dtype=np.float64).reshape(n_total, wheel_count)
            return arr[keep]

        self.wheel_momentum = wheel_matrix(tel.get("wheel_momentum_nms"))
        self.wheel_torque = wheel_matrix(tel.get("wheel_torque_nm"))

        self.nav_times_s = np.asarray(nav["times_s"], dtype=np.float64)
        self.attitude_err = (
            np.asarray(nav["attitude_err_rad"], dtype=np.float64)
            if nav.get("attitude_err_rad")
            else None
        )
        self.bias_est = (
            np.asarray(nav["bias_est_rad_s"], dtype=np.float64)
            if nav.get("bias_est_rad_s")
            else None
        )
        self.cov_diag = (
            np.asarray(nav["cov_diag"], dtype=np.float64)
            if nav.get("cov_diag")
            else None
        )
        self.nees = (
            np.asarray(nav["nees"], dtype=np.float64) if nav.get("nees") else None
        )
        self.dropouts = [None] * int(nav.get("dropout_count") or 0)

        self.sensors = list(payload.get("sensors") or [])
        self.mode_transitions = list(payload.get("mode_transitions") or [])
        self.desat_events = list(payload.get("desat_events") or [])


# ---------------------------------------------------------------------------
# Comms contact windows
# ---------------------------------------------------------------------------


def parse_ndjson_rows(text: str) -> list[dict]:
    rows = []
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        obj = json.loads(line)
        if obj.get("kind") in ("meta", "summary"):
            continue
        rows.append(obj)
    return rows


def extract_contact_windows(
    rows: list[dict], station_id: str
) -> list[tuple[float, float]]:
    return [
        (float(r["start_epoch_et_s"]), float(r["end_epoch_et_s"]))
        for r in rows
        if r.get("kind") == "contact" and r.get("station_id") == station_id
    ]


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


def _default_cspice() -> str:
    pattern = str(LEIBNIZ_ROOT / ".venv" / "**" / "libcspice.*")
    candidates = sorted(_glob.glob(pattern, recursive=True))
    if not candidates:
        raise RuntimeError(f"could not find libcspice under {LEIBNIZ_ROOT / '.venv'}")
    return candidates[0]


def parse_body_arg(arg: str) -> tuple[str, int | None]:
    """``--body`` syntax: "name" or "name:naif_id"."""
    if ":" in arg:
        name, naif_id = arg.split(":", 1)
        return name.strip(), int(naif_id)
    return arg.strip(), None


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--simulate", required=True, help="simulate envelope/spec JSON path")
    p.add_argument(
        "--comms",
        action="append",
        default=[],
        help="comms-contacts or comms-link-budget envelope JSON path (repeatable)",
    )
    p.add_argument(
        "--body",
        action="append",
        default=[],
        help='additional SPICE body track, "name" or "name:naif_id" (repeatable)',
    )
    p.add_argument(
        "--station-naif",
        action="append",
        default=[],
        help='"station_id:naif_id" override for a comms ground '
        "terminal not matching the dss-NN convention "
        "(repeatable)",
    )
    p.add_argument("--name", default=None, help="scene display name")
    p.add_argument(
        "--colors",
        default=None,
        help="comma-separated hex colors, one per spacecraft in "
        "simulate-envelope order",
    )
    p.add_argument("-o", "--output", required=True, help="scene JSON output path")
    p.add_argument(
        "--leibniz-cli",
        default=str(DEFAULT_CLI),
        help="leibniz CLI executable path (default: $LEIBNIZ_CLI if set, else "
        "target/release/leibniz next to this script)",
    )
    p.add_argument(
        "--cspice", default=None, help="libcspice path (default: auto-find in .venv)"
    )
    p.add_argument("--kernels-dir", default=str(DEFAULT_KERNELS_DIR))
    p.add_argument("--data-dir", default=str(DEFAULT_DATA_DIR))
    p.add_argument("--schema-tools-dir", default=str(DEFAULT_SCHEMA_TOOLS_DIR))
    p.add_argument(
        "--analytic",
        action="store_true",
        help="do not pass --cspice/--kernels-dir to the leibniz CLI "
        "calls (only valid if every envelope is SPICE-free)",
    )
    args = p.parse_args(argv)

    sys.path.insert(0, args.schema_tools_dir)
    import scene_channels as sch  # noqa: E402  (path-insert import, by design)

    cspice = None if args.analytic else (args.cspice or _default_cspice())
    cli = LeibnizCli(
        Path(args.leibniz_cli), cspice, Path(args.kernels_dir), Path(args.data_dir)
    )
    ctx = _SpiceCtx(Path(args.kernels_dir))

    notes: list[str] = []

    # -- 1. simulate ---------------------------------------------------------
    sim_spec, sim_op = load_envelope(args.simulate)
    if sim_op not in (None, "simulate"):
        raise ValueError(
            f"--simulate envelope has operation {sim_op!r}, expected 'simulate'"
        )
    sim_stdout = cli.run_spec(["simulate"], sim_spec, fmt="json")
    sim_result = json.loads(sim_stdout)
    require_schema_v3_simulate_result(sim_result, args.simulate)

    colors = [c.strip() for c in args.colors.split(",")] if args.colors else []
    default_colors = ["#7ef0d4", "#f07ea0", "#c8f07e", "#7ea0f0", "#f0c87e"]

    tracks = [extract_spacecraft_track(sc) for sc in sim_result["spacecraft"]]
    if not tracks:
        raise ValueError("simulate result contains no spacecraft trajectories")
    origins = {t["origin"] for t in tracks}
    if len(origins) != 1:
        raise ValueError(
            f"mixed trajectory origins in one result are not supported: {origins}"
        )
    origin = next(iter(origins))

    epoch_et = tracks[0]["anchor_et"]
    for t in tracks:
        t["scene_times_s"] = t["rel_s"] + (t["anchor_et"] - epoch_et)

    t0_s = min(float(t["scene_times_s"][0]) for t in tracks)
    t1_s = max(float(t["scene_times_s"][-1]) for t in tracks)

    spacecraft_by_id = {sc["id"]: sc for sc in sim_result["spacecraft"]}
    scene_spacecraft = []
    for i, tr in enumerate(tracks):
        sc_result = spacecraft_by_id[tr["id"]]
        color = (
            colors[i] if i < len(colors) else default_colors[i % len(default_colors)]
        )

        vectors = []
        ts, ps, vs = tr["scene_times_s"], tr["positions_km"], tr["velocities_km_s"]
        idx = sch.downsample_indices(ts.size)
        t_c, p_c, v_c = ts[idx], ps[idx], vs[idx]
        if origin == "sun":
            vectors.append(sch.sun_channel(t_c, p_c, [0.0, 0.0, 0.0]))
        else:
            sun_states = ctx.native.body_states_batch(
                ["sun"],
                (epoch_et + t_c).tolist(),
                observer=origin.upper(),
                frame="ECLIPJ2000",
            )
            vectors.append(sch.sun_channel(t_c, p_c, sun_states["sun"][:, 0:3]))
            vectors.append(sch.nadir_channel(t_c, p_c))
        vectors.append(sch.velocity_channel(t_c, v_c))
        if tr["quats_wxyz"] is not None:
            vectors.extend(sch.body_axis_channels())
            if tr["omega_b_rad_s"] is not None:
                omega_ch = sch.omega_channel(tr["scene_times_s"], tr["omega_b_rad_s"])
                if omega_ch is not None:
                    vectors.append(omega_ch)

        adcs_block = None
        for component_id, component in sc_result.get("components", {}).items():
            if component.get("kind") != "adcs":
                continue
            wheels = _wheel_specs_from_spec(sim_spec, tr["id"])
            adapter = _AdcsPayloadAdapter(component["payload"])
            adcs_block = sch.build_adcs_block(adapter, wheels=wheels or None)
            break  # one adcs component per spacecraft in this exporter

        scene_spacecraft.append(
            spacecraft_entry(
                tr["id"],
                color,
                tr["scene_times_s"],
                tr["positions_km"],
                quats_wxyz=tr["quats_wxyz"],
                model=default_model_ref(),
                vectors=vectors,
                adcs=adcs_block,
            )
        )

    # -- 2. bodies (origin, pinned) ------------------------------------------
    bodies = [
        body_entry(
            origin,
            "star" if origin == "sun" else "planet",
            BODY_RADIUS_KM.get(origin, DEFAULT_BODY_RADIUS_KM),
            BODY_COLOR.get(origin, DEFAULT_BODY_COLOR),
            vectors=sch.pole_pm_channels(ctx, origin, epoch_et, t0_s, t1_s),
        )
    ]

    # -- 3. extra --body tracks -----------------------------------------------
    if args.body:
        span_rel = np.linspace(t0_s, t1_s, 720)
        abs_times = (epoch_et + span_rel).tolist()
        for raw in args.body:
            name, naif_id = parse_body_arg(raw)
            if naif_id is not None:
                ctx.add_body(name, naif_id=naif_id)
            states = ctx.native.body_states_batch(
                [name], abs_times, observer=origin.upper(), frame="ECLIPJ2000"
            )
            bodies.append(
                catalog_body_entry(
                    name,
                    times_s=span_rel,
                    positions_km=states[name][:, 0:3],
                    vectors=sch.pole_pm_channels(ctx, name, epoch_et, t0_s, t1_s),
                )
            )

    # -- 4. comms envelopes: ground-terminal tracks + contact-window links --
    station_naif_overrides = {}
    for entry in args.station_naif:
        sid, naif_id = entry.split(":", 1)
        station_naif_overrides[sid.strip().lower()] = int(naif_id)

    links: list[dict] = []
    for comms_path in args.comms:
        comms_spec, comms_op = load_envelope(comms_path)
        align_id = comms_spec.pop("_align_spacecraft_id", None)
        if align_id is not None:
            sim_sc = next(
                (sc for sc in sim_spec["spacecraft"] if sc["id"] == align_id), None
            )
            if sim_sc is None:
                raise ValueError(
                    f"{comms_path}: _align_spacecraft_id {align_id!r} does not name a "
                    f"spacecraft in --simulate ({[sc['id'] for sc in sim_spec['spacecraft']]})"
                )
            trk = sim_sc["initial_state"]["layout"]
            trk = trk.get(
                "translational_km", trk
            )  # rigid_body nests it; translational is flat
            comms_spec["propagation"]["scenario"] = sim_spec["scenario"]
            comms_spec["propagation"]["spacecraft"] = sim_sc["spacecraft"]
            comms_spec["propagation"]["initial_state"] = {
                "time": sim_sc["initial_state"]["time"],
                "frame": sim_sc["initial_state"]["frame"],
                "layout": {
                    "type": "translational",
                    "position_km": trk["position_km"],
                    "velocity_kms": trk["velocity_kms"],
                },
            }
            comms_spec["propagation"]["options"] = sim_spec["options"]

        if comms_op == "comms-contacts":
            sub = "contacts"
        elif comms_op == "comms-link-budget":
            sub = "link-budget"
        else:
            raise ValueError(
                f"--comms envelope {comms_path!r} has operation {comms_op!r}, expected "
                "'comms-contacts' or 'comms-link-budget'"
            )

        rows_text = cli.run_spec(["comms", sub], comms_spec, fmt="ndjson")
        rows = parse_ndjson_rows(rows_text)

        if sub != "contacts":
            notes.append(
                f"{comms_path}: comms-link-budget executed and validated, but this "
                "exporter does not extract scene links from link-budget rows (no "
                "ContactRowDto-style windows exist there) -- contacts-only feature."
            )
            continue

        sc_id = align_id or comms_spec.get("propagation", {}).get(
            "spacecraft_id", "sat"
        )
        for terminal in comms_spec.get("ground_terminals", []):
            station = terminal["station"]
            sid = station["id"]
            windows_et = extract_contact_windows(rows, sid)
            if not windows_et:
                notes.append(
                    f"{comms_path}: no RF-feasible contact windows for {sid!r}"
                )
                continue
            naif_id = station_naif_overrides.get(sid.lower()) or guess_station_naif_id(
                sid
            )
            if naif_id is None:
                notes.append(
                    f"{comms_path}: {sid!r} has {len(windows_et)} contact window(s) but no "
                    "known NAIF ID (pass --station-naif '<id>:<naif_id>') -- skipping its "
                    "scene track and link"
                )
                continue
            ctx.add_body(sid, naif_id=naif_id)
            station_times = np.linspace(t0_s, t1_s, 720)
            states = ctx.native.body_states_batch(
                [sid],
                (epoch_et + station_times).tolist(),
                observer=origin.upper(),
                frame="ECLIPJ2000",
            )
            scene_spacecraft.append(
                spacecraft_entry(
                    sid,
                    "#9a9a9a",
                    station_times,
                    states[sid][:, 0:3],
                )
            )
            links.append(
                {
                    "from": sc_id,
                    "to": sid,
                    "windows_s": [
                        [start - epoch_et, end - epoch_et] for start, end in windows_et
                    ],
                }
            )
            t0_s = min(t0_s, float(station_times[0]))
            t1_s = max(t1_s, float(station_times[-1]))

    # -- 5. frame presets -----------------------------------------------------
    frame_presets = [
        sch.frame_preset("inertial", "Inertial", "origin", sch.rotation_inertial())
    ]
    for tr in tracks:
        frame_presets.append(
            sch.frame_preset(
                f"lvlh-{tr['id']}",
                f"LVLH ({tr['id']})",
                tr["id"],
                sch.rotation_lvlh(tr["id"]),
            )
        )
    frame_presets.append(
        sch.frame_preset(
            f"{origin}-fixed",
            f"{origin.capitalize()}-fixed",
            origin,
            sch.rotation_body_fixed(origin),
        )
    )

    # -- 6. assemble + validate + write --------------------------------------
    scene = {
        "format": "marengo-viz/2",
        "meta": {
            "name": args.name or Path(args.output).stem,
            "frame": "ECLIPJ2000",
            "epoch_et": epoch_et,
            "epoch_utc": ctx.et_to_utc(epoch_et),
            "t0_s": t0_s,
            "t1_s": t1_s,
        },
        "bodies": bodies,
        "spacecraft": scene_spacecraft,
    }
    if links:
        scene["links"] = links
    sch.attach_frame_presets(scene, frame_presets)

    validate_scene_basics(scene, sch)

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(scene, indent=1))
    print(f"wrote scene: {out_path} ({out_path.stat().st_size} bytes)")
    for note in notes:
        print(f"note: {note}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
