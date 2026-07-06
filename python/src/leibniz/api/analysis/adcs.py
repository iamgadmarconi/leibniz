"""Payload pointing/agility/budget/achieved-access assessment (M11, owned
by the assess-python-surface package).

Thin wrapper over the native ``assess_payload`` entry point: builds the
single FROZEN ``assess-payload`` JSON schema owned by
``native/config/src/dto/assess.rs`` (the sole source of truth — never a
parallel typed tree) and wraps the JSON response envelope shaped by
``native/config/src/output/assess.rs``.

Conventions (FROZEN program-wide): quaternions are scalar-first Hamilton
``[qw, qx, qy, qz]`` body-to-inertial; translational units km, km/s;
rotational units SI (rad, rad/s, N*m, N*m*s). The access epoch axis IS
simulation time in seconds (the frozen op convention: ``epoch0_et = 0``).
"""

from __future__ import annotations

import copy
import json
from dataclasses import dataclass
from typing import Mapping, Sequence

import numpy as np

import leibniz._native as _native


def _vec3(values: Sequence[float]) -> list[float]:
    out = [float(v) for v in values]
    if len(out) != 3:
        raise ValueError(f"expected a 3-vector, got length {len(out)}")
    return out


# ── FOV / pointing / target dataclasses (optional dict stand-ins) ────────────


@dataclass(frozen=True)
class CircularFov:
    """Circular (conical) field of view: half-cone angle, rad."""

    half_angle_rad: float

    def to_dict(self) -> dict:
        return {"type": "circular", "half_angle_rad": float(self.half_angle_rad)}


@dataclass(frozen=True)
class RectangularFov:
    """Rectangular field of view: cross/along-track half-angles, rad."""

    cross_track_rad: float
    along_track_rad: float

    def to_dict(self) -> dict:
        return {
            "type": "rectangular",
            "cross_track_rad": float(self.cross_track_rad),
            "along_track_rad": float(self.along_track_rad),
        }


@dataclass(frozen=True)
class PointingRequirement:
    """Declared pointing requirement: accuracy (rad) plus an optional
    stability dict with ``window_s`` and optional ``max_rate_rms_rad_s`` /
    ``max_drift_rad``."""

    accuracy_rad: float
    stability: dict | None = None

    def to_dict(self) -> dict:
        out: dict = {"accuracy_rad": float(self.accuracy_rad)}
        if self.stability is not None:
            out["stability"] = {
                key: float(value) for key, value in dict(self.stability).items()
            }
        return out


@dataclass(frozen=True)
class KeplerTarget:
    """Analytic two-body access target (mu km^3/s^2; r km; v km/s; J2000)."""

    mu_km3_s2: float
    r0_km: Sequence[float]
    v0_km_s: Sequence[float]

    def to_dict(self) -> dict:
        return {
            "type": "kepler",
            "mu_km3_s2": float(self.mu_km3_s2),
            "r0_km": _vec3(self.r0_km),
            "v0_km_s": _vec3(self.v0_km_s),
        }


@dataclass(frozen=True)
class FixedTarget:
    """Fixed inertial access target state ``[x, y, z, vx, vy, vz]``
    (km, km/s; J2000)."""

    state: Sequence[float]

    def to_dict(self) -> dict:
        state = [float(v) for v in self.state]
        if len(state) != 6:
            raise ValueError(f"FixedTarget state must have 6 elements, got {len(state)}")
        return {"type": "fixed", "state": state}


def _block(value, kind: str) -> dict:
    """Lower a dataclass (``to_dict``) or raw dict into a plain dict."""
    if hasattr(value, "to_dict"):
        return value.to_dict()
    if isinstance(value, dict):
        return copy.deepcopy(value)
    raise TypeError(f"{kind} must be a dict or a dataclass with to_dict(), got {type(value).__name__}")


# ── Payload ──────────────────────────────────────────────────────────────────


class Payload:
    """Payload under assessment: name, body-frame boresight, FOV geometry,
    and the declared pointing requirement.

    Mirrors the ``payload`` block of the frozen ``assess-payload`` schema
    (``native/config/src/dto/assess.rs``); :meth:`to_dict` omits every
    ``None`` field.
    """

    def __init__(
        self,
        name: str,
        boresight_b: Sequence[float] | None = None,
        reference_b: Sequence[float] | None = None,
        fov: CircularFov | RectangularFov | dict | None = None,
        pointing: PointingRequirement | dict | None = None,
    ) -> None:
        self.name = str(name)
        self.boresight_b = None if boresight_b is None else _vec3(boresight_b)
        self.reference_b = None if reference_b is None else _vec3(reference_b)
        self.fov = fov
        self.pointing = pointing

    def to_dict(self) -> dict:
        out: dict = {"name": self.name}
        if self.boresight_b is not None:
            out["boresight_b"] = list(self.boresight_b)
        if self.reference_b is not None:
            out["reference_b"] = list(self.reference_b)
        if self.fov is not None:
            out["fov"] = _block(self.fov, "fov")
        if self.pointing is not None:
            out["pointing"] = _block(self.pointing, "pointing")
        return out


# ── Assessment builder ───────────────────────────────────────────────────────


class PayloadAssessment:
    """Builder for the ``assess-payload`` analysis operation.

    The public Python surface takes an ADCS component input via
    :meth:`adcs_component` and evaluates payload pointing/agility/budget/
    achieved-access metrics via :meth:`assess`. Simulation execution remains
    owned by ``Simulation.run()`` / ``run_simulation()``; the frozen native
    transport still names this component block ``simulate`` for compatibility.

    Fluent builder mirroring :class:`leibniz.api.adcs.AdcsComponentSpec`:
    every setter fills one block of the frozen schema
    (``native/config/src/dto/assess.rs``) and returns ``self``.

    Usage::

        report = (
            PayloadAssessment()
            .adcs_component(component)           # AdcsComponentSpec or spec dict
            .payload(Payload("camera", boresight_b=[1, 0, 0],
                             fov=CircularFov(0.35),
                             pointing=PointingRequirement(0.02)))
            .pointing()                          # commanded-attitude reference
            .budgets()
            .access(KeplerTarget(398600.4418, [6800, 0, 0],
                                 [0, 7.66, 0]), sample_step_s=10.0)
            .assess()
        )
    """

    def __init__(self) -> None:
        self._adcs_component: dict | None = None
        self._payload: dict | None = None
        self._metrics: dict = {}

    # ── Builder setters ───────────────────────────────────────────────────

    def adcs_component(self, component) -> PayloadAssessment:
        """Set the ADCS component input for payload assessment.

        ``component`` may be a :class:`~leibniz.api.adcs.AdcsComponentSpec`
        instance (its :meth:`to_spec_dict` result is stored) or the raw ADCS
        component spec dict used by the unified simulation component path.
        """
        if hasattr(component, "to_spec_dict"):
            self._adcs_component = component.to_spec_dict()
        elif isinstance(component, dict):
            self._adcs_component = copy.deepcopy(component)
        else:
            raise TypeError(
                "adcs_component() takes an AdcsComponentSpec or a raw ADCS "
                f"component spec dict, got {type(component).__name__}"
            )
        return self

    def payload(self, payload: Payload | dict) -> PayloadAssessment:
        """Set the payload under assessment (a :class:`Payload` or a raw
        frozen-schema payload dict)."""
        self._payload = _block(payload, "payload")
        return self

    def pointing(self, reference="commanded") -> PayloadAssessment:
        """Select the pointing metric. ``reference`` is either the string
        ``"commanded"`` (error against the commanded attitude) or an
        inertial-direction 3-vector the boresight should track."""
        if isinstance(reference, str):
            if reference != "commanded":
                raise ValueError(
                    "pointing reference must be 'commanded' or an "
                    f"inertial-direction 3-vector, got {reference!r}"
                )
            ref: dict = {"type": "commanded"}
        else:
            ref = {"type": "inertial_direction", "direction": _vec3(reference)}
        self._metrics["pointing"] = {"reference": ref}
        return self

    def agility(
        self, settle_tolerance_rad: float, settle_hold_s: float
    ) -> PayloadAssessment:
        """Select the slew agility metric (settle tolerance rad, hold s)."""
        self._metrics["agility"] = {
            "settle_tolerance_rad": float(settle_tolerance_rad),
            "settle_hold_s": float(settle_hold_s),
        }
        return self

    def budgets(self, power: dict | None = None) -> PayloadAssessment:
        """Select the wheel budget metric. Per-wheel limits derive from the
        hardware declared in the ADCS component input (single source of
        truth). ``power`` is an optional ``{"efficiency", "idle_w"}``
        dict enabling the power model."""
        block: dict = {}
        if power is not None:
            power = dict(power)
            block["power"] = {
                "efficiency": float(power["efficiency"]),
                "idle_w": float(power["idle_w"]),
            }
        self._metrics["budgets"] = block
        return self

    def access(
        self,
        target: KeplerTarget | FixedTarget | dict,
        sample_step_s: float,
        time_span_s: Sequence[float] | None = None,
        brent_tol_s: float | None = None,
    ) -> PayloadAssessment:
        """Select the achieved-access metric against ``target`` (a
        :class:`KeplerTarget`/:class:`FixedTarget` or a raw
        ``{"type": "kepler", ...}`` / ``{"type": "fixed", "state": ...}``
        dict). ``time_span_s`` is an optional ``[start_s, end_s]`` span in
        relative seconds on the component time axis (default: the full
        component span)."""
        block: dict = {
            "target": _block(target, "access target"),
            "sample_step_s": float(sample_step_s),
        }
        if time_span_s is not None:
            span = [float(t) for t in time_span_s]
            if len(span) != 2:
                raise ValueError(
                    f"time_span_s must be [start_s, end_s], got length {len(span)}"
                )
            block["time_span_s"] = span
        if brent_tol_s is not None:
            block["brent_tol_s"] = float(brent_tol_s)
        self._metrics["access"] = block
        return self

    # ── Spec assembly and execution ───────────────────────────────────────

    def to_spec_dict(self) -> dict:
        """Assemble the frozen ``assess-payload`` spec dict
        ``{simulate, payload, metrics}`` (the envelope's ``spec`` member;
        validates through ``leibniz validate``).

        The Python API calls the input an ADCS component, but the serialized
        key remains ``simulate`` because that is the frozen native/CLI schema.
        """
        missing = [
            name
            for name, value in (
                ("adcs_component", self._adcs_component),
                ("payload", self._payload),
            )
            if value is None
        ]
        if missing:
            raise ValueError(
                "PayloadAssessment is missing required blocks: " + ", ".join(missing)
            )
        return copy.deepcopy(
            {
                "simulate": self._adcs_component,
                "payload": self._payload,
                "metrics": self._metrics,
            }
        )

    def assess(self) -> PayloadAssessmentReport:
        """Evaluate the assessment via ``leibniz._native.assess_payload``
        (pure Rust, GIL released) and wrap the JSON response envelope."""
        result = _native.assess_payload(json.dumps(self.to_spec_dict()))
        return PayloadAssessmentReport(json.loads(result))


# ── Report ───────────────────────────────────────────────────────────────────


class PayloadAssessmentReport:
    """Dict-backed wrapper over the ``assess-payload`` response envelope
    (shaped by ``native/config/src/output/assess.rs``); skipped metrics are
    ``None``. Window arrays are numpy ``(n, 3)`` with columns
    ``start_s, end_s, duration_s`` on the simulation-seconds axis."""

    def __init__(self, data: dict) -> None:
        self._data = dict(data)

    @property
    def raw(self) -> dict:
        """The raw response dict (not a copy)."""
        return self._data

    def to_dict(self) -> dict:
        """Plain-dict passthrough of the response envelope."""
        return self._data

    # ── Typed conveniences ────────────────────────────────────────────────

    @property
    def payload_name(self) -> str:
        return self._data.get("payload")

    @property
    def pointing(self) -> dict | None:
        return self._data.get("pointing")

    @property
    def agility(self) -> dict | None:
        return self._data.get("agility")

    @property
    def budgets(self) -> dict | None:
        return self._data.get("budgets")

    @property
    def access(self) -> dict | None:
        return self._data.get("access")

    @property
    def requirements(self) -> dict | None:
        return self._data.get("requirements")

    @property
    def efficiency(self) -> float | None:
        """Achieved / geometric access-duration ratio (``None`` without the
        access metric or when the geometric tier is empty)."""
        access = self.access
        return None if access is None else access.get("efficiency")

    @property
    def lost_duration_s(self) -> float | None:
        """Total access duration lost to pointing, seconds (``None``
        without the access metric)."""
        access = self.access
        return None if access is None else access.get("lost_duration_s")

    @property
    def all_pass(self) -> bool | None:
        """Whether every declared requirement passed (``None`` when no
        requirement was declared)."""
        requirements = self.requirements
        return None if requirements is None else requirements.get("all_pass")

    def _windows(self, tier: str) -> np.ndarray | None:
        access = self.access
        if access is None:
            return None
        windows = access.get(tier)
        if windows is None:
            return None
        return np.array(
            [[w["start_s"], w["end_s"], w["duration_s"]] for w in windows],
            dtype=np.float64,
        ).reshape(-1, 3)

    @property
    def geometric_windows(self) -> np.ndarray | None:
        """Ideal-pointing access windows, ``(n, 3)``: start_s, end_s,
        duration_s (``None`` without the access metric)."""
        return self._windows("geometric")

    @property
    def achieved_windows(self) -> np.ndarray | None:
        """Flown-attitude access windows, ``(n, 3)`` (``None`` without the
        access metric)."""
        return self._windows("achieved")

    @property
    def within_budget_windows(self) -> np.ndarray | None:
        """Budget-shrunk-FOV access windows, ``(n, 3)`` (``None`` without
        the access metric or a declared pointing requirement)."""
        return self._windows("within_budget")


# ── Sweep comparison helper ──────────────────────────────────────────────────


def compare_reports(reports) -> list[dict]:
    """Compare labeled payload assessment reports (e.g. controller-tuning
    sweep points) metric by metric.

    Args:
        reports: A mapping of label to :class:`PayloadAssessmentReport`
            (or raw response dict), or an iterable of ``(label, report)``
            pairs.

    Returns:
        Plain dict rows ``{label, pointing_rms_rad, pointing_max_rad,
        accuracy_pass, all_pass, efficiency, lost_duration_s,
        geometric_count, achieved_count}``, sorted by label. Missing
        metrics stay ``None``. Pure function, no I/O.
    """
    items = reports.items() if isinstance(reports, Mapping) else reports
    rows: list[dict] = []
    for label, report in items:
        data = report.raw if isinstance(report, PayloadAssessmentReport) else dict(report)
        pointing = data.get("pointing")
        access = data.get("access")
        requirements = data.get("requirements")
        rows.append(
            {
                "label": label,
                "pointing_rms_rad": None if pointing is None else pointing.get("rms_rad"),
                "pointing_max_rad": None if pointing is None else pointing.get("max_rad"),
                "accuracy_pass": None if pointing is None else pointing.get("accuracy_pass"),
                "all_pass": None if requirements is None else requirements.get("all_pass"),
                "efficiency": None if access is None else access.get("efficiency"),
                "lost_duration_s": None if access is None else access.get("lost_duration_s"),
                "geometric_count": None if access is None else len(access.get("geometric") or []),
                "achieved_count": None if access is None else len(access.get("achieved") or []),
            }
        )
    rows.sort(key=lambda row: str(row["label"]))
    return rows
