"""Typed trigger and burn specifications.

Provides a composable API for building maneuver specifications::

    from leibniz import burn, at_periapsis, at_epoch, on_soi_entry

    sim = leibniz.simulation("earth")
    sim.add_maneuver(burn(trigger=at_periapsis(), dv=[0.1, 0, 0], frame="vnb"))
    sim.add_maneuver(burn(epoch=3600.0, dv=[0, 0.05, 0]))
"""

from __future__ import annotations

from typing import Any, Literal, Sequence


# ---------------------------------------------------------------------------
# Trigger classes
# ---------------------------------------------------------------------------

class Trigger:
    """Base for all event triggers."""

    def _to_spec(self) -> Any:
        """Convert to an ``EventTriggerSpec`` Pydantic model."""
        from .types import EventTriggerSpec
        return EventTriggerSpec(**self._to_dict())

    def _to_dict(self) -> dict[str, Any]:
        raise NotImplementedError


class AtPeriapsis(Trigger):
    def __init__(self, *, occurrence: int = 1) -> None:
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        return {"condition": "periapsis", "occurrence": self.occurrence}


class AtApoapsis(Trigger):
    def __init__(self, *, occurrence: int = 1) -> None:
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        return {"condition": "apoapsis", "occurrence": self.occurrence}


class AtEpoch(Trigger):
    """Desugar to an epoch-based burn (not a true event trigger)."""

    def __init__(self, epoch: float) -> None:
        self.epoch = epoch

    def _to_dict(self) -> dict[str, Any]:
        # AtEpoch is handled specially in Burn._to_spec()
        return {"condition": "periapsis", "occurrence": 1}


class AtTrueAnomaly(Trigger):
    def __init__(self, angle_deg: float, *, occurrence: int = 1) -> None:
        self.angle_deg = angle_deg
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        return {
            "condition": "true_anomaly",
            "threshold": self.angle_deg,
            "occurrence": self.occurrence,
        }


class AtAscendingNode(Trigger):
    def __init__(self, *, occurrence: int = 1) -> None:
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        return {"condition": "ascending_node", "occurrence": self.occurrence}


class AtDescendingNode(Trigger):
    def __init__(self, *, occurrence: int = 1) -> None:
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        return {"condition": "descending_node", "occurrence": self.occurrence}


class OnSoiEntry(Trigger):
    def __init__(self, body: str, *, soi_radius_km: float | None = None, occurrence: int = 1) -> None:
        self.body = body
        self.soi_radius_km = soi_radius_km
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {
            "condition": "soi_entry",
            "body": self.body,
            "occurrence": self.occurrence,
        }
        if self.soi_radius_km is not None:
            d["soi_radius_km"] = self.soi_radius_km
        return d


class OnSoiExit(Trigger):
    def __init__(self, body: str, *, soi_radius_km: float | None = None, occurrence: int = 1) -> None:
        self.body = body
        self.soi_radius_km = soi_radius_km
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {
            "condition": "soi_exit",
            "body": self.body,
            "occurrence": self.occurrence,
        }
        if self.soi_radius_km is not None:
            d["soi_radius_km"] = self.soi_radius_km
        return d


class OnEclipseEntry(Trigger):
    def __init__(self, *, body: str | None = None, occurrence: int = 1) -> None:
        self.body = body
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {"condition": "eclipse_entry", "occurrence": self.occurrence}
        if self.body is not None:
            d["body"] = self.body
        return d


class OnEclipseExit(Trigger):
    def __init__(self, *, body: str | None = None, occurrence: int = 1) -> None:
        self.body = body
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {"condition": "eclipse_exit", "occurrence": self.occurrence}
        if self.body is not None:
            d["body"] = self.body
        return d


class AtClosestApproach(Trigger):
    def __init__(self, body: str, *, occurrence: int = 1) -> None:
        self.body = body
        self.occurrence = occurrence

    def _to_dict(self) -> dict[str, Any]:
        return {
            "condition": "closest_approach",
            "body": self.body,
            "occurrence": self.occurrence,
        }


# ---------------------------------------------------------------------------
# Burn class
# ---------------------------------------------------------------------------

class Burn:
    """A single impulsive burn: epoch- or event-triggered."""

    def __init__(
        self,
        *,
        epoch: float | None = None,
        trigger: Trigger | None = None,
        dv: Sequence[float] = (0, 0, 0),
        frame: Literal["inertial", "lvlh", "vnb"] = "inertial",
    ) -> None:
        self.epoch = epoch
        self.trigger = trigger
        self.dv = list(dv)
        self.frame = frame
        # AtEpoch is syntactic sugar for epoch-based burns
        if isinstance(trigger, AtEpoch):
            self.epoch = trigger.epoch
            self.trigger = None

    def _to_spec(self) -> Any:
        """Convert to an ``ImpulsiveBurnSpec`` Pydantic model."""
        from .types import ImpulsiveBurnSpec, EventTriggerSpec
        kwargs: dict[str, Any] = {
            "delta_v": self.dv,
            "frame": self.frame,
        }
        if self.trigger is not None:
            kwargs["trigger"] = EventTriggerSpec(**self.trigger._to_dict())
        if self.epoch is not None:
            kwargs["epoch"] = self.epoch
        return ImpulsiveBurnSpec(**kwargs)

    def _to_dict(self) -> dict[str, Any]:
        """Convert to a plain dict suitable for the Rust FFI."""
        d: dict[str, Any] = {
            "delta_v": self.dv,
            "frame": self.frame,
        }
        if self.trigger is not None:
            d["trigger"] = self.trigger._to_dict()
        if self.epoch is not None:
            d["epoch"] = self.epoch
        return d


# ---------------------------------------------------------------------------
# Factory functions
# ---------------------------------------------------------------------------

def burn(
    *,
    epoch: float | None = None,
    trigger: Trigger | None = None,
    dv: Sequence[float] = (0, 0, 0),
    frame: Literal["inertial", "lvlh", "vnb"] = "inertial",
) -> Burn:
    """Create an impulsive burn specification."""
    return Burn(epoch=epoch, trigger=trigger, dv=dv, frame=frame)


def at_periapsis(*, occurrence: int = 1) -> AtPeriapsis:
    """Trigger at periapsis crossing."""
    return AtPeriapsis(occurrence=occurrence)


def at_apoapsis(*, occurrence: int = 1) -> AtApoapsis:
    """Trigger at apoapsis crossing."""
    return AtApoapsis(occurrence=occurrence)


def at_epoch(epoch: float) -> AtEpoch:
    """Trigger at a specific epoch (seconds from t0)."""
    return AtEpoch(epoch)


def at_true_anomaly(angle_deg: float, *, occurrence: int = 1) -> AtTrueAnomaly:
    """Trigger at a specific true anomaly."""
    return AtTrueAnomaly(angle_deg, occurrence=occurrence)


def at_ascending_node(*, occurrence: int = 1) -> AtAscendingNode:
    """Trigger at ascending node crossing."""
    return AtAscendingNode(occurrence=occurrence)


def at_descending_node(*, occurrence: int = 1) -> AtDescendingNode:
    """Trigger at descending node crossing."""
    return AtDescendingNode(occurrence=occurrence)


def on_soi_entry(body: str, *, soi_radius_km: float | None = None, occurrence: int = 1) -> OnSoiEntry:
    """Trigger on sphere-of-influence entry."""
    return OnSoiEntry(body, soi_radius_km=soi_radius_km, occurrence=occurrence)


def on_soi_exit(body: str, *, soi_radius_km: float | None = None, occurrence: int = 1) -> OnSoiExit:
    """Trigger on sphere-of-influence exit."""
    return OnSoiExit(body, soi_radius_km=soi_radius_km, occurrence=occurrence)


def on_eclipse_entry(*, body: str | None = None, occurrence: int = 1) -> OnEclipseEntry:
    """Trigger on eclipse entry."""
    return OnEclipseEntry(body=body, occurrence=occurrence)


def on_eclipse_exit(*, body: str | None = None, occurrence: int = 1) -> OnEclipseExit:
    """Trigger on eclipse exit."""
    return OnEclipseExit(body=body, occurrence=occurrence)


def at_closest_approach(body: str, *, occurrence: int = 1) -> AtClosestApproach:
    """Trigger at closest approach to a body."""
    return AtClosestApproach(body, occurrence=occurrence)
