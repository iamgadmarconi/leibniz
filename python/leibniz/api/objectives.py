from __future__ import annotations

from collections.abc import Iterable

import leibniz._native as _native


class ManeuverObjective:
    """Public objective wrapper around the native planning DTO."""

    def __init__(self) -> None:
        raise TypeError("Use ManeuverObjective helper constructors")

    @classmethod
    def _from_native(cls, native_objective: object) -> ManeuverObjective:
        if not isinstance(native_objective, _native.PyManeuverObjective):
            raise TypeError("native_objective must be a PyManeuverObjective")
        instance = cls.__new__(cls)
        instance._native_objective = native_objective
        return instance

    @property
    def native(self) -> _native.PyManeuverObjective:
        return self._native_objective

    @classmethod
    def circularize(cls, *, at: str | None = None) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.circularize(at))

    @classmethod
    def set_apoapsis(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.set_apoapsis(target_km, is_altitude)
        )

    @classmethod
    def set_periapsis(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.set_periapsis(target_km, is_altitude)
        )

    @classmethod
    def sequence(
        cls,
        objectives: Iterable[ManeuverObjective],
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.sequence(
                [_unwrap_objective(objective) for objective in objectives]
            )
        )

    def __repr__(self) -> str:
        return repr(self._native_objective)


class ObjectiveConstraints:
    """Public constraints wrapper around the native planning DTO."""

    def __init__(self) -> None:
        raise TypeError("Use constraints() to construct ObjectiveConstraints")

    @classmethod
    def _from_native(cls, native_constraints: object) -> ObjectiveConstraints:
        if not isinstance(native_constraints, _native.PyObjectiveConstraints):
            raise TypeError("native_constraints must be a PyObjectiveConstraints")
        instance = cls.__new__(cls)
        instance._native_constraints = native_constraints
        return instance

    @property
    def native(self) -> _native.PyObjectiveConstraints:
        return self._native_constraints

    def __repr__(self) -> str:
        return repr(self._native_constraints)


def _unwrap_objective(
    objective: ManeuverObjective,
) -> _native.PyManeuverObjective:
    if isinstance(objective, ManeuverObjective):
        return objective.native
    raise TypeError("objective must be a ManeuverObjective")


def _unwrap_constraints(
    value: ObjectiveConstraints | None,
) -> _native.PyObjectiveConstraints | None:
    if value is None:
        return None
    if isinstance(value, ObjectiveConstraints):
        return value.native
    raise TypeError("constraints must be an ObjectiveConstraints or None")


def circularize(*, at: str | None = None) -> ManeuverObjective:
    return ManeuverObjective.circularize(at=at)


def set_apoapsis(
    target_km: float,
    *,
    is_altitude: bool = False,
) -> ManeuverObjective:
    return ManeuverObjective.set_apoapsis(target_km, is_altitude=is_altitude)


def set_periapsis(
    target_km: float,
    *,
    is_altitude: bool = False,
) -> ManeuverObjective:
    return ManeuverObjective.set_periapsis(target_km, is_altitude=is_altitude)


def constraints(
    *,
    max_burns: int | None = None,
    max_total_dv_km_s: float | None = None,
    primer_refine: bool = False,
) -> ObjectiveConstraints:
    return ObjectiveConstraints._from_native(
        _native.PyObjectiveConstraints(
            max_burns=max_burns,
            max_total_dv_km_s=max_total_dv_km_s,
            primer_refine=primer_refine,
        )
    )


__all__ = [
    "ManeuverObjective",
    "ObjectiveConstraints",
    "circularize",
    "constraints",
    "set_apoapsis",
    "set_periapsis",
]
