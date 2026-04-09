from __future__ import annotations

import leibniz._native as _native


def circularize(*, at: str | None = None) -> _native.PyManeuverObjective:
    return _native.PyManeuverObjective.circularize(at)


def set_apoapsis(target_km: float, *, is_altitude: bool = False) -> _native.PyManeuverObjective:
    return _native.PyManeuverObjective.set_apoapsis(target_km, is_altitude)


def set_periapsis(target_km: float, *, is_altitude: bool = False) -> _native.PyManeuverObjective:
    return _native.PyManeuverObjective.set_periapsis(target_km, is_altitude)


def constraints(
    *,
    max_burns: int | None = None,
    max_total_dv_km_s: float | None = None,
    primer_refine: bool = False,
) -> _native.PyObjectiveConstraints:
    return _native.PyObjectiveConstraints(
        max_burns=max_burns,
        max_total_dv_km_s=max_total_dv_km_s,
        primer_refine=primer_refine,
    )
