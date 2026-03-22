from __future__ import annotations

from typing import Optional

from ...types.models.instrument import (
    FovType,
    IlluminationType,
    InstrumentModel,
    PointingType,
)


class Instrument:
    """A sensor/instrument that can be composed with any spacecraft.

    Usage::

        cam = Instrument.circular("camera", half_angle_deg=30)
        sar = Instrument.rectangular("sar", cross_track_deg=10, along_track_deg=20)

        sc = Spacecraft("sat").add_instrument(cam).add_instrument(sar)
    """

    def __init__(
        self,
        name: str = "instrument",
        *,
        fov_type: str | FovType = FovType.CIRCULAR,
        half_angle_deg: float = 30.0,
        cross_track_deg: float | None = None,
        along_track_deg: float | None = None,
        pointing: str | PointingType = PointingType.NADIR,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        illumination: str | IlluminationType = IlluminationType.ANY,
        max_range_km: float | None = None,
        min_solar_exclusion_deg: float | None = None,
        mass_kg: float = 0.0,
    ) -> None:
        self._model = InstrumentModel(
            name=name,
            fov_type=FovType(fov_type),
            half_angle_deg=half_angle_deg,
            cross_track_deg=cross_track_deg,
            along_track_deg=along_track_deg,
            pointing=PointingType(pointing),
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            illumination=IlluminationType(illumination),
            max_range_km=max_range_km,
            min_solar_exclusion_deg=min_solar_exclusion_deg,
            mass_kg=mass_kg,
        )

    @staticmethod
    def circular(
        name: str,
        half_angle_deg: float,
        **kwargs,
    ) -> Instrument:
        return Instrument(
            name, fov_type="circular", half_angle_deg=half_angle_deg, **kwargs,
        )

    @staticmethod
    def rectangular(
        name: str,
        cross_track_deg: float,
        along_track_deg: float,
        **kwargs,
    ) -> Instrument:
        return Instrument(
            name,
            fov_type="rectangular",
            cross_track_deg=cross_track_deg,
            along_track_deg=along_track_deg,
            **kwargs,
        )

    @property
    def name(self) -> str:
        return self._model.name

    @property
    def model(self) -> InstrumentModel:
        return self._model

    def to_native(self):
        from leibniz._native import Sensor as NativeSensor

        m = self._model
        return NativeSensor(
            id=m.name,
            fov_type=m.fov_type.value,
            half_angle_deg=m.half_angle_deg,
            cross_track_deg=m.cross_track_deg,
            along_track_deg=m.along_track_deg,
            pointing=m.pointing.value,
            roll_deg=m.roll_deg,
            pitch_deg=m.pitch_deg,
            illumination=m.illumination.value,
            max_range_km=m.max_range_km,
            min_solar_exclusion_deg=m.min_solar_exclusion_deg,
        )

    def __repr__(self) -> str:
        m = self._model
        if m.fov_type == FovType.CIRCULAR:
            return f"Instrument({m.name!r}, circular, {m.half_angle_deg}\u00b0)"
        return (
            f"Instrument({m.name!r}, rectangular, "
            f"ct={m.cross_track_deg}\u00b0 at={m.along_track_deg}\u00b0)"
        )
