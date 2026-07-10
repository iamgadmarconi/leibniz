from __future__ import annotations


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
        fov_type: str = "circular",
        half_angle_deg: float = 30.0,
        cross_track_deg: float | None = None,
        along_track_deg: float | None = None,
        pointing: str = "nadir",
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        illumination: str = "any",
        max_range_km: float | None = None,
        min_solar_exclusion_deg: float | None = None,
        mass_kg: float = 0.0,
    ) -> None:
        self._name = name
        self._fov_type = fov_type
        self._half_angle_deg = half_angle_deg
        self._cross_track_deg = cross_track_deg
        self._along_track_deg = along_track_deg
        self._pointing = pointing
        self._roll_deg = roll_deg
        self._pitch_deg = pitch_deg
        self._illumination = illumination
        self._max_range_km = max_range_km
        self._min_solar_exclusion_deg = min_solar_exclusion_deg
        self._mass_kg = mass_kg

    @staticmethod
    def circular(
        name: str,
        half_angle_deg: float,
        **kwargs,
    ) -> Instrument:
        return Instrument(
            name,
            fov_type="circular",
            half_angle_deg=half_angle_deg,
            **kwargs,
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
        return self._name

    def to_native(self):
        from leibniz._native import Sensor as NativeSensor

        return NativeSensor(
            id=self._name,
            fov_type=self._fov_type,
            half_angle_deg=self._half_angle_deg,
            cross_track_deg=self._cross_track_deg,
            along_track_deg=self._along_track_deg,
            pointing=self._pointing,
            roll_deg=self._roll_deg,
            pitch_deg=self._pitch_deg,
            illumination=self._illumination,
            max_range_km=self._max_range_km,
            min_solar_exclusion_deg=self._min_solar_exclusion_deg,
        )

    def __repr__(self) -> str:
        if self._fov_type == "circular":
            return f"Instrument({self._name!r}, circular, {self._half_angle_deg}\u00b0)"
        return (
            f"Instrument({self._name!r}, rectangular, "
            f"ct={self._cross_track_deg}\u00b0 at={self._along_track_deg}\u00b0)"
        )
