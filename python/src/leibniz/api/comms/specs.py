"""Comms spec builders for the python user surface (C10).

Each class here is a small, declarative dataclass that lowers to the
corresponding ``leibniz._native`` comms DTO via ``to_native()`` (the
``api/mission`` ``GroundStation``/``Instrument`` idiom). Semantic validation
is delegated to the native constructors; retained-input guards use constants
exported by ``native_core`` and reject before nested lowering. ``ValueError``
messages from core surface unchanged.

FROZEN conventions: degrees at the python boundary (radians in core);
frequencies Hz, power W, temperatures K, rates bit/s, dB link math;
``margin_db = achieved - required``; uplink = ground to space, downlink
= space to ground; time is TDB ``et`` seconds past J2000; antenna frame
``{position_b (m), boresight_b, reference_b}`` body-frame vectors;
quaternions scalar-first Hamilton ``[qw, qx, qy, qz]`` body-to-inertial.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

import leibniz._native as _native

from ..mission.ground_stations import GROUND_STATION_CATALOG, GroundStation

__all__ = [
    "Acm",
    "Antenna",
    "AttitudeTelemetry",
    "CommsSubsystem",
    "GainPattern",
    "GroundTerminal",
    "LinkSelection",
    "Modem",
    "Receiver",
    "RfPropagation",
    "ScheduleSpacecraft",
    "TrackingLimits",
    "Transmitter",
    "Transponder",
    "terminal_from_catalog",
]


# ---------------------------------------------------------------------------
# Lowering helpers (loud SHAPE checks: finiteness and integrality — the
# python charter; semantic rules stay in the transport/core chain)
# ---------------------------------------------------------------------------


def _finite(value, field: str) -> float:
    """Lower one scalar to ``float``, rejecting NaN/inf loudly.

    Non-finite floats would otherwise serialize as the non-standard JSON
    tokens ``NaN``/``Infinity`` and die deep in the transport parser
    with a useless ``/spec`` parse error — reject here, naming the
    offending field.
    """
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{field} must be finite, got {number}")
    return number


def _validate_count(field: str, count: int, maximum: int) -> None:
    """Apply a core-owned retained-input limit before child lowering."""
    if count > maximum:
        raise ValueError(f"{field} {count} exceeds the supported limit of {maximum}")


def _bounded_tuple(values, *, field: str, maximum: int, convert):
    """Collect at most ``maximum`` values, rejecting before an unbounded copy."""
    try:
        _validate_count(field, len(values), maximum)
    except TypeError:
        pass
    retained = []
    for index, value in enumerate(values):
        if index == maximum:
            raise ValueError(
                f"{field} {index + 1} exceeds the supported limit of {maximum}"
            )
        retained.append(convert(value))
    return tuple(retained)


def _gain_point(value) -> tuple[float, float]:
    off_boresight_deg, gain_dbi = value
    return float(off_boresight_deg), float(gain_dbi)


def _prepare_rf_chain(antennas, transmitters, receivers, transponders=()):
    """Bound RF sequences and validate nested knots before any ``to_native``."""
    fields = (
        "RF antenna count",
        "RF transmitter count",
        "RF receiver count",
        "RF transponder count",
    )
    raw = (antennas, transmitters, receivers, transponders)
    known_counts = []
    for field, values in zip(fields, raw, strict=True):
        try:
            count = len(values)
        except TypeError:
            known_counts.append(None)
            continue
        _validate_count(field, count, _native.MAX_RF_COMPONENTS_PER_KIND)
        known_counts.append(count)
    if all(count is not None for count in known_counts):
        _validate_count(
            "RF total component count",
            sum(count for count in known_counts if count is not None),
            _native.MAX_RF_COMPONENTS_TOTAL,
        )

    prepared = tuple(
        _bounded_tuple(
            values,
            field=field,
            maximum=_native.MAX_RF_COMPONENTS_PER_KIND,
            convert=lambda value: value,
        )
        for field, values in zip(fields, raw, strict=True)
    )
    counts = tuple(len(values) for values in prepared)
    _validate_count(
        "RF total component count",
        sum(counts),
        _native.MAX_RF_COMPONENTS_TOTAL,
    )

    total_gain_points = 0
    for antenna in prepared[0]:
        pattern = antenna.pattern
        point_count = len(pattern.points_deg_dbi) if pattern.kind == "tabulated" else 0
        _validate_count(
            "tabulated gain pattern point count",
            point_count,
            _native.MAX_GAIN_PATTERN_POINTS,
        )
        total_gain_points += point_count
    _validate_count(
        "RF chain tabulated gain point count",
        total_gain_points,
        _native.MAX_RF_CHAIN_GAIN_POINTS,
    )
    return prepared


def _bounded_attitude_times(values):
    """Bound and shape-check the time channel before NumPy may copy it."""
    if isinstance(values, np.ndarray):
        if values.ndim != 1:
            raise ValueError(f"times_s must be 1-D, got shape {values.shape}")
        _validate_count(
            "attitude times_s sample count",
            values.shape[0],
            _native.MAX_ATTITUDE_SOURCE_SAMPLES,
        )
        return values, values.shape[0]
    values = _bounded_tuple(
        values,
        field="attitude times_s sample count",
        maximum=_native.MAX_ATTITUDE_SOURCE_SAMPLES,
        convert=float,
    )
    return values, len(values)


def _quaternion_row(row) -> tuple[float, float, float, float]:
    values = _bounded_tuple(
        row,
        field="attitude q_bi row width",
        maximum=4,
        convert=float,
    )
    if len(values) != 4:
        raise ValueError(f"q_bi rows must contain 4 values, got {len(values)}")
    return values


def _bounded_attitude_quaternions(values):
    """Bound both quaternion rows and width before NumPy may copy them."""
    if isinstance(values, np.ndarray):
        if values.ndim != 2 or values.shape[1] != 4:
            raise ValueError(f"q_bi must have shape (n, 4), got {values.shape}")
        _validate_count(
            "attitude q_bi sample count",
            values.shape[0],
            _native.MAX_ATTITUDE_SOURCE_SAMPLES,
        )
        return values, values.shape[0]
    values = _bounded_tuple(
        values,
        field="attitude q_bi sample count",
        maximum=_native.MAX_ATTITUDE_SOURCE_SAMPLES,
        convert=_quaternion_row,
    )
    return values, len(values)


# ---------------------------------------------------------------------------
# RF chain specs
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class GainPattern:
    """Antenna gain pattern (isotropic / gaussian / parabolic / tabulated).

    Build via the classmethods only; angles are DEGREES at this boundary
    (core stores radians). Lowers to ``leibniz._native.GainPattern``.

    Attributes:
        kind: One of ``"isotropic"``, ``"gaussian"``, ``"parabolic"``,
            ``"tabulated"``.
        peak_gain_dbi: Gaussian peak gain, dBi.
        half_power_beamwidth_deg: Gaussian half-power beamwidth, degrees.
        diameter_m: Parabolic reflector diameter, meters.
        aperture_efficiency: Parabolic aperture efficiency in (0, 1].
        points_deg_dbi: Tabulated ``(off_boresight_deg, gain_dbi)`` points
            (must start at 0 deg, be strictly increasing, and cover to at
            least 180 deg — core validation).
    """

    kind: str
    peak_gain_dbi: float | None = None
    half_power_beamwidth_deg: float | None = None
    diameter_m: float | None = None
    aperture_efficiency: float | None = None
    points_deg_dbi: tuple[tuple[float, float], ...] = ()

    @classmethod
    def isotropic(cls) -> GainPattern:
        """Unit gain (0 dBi) in all directions."""
        return cls(kind="isotropic")

    @classmethod
    def gaussian(
        cls, peak_gain_dbi: float, half_power_beamwidth_deg: float
    ) -> GainPattern:
        """Gaussian main lobe: -3 dB at half the half-power beamwidth."""
        return cls(
            kind="gaussian",
            peak_gain_dbi=peak_gain_dbi,
            half_power_beamwidth_deg=half_power_beamwidth_deg,
        )

    @classmethod
    def parabolic(cls, diameter_m: float, aperture_efficiency: float) -> GainPattern:
        """Parabolic reflector from diameter and aperture efficiency."""
        return cls(
            kind="parabolic",
            diameter_m=diameter_m,
            aperture_efficiency=aperture_efficiency,
        )

    @classmethod
    def tabulated(cls, points_deg_dbi) -> GainPattern:
        """Tabulated ``(off_boresight_deg, gain_dbi)`` sample points."""
        return cls(
            kind="tabulated",
            points_deg_dbi=_bounded_tuple(
                points_deg_dbi,
                field="tabulated gain pattern point count",
                maximum=_native.MAX_GAIN_PATTERN_POINTS,
                convert=_gain_point,
            ),
        )

    def to_native(self):
        """Lower to the ``leibniz._native.GainPattern`` DTO."""
        if self.kind == "isotropic":
            return _native.GainPattern.isotropic()
        if self.kind == "gaussian":
            return _native.GainPattern.gaussian(
                self.peak_gain_dbi, self.half_power_beamwidth_deg
            )
        if self.kind == "parabolic":
            return _native.GainPattern.parabolic(
                self.diameter_m, self.aperture_efficiency
            )
        if self.kind == "tabulated":
            points = _bounded_tuple(
                self.points_deg_dbi,
                field="tabulated gain pattern point count",
                maximum=_native.MAX_GAIN_PATTERN_POINTS,
                convert=_gain_point,
            )
            return _native.GainPattern.tabulated(list(points))
        raise ValueError(
            f"unknown gain pattern kind '{self.kind}'; expected 'isotropic', "
            "'gaussian', 'parabolic', or 'tabulated'"
        )


@dataclass(kw_only=True)
class Antenna:
    """Body-mounted antenna (FROZEN antenna frame).

    ``boresight_b`` and ``reference_b`` are orthogonal body-frame unit
    vectors; ``position_b`` is the phase-center offset in meters.

    Attributes:
        name: Unique antenna name (RF-chain cross-reference key).
        boresight_b: Pattern axis, body-frame unit vector.
        reference_b: Polarization-plane anchor, body-frame unit vector
            orthogonal to the boresight.
        pattern: The antenna :class:`GainPattern`.
        polarization: ``"rhcp"``, ``"lhcp"``, or ``"linear"``.
        position_b: Phase-center position in the body frame, meters.
    """

    name: str
    boresight_b: tuple[float, float, float]
    reference_b: tuple[float, float, float]
    pattern: GainPattern
    polarization: str = "rhcp"
    position_b: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def to_native(self):
        """Lower to the ``leibniz._native.Antenna`` DTO."""
        return _native.Antenna(
            self.name,
            list(self.boresight_b),
            list(self.reference_b),
            self.pattern.to_native(),
            self.polarization,
            list(self.position_b),
        )


@dataclass(kw_only=True)
class Transmitter:
    """RF transmitter chain feeding a named antenna.

    Attributes:
        name: Unique transmitter name (link-selection key).
        frequency_hz: Carrier frequency, Hz.
        rf_power_w: RF output power, W.
        antenna: Name of the antenna this transmitter feeds.
        line_loss_db: Transmit line loss, dB (non-negative).
    """

    name: str
    frequency_hz: float
    rf_power_w: float
    antenna: str
    line_loss_db: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.Transmitter`` DTO."""
        return _native.Transmitter(
            self.name,
            self.frequency_hz,
            self.rf_power_w,
            self.antenna,
            self.line_loss_db,
        )


@dataclass(kw_only=True)
class Receiver:
    """RF receiver chain fed by a named antenna.

    Exactly one of ``system_noise_temperature_k`` and ``g_over_t_db_k``
    must be provided (core exclusivity rule; the composite G/T figure is
    a boresight figure of merit).

    Attributes:
        name: Unique receiver name (link-selection key).
        antenna: Name of the antenna feeding this receiver.
        system_noise_temperature_k: System noise temperature, K.
        g_over_t_db_k: Composite receive figure of merit G/T, dB/K.
        line_loss_db: Receive line loss, dB (non-negative).
    """

    name: str
    antenna: str
    system_noise_temperature_k: float | None = None
    g_over_t_db_k: float | None = None
    line_loss_db: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.Receiver`` DTO."""
        return _native.Receiver(
            self.name,
            self.antenna,
            system_noise_temperature_k=self.system_noise_temperature_k,
            g_over_t_db_k=self.g_over_t_db_k,
            line_loss_db=self.line_loss_db,
        )


@dataclass(kw_only=True)
class Transponder:
    """Transparent (bent-pipe) transponder between two named antennas.

    Attributes:
        name: Unique transponder name.
        receive_antenna: Name of the receiving antenna.
        transmit_antenna: Name of the retransmitting antenna.
        translation_frequency_hz: Frequency translation ``f_out - f_in``,
            Hz (0.0 = no translation).
        gain_db: Transponder gain, dB.
    """

    name: str
    receive_antenna: str
    transmit_antenna: str
    translation_frequency_hz: float = 0.0
    gain_db: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.Transponder`` DTO."""
        return _native.Transponder(
            self.name,
            self.receive_antenna,
            self.transmit_antenna,
            self.translation_frequency_hz,
            self.gain_db,
        )


@dataclass(kw_only=True)
class CommsSubsystem:
    """Spacecraft RF chain: antennas, transmitters, receivers, transponders.

    Attributes:
        antennas: :class:`Antenna` entries (name-unique).
        transmitters: :class:`Transmitter` entries referencing antennas.
        receivers: :class:`Receiver` entries referencing antennas.
        transponders: :class:`Transponder` entries referencing antennas.
    """

    antennas: tuple[Antenna, ...] = ()
    transmitters: tuple[Transmitter, ...] = ()
    receivers: tuple[Receiver, ...] = ()
    transponders: tuple[Transponder, ...] = ()

    def to_native(self):
        """Lower to the ``leibniz._native.CommsSubsystem`` DTO."""
        antennas, transmitters, receivers, transponders = _prepare_rf_chain(
            self.antennas,
            self.transmitters,
            self.receivers,
            self.transponders,
        )
        return _native.CommsSubsystem(
            antennas=[a.to_native() for a in antennas],
            transmitters=[t.to_native() for t in transmitters],
            receivers=[r.to_native() for r in receivers],
            transponders=[t.to_native() for t in transponders],
        )


@dataclass(kw_only=True)
class GroundTerminal:
    """Ground terminal: station geometry, RF chain, scheduling capacity.

    Attributes:
        station: The ``api/mission`` :class:`GroundStation` dataclass
            (lat/lon/alt, elevation mask, parent body).
        antennas: Ground :class:`Antenna` entries.
        transmitters: Ground :class:`Transmitter` entries (uplink end).
        receivers: Ground :class:`Receiver` entries (downlink end).
        antenna_count: Simultaneous-contact capacity (C8 scheduling).
        setup_s: Pre-contact setup gap, seconds (C8 scheduling).
        teardown_s: Post-contact teardown gap, seconds (C8 scheduling).
    """

    station: GroundStation
    antennas: tuple[Antenna, ...] = ()
    transmitters: tuple[Transmitter, ...] = ()
    receivers: tuple[Receiver, ...] = ()
    antenna_count: int = 1
    setup_s: float = 0.0
    teardown_s: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.GroundTerminal`` DTO.

        RF retained-input shape is preflighted before the station or any RF
        child is lowered; construction then preserves the public field order.
        """
        antennas, transmitters, receivers, _ = _prepare_rf_chain(
            self.antennas, self.transmitters, self.receivers
        )
        return _native.GroundTerminal(
            self.station.to_native(),
            antennas=[a.to_native() for a in antennas],
            transmitters=[t.to_native() for t in transmitters],
            receivers=[r.to_native() for r in receivers],
            antenna_count=self.antenna_count,
            setup_s=self.setup_s,
            teardown_s=self.teardown_s,
        )


@dataclass(kw_only=True)
class LinkSelection:
    """Unidirectional link selection (FROZEN: duplex = two selections).

    Attributes:
        direction: ``"uplink"`` (ground to space) or ``"downlink"``
            (space to ground) — the FROZEN direction convention.
        transmitter: Transmitter name on the transmitting end (downlink:
            spacecraft; uplink: ground).
        receiver: Receiver name on the receiving end (downlink: ground;
            uplink: spacecraft).
        bit_rate_bps: Information bit rate, bit/s.
        required_ebn0_db: Required Eb/N0, dB
            (``margin_db = achieved - required``).
    """

    direction: str
    transmitter: str
    receiver: str
    bit_rate_bps: float
    required_ebn0_db: float

    def to_native(self):
        """Lower to the ``leibniz._native.LinkSelection`` DTO."""
        return _native.LinkSelection(
            self.direction,
            self.transmitter,
            self.receiver,
            self.bit_rate_bps,
            self.required_ebn0_db,
        )


# ---------------------------------------------------------------------------
# Modem layer (C4)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class Acm:
    """ACM policy: fixed MODCOD or threshold-hysteresis ladder switching.

    Build via the classmethods only. FROZEN margin sign:
    ``margin_db = achieved - required``.

    Attributes:
        kind: ``"fixed"`` or ``"threshold_hysteresis"``.
        modcod: Fixed-policy MODCOD ladder id.
        up_threshold_db: Margin strictly above which the policy steps one
            rung up, dB.
        down_threshold_db: Margin strictly below which the policy steps
            one rung down, dB.
        initial_modcod: Starting MODCOD id; ``None`` selects the most
            robust rung (ladder index 0).
    """

    kind: str
    modcod: str | None = None
    up_threshold_db: float | None = None
    down_threshold_db: float | None = None
    initial_modcod: str | None = None

    @classmethod
    def fixed(cls, modcod: str) -> Acm:
        """Always transmit the named MODCOD (no switching)."""
        return cls(kind="fixed", modcod=modcod)

    @classmethod
    def threshold_hysteresis(
        cls,
        up_threshold_db: float,
        down_threshold_db: float,
        initial_modcod: str | None = None,
    ) -> Acm:
        """Threshold-with-hysteresis ladder switching on the link margin."""
        return cls(
            kind="threshold_hysteresis",
            up_threshold_db=up_threshold_db,
            down_threshold_db=down_threshold_db,
            initial_modcod=initial_modcod,
        )

    def to_native(self):
        """Lower through ``_native.Acm.fixed`` / ``.threshold_hysteresis``."""
        if self.kind == "fixed":
            return _native.Acm.fixed(self.modcod)
        if self.kind == "threshold_hysteresis":
            return _native.Acm.threshold_hysteresis(
                self.up_threshold_db,
                self.down_threshold_db,
                initial_modcod=self.initial_modcod,
            )
        raise ValueError(
            f"unknown ACM kind '{self.kind}'; expected 'fixed' or "
            "'threshold_hysteresis'"
        )


@dataclass(kw_only=True)
class Modem:
    """Modem layer: symbol rate, MODCOD ladder, ACM policy.

    Attributes:
        symbol_rate_hz: Channel symbol rate, Hz.
        modcods: MODCOD ladder ids, MOST ROBUST FIRST (ids from the
            embedded core registry, e.g. ``"dvbs2-qpsk-1/2"``).
        acm: The :class:`Acm` switching policy.
    """

    symbol_rate_hz: float
    modcods: tuple[str, ...]
    acm: Acm

    def to_native(self):
        """Lower to the ``leibniz._native.Modem`` DTO."""
        modcods = _bounded_tuple(
            self.modcods,
            field="modem modcod_ids",
            maximum=_native.MAX_MODEM_MODCODS,
            convert=lambda value: value,
        )
        return _native.Modem(self.symbol_rate_hz, list(modcods), self.acm.to_native())


@dataclass(kw_only=True)
class TrackingLimits:
    """Receiver tracking-loop limits (C4 Doppler trackability gate).

    ``None`` disables a bound; core validation requires at least one
    bound. FROZEN Doppler sign: ``f_rx = f_tx * (1 - range_rate/c)``,
    positive range rate = opening.

    Attributes:
        max_abs_doppler_hz: Maximum trackable absolute Doppler shift, Hz.
        max_abs_doppler_rate_hz_s: Maximum trackable absolute Doppler
            rate, Hz/s.
    """

    max_abs_doppler_hz: float | None = None
    max_abs_doppler_rate_hz_s: float | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.TrackingLimits`` DTO."""
        return _native.TrackingLimits(
            max_abs_doppler_hz=self.max_abs_doppler_hz,
            max_abs_doppler_rate_hz_s=self.max_abs_doppler_rate_hz_s,
        )


# ---------------------------------------------------------------------------
# RF propagation (C3)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class RfPropagation:
    """RF propagation model: free space only, or analytic ITU gaseous+rain.

    Build via the classmethods only; the defaults mirror the native
    ``itu_analytic`` defaults exactly.

    Attributes:
        kind: ``"free_space_only"`` or ``"itu_analytic"``.
        water_vapor_density_g_m3: Surface water vapor density, g/m^3.
        rain_rate_mm_h: Point rain rate, mm/h (0.0 = no rain term).
        rain_exceedance_percent: Rain exceedance percentage of an average
            year.
        rain_height_km: Effective rain height, km.
        rain_polarization: ``"horizontal"``, ``"vertical"``, or
            ``"circular"``.
    """

    kind: str
    water_vapor_density_g_m3: float = 7.5
    rain_rate_mm_h: float = 0.0
    rain_exceedance_percent: float = 0.01
    rain_height_km: float = 4.0
    rain_polarization: str = "circular"

    @classmethod
    def free_space_only(cls) -> RfPropagation:
        """No atmosphere: attenuation exactly 0.0 dB for every input."""
        return cls(kind="free_space_only")

    @classmethod
    def itu_analytic(
        cls,
        water_vapor_density_g_m3: float = 7.5,
        rain_rate_mm_h: float = 0.0,
        rain_exceedance_percent: float = 0.01,
        rain_height_km: float = 4.0,
        rain_polarization: str = "circular",
    ) -> RfPropagation:
        """Analytic gaseous (dry air plus water vapor) plus rain model."""
        return cls(
            kind="itu_analytic",
            water_vapor_density_g_m3=water_vapor_density_g_m3,
            rain_rate_mm_h=rain_rate_mm_h,
            rain_exceedance_percent=rain_exceedance_percent,
            rain_height_km=rain_height_km,
            rain_polarization=rain_polarization,
        )

    def to_native(self):
        """Lower to the ``leibniz._native.RfPropagation`` DTO."""
        if self.kind == "free_space_only":
            return _native.RfPropagation.free_space_only()
        if self.kind == "itu_analytic":
            return _native.RfPropagation.itu_analytic(
                self.water_vapor_density_g_m3,
                self.rain_rate_mm_h,
                self.rain_exceedance_percent,
                self.rain_height_km,
                self.rain_polarization,
            )
        raise ValueError(
            f"unknown rf propagation kind '{self.kind}'; expected "
            "'free_space_only' or 'itu_analytic'"
        )


# ---------------------------------------------------------------------------
# Scheduling (C8)
# ---------------------------------------------------------------------------


@dataclass(kw_only=True)
class ScheduleSpacecraft:
    """One spacecraft entry of a constellation scheduling request.

    Attributes:
        id: Spacecraft id (schedule row key).
        trajectory: The native ``Trajectory`` object (passed through
            unchanged — the trajectory from a per-spacecraft
            ``SimulationRun`` result).
        comms: The spacecraft :class:`CommsSubsystem`.
        priority: Scheduling priority (higher wins contention).
    """

    id: str
    trajectory: object
    comms: CommsSubsystem
    priority: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.ScheduleSpacecraft`` DTO."""
        return _native.ScheduleSpacecraft(
            self.id, self.trajectory, self.comms.to_native(), self.priority
        )


# ---------------------------------------------------------------------------
# Attitude telemetry (C9)
# ---------------------------------------------------------------------------


@dataclass(kw_only=True)
class AttitudeTelemetry:
    """Sampled attitude telemetry driving attitude-coupled pointing (C9).

    Attributes:
        times_s: 1-D sample times, seconds relative to ``epoch_et_s``
            (strictly increasing; any array-like, normalized to a
            contiguous float64 numpy array).
        q_bi: ``(n, 4)`` quaternions, FROZEN scalar-first Hamilton
            ``[qw, qx, qy, qz]`` BODY-to-INERTIAL (unit within core
            tolerance).
        epoch_et_s: Absolute TDB ``et`` anchor of ``times_s``, seconds
            past J2000.
    """

    times_s: object
    q_bi: object
    epoch_et_s: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.AttitudeTelemetry`` DTO."""
        times_input, time_count = _bounded_attitude_times(self.times_s)
        quats_input, quaternion_count = _bounded_attitude_quaternions(self.q_bi)
        if time_count != quaternion_count:
            raise ValueError(
                "TelemetryAttitudeSource::from_samples: times_s has "
                f"{time_count} entries but q_bi has {quaternion_count}; "
                "the channels must be parallel"
            )
        times = np.ascontiguousarray(times_input, dtype=np.float64)
        quats = np.ascontiguousarray(quats_input, dtype=np.float64)
        return _native.AttitudeTelemetry(times, quats, self.epoch_et_s)


# ---------------------------------------------------------------------------
# Catalog bridge
# ---------------------------------------------------------------------------


def _station_key(station: GroundStation) -> str:
    """Best identifying key for a station: its catalog key when the
    instance comes from ``GROUND_STATION_CATALOG``, else code or name."""
    for key, entry in GROUND_STATION_CATALOG.items():
        if entry is station:
            return key
    return station.code or station.name


# Space-communications band letters by carrier frequency (Hz), matching
# the catalog's ``bands`` vocabulary. The X entry spans 7-12 GHz so the
# deep-space X-band uplink allocation (7.145-7.235 GHz) classifies as X
# (space-comms usage; the IEEE radar-letter boundary would put it in C).
_BAND_EDGES_HZ: tuple[tuple[str, float, float], ...] = (
    ("UHF", 0.3e9, 1.0e9),
    ("L", 1.0e9, 2.0e9),
    ("S", 2.0e9, 4.0e9),
    ("C", 4.0e9, 7.0e9),
    ("X", 7.0e9, 12.0e9),
    ("Ku", 12.0e9, 18.0e9),
    ("K", 18.0e9, 26.5e9),
    ("Ka", 26.5e9, 40.0e9),
)


def band_for_frequency_hz(frequency_hz: float) -> str | None:
    """Band letter for a carrier frequency (space-comms usage), or
    ``None`` when the frequency lies outside every mapped band."""
    for name, lo_hz, hi_hz in _BAND_EDGES_HZ:
        if lo_hz <= frequency_hz < hi_hz:
            return name
    return None


def terminal_from_catalog(
    station: GroundStation,
    frequency_hz: float,
    *,
    aperture_efficiency: float = 0.55,
    receiver_name: str = "rx",
    antenna_name: str = "dish",
    polarization: str = "rhcp",
) -> GroundTerminal:
    """Build a receive :class:`GroundTerminal` from a catalog station.

    Uses the station's RF metadata: a parabolic :class:`GainPattern` from
    ``antenna_diameter_m`` and a composite-G/T :class:`Receiver` from
    ``g_over_t_db_k``. The DSN/ESTRACK catalog RF figures are 810-005
    representative values (band- and configuration-dependent) — override
    the station fields for other configurations.

    The ground antenna's boresight ``(0, 0, 1)`` and reference
    ``(1, 0, 0)`` are placeholders: ground pointing is handled by the
    topocentric chain and ground antenna orientation does not enter the
    v1 budget.

    Args:
        station: An ``api/mission`` :class:`GroundStation` (typically
            from ``get_ground_station``).
        frequency_hz: Intended carrier frequency, Hz. Checked against
            the station's declared ``bands`` (when non-empty) and
            against the band validity of the catalog G/T figure
            (``g_over_t_band``; all DSN catalog G/T values are 810-005
            X-band figures) — a mismatch raises instead of silently
            applying a wrong-band composite G/T. The budget itself
            evaluates the parabolic gain at the LINK transmitter's
            frequency.
        aperture_efficiency: Parabolic aperture efficiency in (0, 1].
        receiver_name: Name given to the built receiver.
        antenna_name: Name given to the built antenna.
        polarization: Ground antenna polarization.

    Returns:
        A :class:`GroundTerminal` with one antenna and one G/T receiver.

    Raises:
        ValueError: When ``frequency_hz`` is not positive and finite;
            when ``frequency_hz`` maps outside the station's declared
            ``bands``; when it maps outside the ``g_over_t_band`` the
            catalog G/T figure applies to (override ``g_over_t_db_k``
            AND ``g_over_t_band`` for other configurations); or when
            the station lacks ``antenna_diameter_m`` or
            ``g_over_t_db_k`` (each message names the station key and
            the offending field).
    """
    key = _station_key(station)
    if not np.isfinite(frequency_hz) or frequency_hz <= 0.0:
        raise ValueError(
            f"frequency_hz must be positive and finite, got {frequency_hz} "
            f"for station '{key}'"
        )
    band = band_for_frequency_hz(frequency_hz)
    if station.bands and (band is None or band not in station.bands):
        raise ValueError(
            f"frequency_hz {frequency_hz} ({band or 'unmapped'} band) is outside "
            f"the bands declared for station '{key}': {station.bands}; override "
            "the station's RF fields for other configurations"
        )
    if station.g_over_t_band is not None and band != station.g_over_t_band:
        raise ValueError(
            f"station '{key}' catalog g_over_t_db_k ({station.g_over_t_db_k} dB/K) "
            f"is a {station.g_over_t_band}-band figure, but frequency_hz "
            f"{frequency_hz} maps to the {band or 'unmapped'} band; override "
            "g_over_t_db_k (and g_over_t_band) with a band-appropriate figure"
        )
    if station.antenna_diameter_m is None:
        raise ValueError(
            f"ground station '{key}' has no antenna_diameter_m catalog value; "
            "set it explicitly to build a terminal"
        )
    if station.g_over_t_db_k is None:
        raise ValueError(
            f"ground station '{key}' has no g_over_t_db_k catalog value; "
            "set it explicitly to build a terminal"
        )
    antenna = Antenna(
        name=antenna_name,
        boresight_b=(0.0, 0.0, 1.0),
        reference_b=(1.0, 0.0, 0.0),
        pattern=GainPattern.parabolic(station.antenna_diameter_m, aperture_efficiency),
        polarization=polarization,
    )
    receiver = Receiver(
        name=receiver_name,
        antenna=antenna_name,
        g_over_t_db_k=station.g_over_t_db_k,
    )
    return GroundTerminal(station=station, antennas=(antenna,), receivers=(receiver,))
