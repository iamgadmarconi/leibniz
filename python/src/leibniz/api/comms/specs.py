"""Comms spec builders for the python user surface (C10 + N4).

Each class here is a small, declarative dataclass that lowers to the
corresponding ``leibniz._native`` comms DTO via ``to_native()`` (the
``api/mission`` ``GroundStation``/``Instrument`` idiom). Validation is
delegated to the native constructors — the wrapped ``native_core`` spec
types are the single validation source; ``ValueError`` messages surface
from core unchanged.

The N4 network specs (``NetworkNodeSpec``/``NetworkEdgeSpec``/
``NetworkDemandSpec``/``NetworkContentionSpec``/``DuplexSpec``) build
JSON payload fragments via ``to_payload()`` instead: the
``simulate-comms-network`` operation is marshaled through the SINGLE
frozen transport schema shared with the CLI
(``leibniz_config::dto::comms::CommsNetworkDto``), so python-vs-CLI
parity is bitwise by construction. ``to_payload()`` validation is loud
and structural only — the transport/core chain is the single numeric
validation source.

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
    "Battery",
    "CommsSubsystem",
    "DataGeneration",
    "DuplexSpec",
    "GainPattern",
    "GroundTerminal",
    "LinkSelection",
    "Loads",
    "Modem",
    "NetworkBufferSpec",
    "NetworkContentionSpec",
    "NetworkDemandSpec",
    "NetworkEdgeSpec",
    "NetworkNodeSpec",
    "NetworkReceiverSpec",
    "PowerSubsystem",
    "Receiver",
    "Recorder",
    "RfPropagation",
    "ScheduleSpacecraft",
    "SolarArray",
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


def _integer(value, field: str) -> int:
    """Lower one scalar to ``int``, rejecting non-integral values loudly.

    A bare ``int()`` silently truncates (``int(1000.7) == 1000``),
    violating the FROZEN whole-bits convention — accept ints and
    integral floats only, naming the offending field.
    """
    if isinstance(value, (float, np.floating)):
        number = float(value)
        if not (math.isfinite(number) and number.is_integer()):
            raise ValueError(f"{field} must be a whole number, got {number}")
        return int(number)
    return int(value)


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
    def gaussian(cls, peak_gain_dbi: float, half_power_beamwidth_deg: float) -> GainPattern:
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
            points_deg_dbi=tuple((float(a), float(g)) for a, g in points_deg_dbi),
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
            return _native.GainPattern.tabulated(list(self.points_deg_dbi))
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
        return _native.CommsSubsystem(
            antennas=[a.to_native() for a in self.antennas],
            transmitters=[t.to_native() for t in self.transmitters],
            receivers=[r.to_native() for r in self.receivers],
            transponders=[t.to_native() for t in self.transponders],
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

        The station dataclass is lowered first (``station.to_native()``);
        the RF chain and scheduling capacity follow.
        """
        return _native.GroundTerminal(
            self.station.to_native(),
            antennas=[a.to_native() for a in self.antennas],
            transmitters=[t.to_native() for t in self.transmitters],
            receivers=[r.to_native() for r in self.receivers],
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
        return _native.Modem(self.symbol_rate_hz, list(self.modcods), self.acm.to_native())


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
# Data flow (C6) and scheduling (C8)
# ---------------------------------------------------------------------------


@dataclass(kw_only=True)
class Recorder:
    """Onboard recorder: capacity and initial fill, bits.

    Attributes:
        capacity_bits: Recorder capacity, bits.
        initial_fill_bits: Fill at simulation start, bits.
    """

    capacity_bits: float
    initial_fill_bits: float = 0.0

    def to_native(self):
        """Lower to the ``leibniz._native.Recorder`` DTO."""
        return _native.Recorder(self.capacity_bits, self.initial_fill_bits)


@dataclass(frozen=True, kw_only=True)
class DataGeneration:
    """Onboard data-generation profile (rates bit/s).

    Build via the classmethods only.

    Attributes:
        kind: ``"constant_rate"``, ``"duty_cycled"``, or ``"piecewise"``.
        rate_bps: Generation rate, bit/s.
        period_s: Duty cycle period, seconds.
        duty_fraction: On-fraction of each period in [0, 1].
        steps: Piecewise-constant ``(t_s, rate_bps)`` timeline (times are
            seconds since simulation start).
    """

    kind: str
    rate_bps: float | None = None
    period_s: float | None = None
    duty_fraction: float | None = None
    steps: tuple[tuple[float, float], ...] = ()

    @classmethod
    def constant_rate(cls, rate_bps: float) -> DataGeneration:
        """Constant generation rate for the whole run."""
        return cls(kind="constant_rate", rate_bps=rate_bps)

    @classmethod
    def duty_cycled(cls, rate_bps: float, period_s: float, duty_fraction: float) -> DataGeneration:
        """Periodic on/off duty cycle."""
        return cls(
            kind="duty_cycled",
            rate_bps=rate_bps,
            period_s=period_s,
            duty_fraction=duty_fraction,
        )

    @classmethod
    def piecewise(cls, steps) -> DataGeneration:
        """Piecewise-constant ``(t_s, rate_bps)`` timeline."""
        return cls(kind="piecewise", steps=tuple((float(t), float(r)) for t, r in steps))

    def _lower(self) -> tuple[object, dict]:
        """THE single kind-dispatch, producing BOTH encodings at once:
        the ``leibniz._native`` DTO and the transport JSON fragment. A
        new kind added here lands in both lowerings by construction —
        the thin ``to_native``/``to_payload`` adapters never dispatch on
        their own."""
        if self.kind == "constant_rate":
            rate_bps = _finite(self.rate_bps, "DataGeneration.rate_bps")
            return (
                _native.DataGeneration.constant_rate(rate_bps),
                {"type": "constant_rate", "rate_bps": rate_bps},
            )
        if self.kind == "duty_cycled":
            rate_bps = _finite(self.rate_bps, "DataGeneration.rate_bps")
            period_s = _finite(self.period_s, "DataGeneration.period_s")
            duty_fraction = _finite(self.duty_fraction, "DataGeneration.duty_fraction")
            return (
                _native.DataGeneration.duty_cycled(rate_bps, period_s, duty_fraction),
                {
                    "type": "duty_cycled",
                    "rate_bps": rate_bps,
                    "period_s": period_s,
                    "duty_fraction": duty_fraction,
                },
            )
        if self.kind == "piecewise":
            steps = [
                (
                    _finite(t, f"DataGeneration.steps[{i}].t_s"),
                    _finite(r, f"DataGeneration.steps[{i}].rate_bps"),
                )
                for i, (t, r) in enumerate(self.steps)
            ]
            return (
                _native.DataGeneration.piecewise(steps),
                {
                    "type": "piecewise_timeline",
                    "steps": [{"t_s": t, "rate_bps": r} for t, r in steps],
                },
            )
        raise ValueError(
            f"unknown data generation kind '{self.kind}'; expected "
            "'constant_rate', 'duty_cycled', or 'piecewise'"
        )

    def to_native(self):
        """Lower to the ``leibniz._native.DataGeneration`` DTO."""
        return self._lower()[0]

    def to_payload(self) -> dict:
        """Build the ``DataGenerationDto`` JSON fragment (N4 transport)."""
        return self._lower()[1]


@dataclass(kw_only=True)
class ScheduleSpacecraft:
    """One spacecraft entry of a constellation scheduling request.

    Attributes:
        id: Spacecraft id (schedule row key).
        trajectory: The native ``Trajectory`` object (passed through
            unchanged — the ``Propagator`` result trajectory).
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
# Power subsystem (C7)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class SolarArray:
    """Solar array: sun-tracking or LVLH body-fixed pointing.

    Build via the classmethods only. The LVLH normal uses the frozen M4
    RSW triad (x radial, y along-track, z orbit-normal).

    Attributes:
        kind: ``"sun_tracking"`` or ``"body_fixed_lvlh"``.
        area_m2: Array area, m^2.
        cell_efficiency: Cell efficiency in (0, 1].
        normal_lvlh: Array normal in the LVLH frame (body-fixed mode).
    """

    kind: str
    area_m2: float
    cell_efficiency: float
    normal_lvlh: tuple[float, float, float] = (0.0, 0.0, 1.0)

    @classmethod
    def sun_tracking(cls, area_m2: float, cell_efficiency: float) -> SolarArray:
        """Ideal sun tracking: incidence factor exactly 1.0 when sunlit."""
        return cls(kind="sun_tracking", area_m2=area_m2, cell_efficiency=cell_efficiency)

    @classmethod
    def body_fixed_lvlh(
        cls, area_m2: float, cell_efficiency: float, normal_lvlh
    ) -> SolarArray:
        """Array normal fixed in the LVLH frame (frozen M4 RSW triad)."""
        return cls(
            kind="body_fixed_lvlh",
            area_m2=area_m2,
            cell_efficiency=cell_efficiency,
            normal_lvlh=tuple(float(x) for x in normal_lvlh),
        )

    def _lower(self) -> tuple[object, dict]:
        """THE single kind-dispatch, producing BOTH encodings at once
        (see :meth:`DataGeneration._lower`)."""
        area_m2 = _finite(self.area_m2, "SolarArray.area_m2")
        cell_efficiency = _finite(self.cell_efficiency, "SolarArray.cell_efficiency")
        if self.kind == "sun_tracking":
            native = _native.SolarArray.sun_tracking(area_m2, cell_efficiency)
            pointing = {"type": "sun_tracking"}
        elif self.kind == "body_fixed_lvlh":
            normal_lvlh = [
                _finite(x, f"SolarArray.normal_lvlh[{i}]")
                for i, x in enumerate(self.normal_lvlh)
            ]
            native = _native.SolarArray.body_fixed_lvlh(area_m2, cell_efficiency, normal_lvlh)
            pointing = {"type": "body_fixed_lvlh", "normal_lvlh": normal_lvlh}
        else:
            raise ValueError(
                f"unknown solar array kind '{self.kind}'; expected 'sun_tracking' "
                "or 'body_fixed_lvlh'"
            )
        return (
            native,
            {
                "area_m2": area_m2,
                "cell_efficiency": cell_efficiency,
                "pointing": pointing,
            },
        )

    def to_native(self):
        """Lower to the ``leibniz._native.SolarArray`` DTO."""
        return self._lower()[0]

    def to_payload(self) -> dict:
        """Build the ``SolarArrayDto`` JSON fragment (N4 transport)."""
        return self._lower()[1]


@dataclass(kw_only=True)
class Battery:
    """Battery: capacity, depth-of-discharge limit, efficiencies.

    Attributes:
        capacity_wh: Battery capacity, Wh.
        depth_of_discharge_limit: Maximum usable discharge fraction in
            (0, 1].
        charge_efficiency: Charge efficiency in (0, 1].
        discharge_efficiency: Discharge efficiency in (0, 1].
    """

    capacity_wh: float
    depth_of_discharge_limit: float
    charge_efficiency: float
    discharge_efficiency: float

    def _lower(self) -> tuple[object, dict]:
        """THE single lowering, producing BOTH encodings at once from
        one field enumeration (see :meth:`DataGeneration._lower`)."""
        capacity_wh = _finite(self.capacity_wh, "Battery.capacity_wh")
        depth_of_discharge_limit = _finite(
            self.depth_of_discharge_limit, "Battery.depth_of_discharge_limit"
        )
        charge_efficiency = _finite(self.charge_efficiency, "Battery.charge_efficiency")
        discharge_efficiency = _finite(
            self.discharge_efficiency, "Battery.discharge_efficiency"
        )
        return (
            _native.Battery(
                capacity_wh,
                depth_of_discharge_limit,
                charge_efficiency,
                discharge_efficiency,
            ),
            {
                "capacity_wh": capacity_wh,
                "depth_of_discharge_limit": depth_of_discharge_limit,
                "charge_efficiency": charge_efficiency,
                "discharge_efficiency": discharge_efficiency,
            },
        )

    def to_native(self):
        """Lower to the ``leibniz._native.Battery`` DTO."""
        return self._lower()[0]

    def to_payload(self) -> dict:
        """Build the ``BatteryDto`` JSON fragment (N4 transport)."""
        return self._lower()[1]


@dataclass(kw_only=True)
class Loads:
    """Electrical loads: base load plus named per-transmitter loads, W.

    Attributes:
        base_load_w: Always-on bus load, W.
        transmit_loads: ``(transmitter_name, watts)`` pairs drawn only
            while that transmitter is draining the recorder.
    """

    base_load_w: float
    transmit_loads: tuple[tuple[str, float], ...] = ()

    def _lower(self) -> tuple[object, dict]:
        """THE single lowering, producing BOTH encodings at once from
        one field enumeration (see :meth:`DataGeneration._lower`)."""
        base_load_w = _finite(self.base_load_w, "Loads.base_load_w")
        transmit_loads = [
            (name, _finite(watts, f"Loads.transmit_loads[{name!r}]"))
            for name, watts in self.transmit_loads
        ]
        return (
            _native.Loads(base_load_w, transmit_loads),
            {
                "base_load_w": base_load_w,
                "transmit_loads": [
                    {"transmitter": name, "transmit_load_w": watts}
                    for name, watts in transmit_loads
                ],
            },
        )

    def to_native(self):
        """Lower to the ``leibniz._native.Loads`` DTO."""
        return self._lower()[0]

    def to_payload(self) -> dict:
        """Build the ``LoadsDto`` JSON fragment (N4 transport)."""
        return self._lower()[1]


@dataclass(kw_only=True)
class PowerSubsystem:
    """Spacecraft power subsystem: solar array, battery, loads (C7 gate).

    Attributes:
        solar_array: The :class:`SolarArray` spec.
        battery: The :class:`Battery` spec.
        loads: The :class:`Loads` spec.
    """

    solar_array: SolarArray
    battery: Battery
    loads: Loads

    def _lower(self) -> tuple[object, dict]:
        """THE single lowering, producing BOTH encodings at once from
        one child dispatch each (see :meth:`DataGeneration._lower`)."""
        solar_native, solar_payload = self.solar_array._lower()
        battery_native, battery_payload = self.battery._lower()
        loads_native, loads_payload = self.loads._lower()
        return (
            _native.PowerSubsystem(solar_native, battery_native, loads_native),
            {
                "solar_array": solar_payload,
                "battery": battery_payload,
                "loads": loads_payload,
            },
        )

    def to_native(self):
        """Lower to the ``leibniz._native.PowerSubsystem`` DTO."""
        return self._lower()[0]

    def to_payload(self) -> dict:
        """Build the ``PowerDto`` JSON fragment (N4 transport — the C7
        power shapes reused verbatim by the network node blocks)."""
        return self._lower()[1]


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
        times = np.ascontiguousarray(self.times_s, dtype=np.float64)
        quats = np.ascontiguousarray(self.q_bi, dtype=np.float64)
        return _native.AttitudeTelemetry(times, quats, self.epoch_et_s)


# ---------------------------------------------------------------------------
# Store-and-forward network (N4)
# ---------------------------------------------------------------------------

_NODE_KINDS = ("spacecraft", "ground_station")


@dataclass(frozen=True, kw_only=True)
class DuplexSpec:
    """Duplex scheme of one directed network edge (N4).

    Build via the classmethods only. FROZEN N4 reading: the half-duplex
    ``share`` is THE DECLARING EDGE'S OWN transmit-time fraction of the
    shared step when BOTH directions are closed (exactly one closed
    direction gets the full step); the reverse edge must also declare
    half-duplex, and the two shares must sum to at most 1.0 (slack below
    1.0 models guard time — transport/core validation).

    Attributes:
        kind: ``"fdd"`` or ``"half_duplex"``.
        share: Half-duplex transmit-time share in [0, 1].
    """

    kind: str = "fdd"
    share: float | None = None

    @classmethod
    def fdd(cls) -> DuplexSpec:
        """Frequency-division duplex: both directions get the full step."""
        return cls(kind="fdd")

    @classmethod
    def half_duplex(cls, share: float) -> DuplexSpec:
        """Half-duplex (TDD) with this edge's own transmit-time share."""
        return cls(kind="half_duplex", share=float(share))

    def to_payload(self) -> dict:
        """Build the duplex JSON fragment (N4 transport)."""
        if self.kind == "fdd":
            return {"type": "fdd"}
        if self.kind == "half_duplex":
            if self.share is None:
                raise ValueError(
                    "half_duplex duplex requires a share (build via "
                    "DuplexSpec.half_duplex(share))"
                )
            return {"type": "half_duplex", "share": _finite(self.share, "DuplexSpec.share")}
        raise ValueError(
            f"unknown duplex kind '{self.kind}'; expected 'fdd' or 'half_duplex'"
        )


@dataclass(kw_only=True)
class NetworkBufferSpec:
    """One per-destination buffer of a network node (N4, WHOLE bits).

    Attributes:
        destination: FINAL destination node id this buffer stores bits
            for.
        capacity_bits: Buffer capacity, whole bits; ``None`` means
            effectively INFINITE (the FROZEN ground source/sink
            convention).
        initial_fill_bits: Initial fill, whole bits (at most the finite
            capacity — core validation).
    """

    destination: str
    capacity_bits: int | None = None
    initial_fill_bits: int = 0

    def to_payload(self) -> dict:
        """Build the ``NetworkBufferDto`` JSON fragment."""
        if not str(self.destination).strip():
            raise ValueError("buffer destination must be a non-empty node id")
        payload: dict = {"destination": self.destination}
        if self.capacity_bits is not None:
            payload["capacity_bits"] = _integer(
                self.capacity_bits, "NetworkBufferSpec.capacity_bits"
            )
        if self.initial_fill_bits:
            payload["initial_fill_bits"] = _integer(
                self.initial_fill_bits, "NetworkBufferSpec.initial_fill_bits"
            )
        return payload


@dataclass(kw_only=True)
class NetworkNodeSpec:
    """One node of a comms network request (N4).

    Attributes:
        id: Caller-chosen node id (non-empty, unique in the request).
        kind: ``"spacecraft"`` (finite recorders; may carry ``power``)
            or ``"ground_station"`` (effectively infinite source/sink).
        buffers: Per-destination :class:`NetworkBufferSpec` entries
            (unique destination keys — transport validation).
        power: Optional C7 :class:`PowerSubsystem` gating this node's
            TRANSMIT edges (spacecraft only — ground Tx is UNGATED by
            the FROZEN convention; every Tx-edge transmitter must carry
            a named transmit load).
    """

    id: str
    kind: str
    buffers: tuple[NetworkBufferSpec, ...] = ()
    power: PowerSubsystem | None = None

    def to_payload(self) -> dict:
        """Build the ``NetworkNodeDto`` JSON fragment."""
        if not str(self.id).strip():
            raise ValueError("network node id must be non-empty")
        if self.kind not in _NODE_KINDS:
            raise ValueError(
                f"unknown network node kind '{self.kind}'; expected one of "
                f"{list(_NODE_KINDS)}"
            )
        payload: dict = {
            "id": self.id,
            "kind": self.kind,
            "buffers": [buffer.to_payload() for buffer in self.buffers],
        }
        if self.power is not None:
            payload["power"] = self.power.to_payload()
        return payload


@dataclass(kw_only=True)
class NetworkEdgeSpec:
    """One directed edge of a comms network request (N4).

    Exactly one of ``ground`` / ``crosslink`` must be provided: the raw
    JSON engine-spec fragment of the frozen transport schema (the C2
    ground-contact / C5 crosslink shapes of
    ``leibniz_config::dto::comms::NetworkGroundContactDto`` /
    ``NetworkCrosslinkContactDto``, including the trajectory-producing
    ``propagation`` blocks). The fragments stay raw dicts on this
    surface: propagation is a transport concept (the python-native
    workflow passes ``Trajectory`` objects to the OTHER analyzer
    methods), and mirroring the whole propagation schema into
    dataclasses would fork the single source of truth.

    Attributes:
        from_node: Transmitting node id (payload key ``from``).
        to_node: Receiving node id (payload key ``to``).
        ground: Ground-link engine spec fragment (dict), or ``None``.
        crosslink: Crosslink engine spec fragment (dict), or ``None``.
        schedule: Optional absolute ``(start_et_s, end_et_s)`` C8
            schedule intervals gating the edge drain.
        duplex: The :class:`DuplexSpec` (defaults to FDD).
        priority: Contention processing priority (higher schedules
            first); ignored without a contention block.
    """

    from_node: str
    to_node: str
    ground: dict | None = None
    crosslink: dict | None = None
    schedule: tuple[tuple[float, float], ...] | None = None
    duplex: DuplexSpec = DuplexSpec()
    priority: float = 0.0

    def to_payload(self) -> dict:
        """Build the ``NetworkEdgeDto`` JSON fragment."""
        for field_name, value in (("from_node", self.from_node), ("to_node", self.to_node)):
            if not str(value).strip():
                raise ValueError(f"network edge {field_name} must be a non-empty node id")
        if (self.ground is None) == (self.crosslink is None):
            raise ValueError(
                "provide exactly one of ground or crosslink per network edge "
                f"('{self.from_node}' -> '{self.to_node}')"
            )
        engine = self.ground if self.ground is not None else self.crosslink
        if not isinstance(engine, dict):
            raise ValueError(
                "the network edge engine spec must be a dict (the frozen "
                "transport JSON fragment)"
            )
        payload: dict = {"from": self.from_node, "to": self.to_node}
        if self.ground is not None:
            payload["ground"] = self.ground
        else:
            payload["crosslink"] = self.crosslink
        if self.schedule is not None:
            payload["schedule"] = [
                [
                    _finite(pair[0], f"NetworkEdgeSpec.schedule[{j}].start_et_s"),
                    _finite(pair[1], f"NetworkEdgeSpec.schedule[{j}].end_et_s"),
                ]
                for j, pair in enumerate(self.schedule)
            ]
        payload["duplex"] = self.duplex.to_payload()
        payload["priority"] = _finite(self.priority, "NetworkEdgeSpec.priority")
        return payload


@dataclass(kw_only=True)
class NetworkDemandSpec:
    """One traffic demand of a comms network request (N4).

    Attributes:
        origin: Node generating the bits (must register a buffer for
            the destination).
        destination: FINAL destination node (must register its own
            self-store).
        generation: The C6 :class:`DataGeneration` profile (times
            relative to the simulation start).
    """

    origin: str
    destination: str
    generation: DataGeneration

    def to_payload(self) -> dict:
        """Build the ``NetworkDemandDto`` JSON fragment.

        Shape checks only (the python charter): the semantic
        ``origin != destination`` rule belongs to the transport/core
        chain, which rejects naming the ``/spec/demands`` pointer.
        """
        for field_name, value in (("origin", self.origin), ("destination", self.destination)):
            if not str(value).strip():
                raise ValueError(f"network demand {field_name} must be a non-empty node id")
        return {
            "origin": self.origin,
            "destination": self.destination,
            "generation": self.generation.to_payload(),
        }


@dataclass(kw_only=True)
class NetworkReceiverSpec:
    """One receiving node's antenna capacity in the contention block.

    Attributes:
        node: Receiving node id (at most one entry per node).
        antenna_count: Simultaneous-contact capacity (1..=128 — core
            validation).
        setup_s: Pre-contact setup gap, seconds.
        teardown_s: Post-contact teardown gap, seconds.
    """

    node: str
    antenna_count: int = 1
    setup_s: float = 0.0
    teardown_s: float = 0.0

    def to_payload(self) -> dict:
        """Build the ``NetworkReceiverDto`` JSON fragment.

        Shape checks only (the python charter): the semantic
        ``antenna_count`` 1..=128 bound belongs to the transport/core
        chain, which rejects naming the ``antenna_count`` pointer.
        """
        if not str(self.node).strip():
            raise ValueError("contention receiver node must be a non-empty node id")
        return {
            "node": self.node,
            "antenna_count": _integer(self.antenna_count, "NetworkReceiverSpec.antenna_count"),
            "setup_s": _finite(self.setup_s, "NetworkReceiverSpec.setup_s"),
            "teardown_s": _finite(self.teardown_s, "NetworkReceiverSpec.teardown_s"),
        }


@dataclass(kw_only=True)
class NetworkContentionSpec:
    """The (Tx node x Rx antenna) contention block of a network request.

    Attributes:
        receivers: :class:`NetworkReceiverSpec` entries (registered
            nodes, at most one per node — transport validation).
        min_contact_s: Optional trimming floor, seconds (finite, > 0);
            ``None`` disables trimming.
    """

    receivers: tuple[NetworkReceiverSpec, ...]
    min_contact_s: float | None = None

    def to_payload(self) -> dict:
        """Build the ``NetworkContentionDto`` JSON fragment."""
        if not self.receivers:
            raise ValueError("contention receivers must be non-empty")
        payload: dict = {
            "receivers": [receiver.to_payload() for receiver in self.receivers],
        }
        if self.min_contact_s is not None:
            payload["min_contact_s"] = _finite(
                self.min_contact_s, "NetworkContentionSpec.min_contact_s"
            )
        return payload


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
