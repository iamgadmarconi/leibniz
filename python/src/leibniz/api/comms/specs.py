"""Comms spec builders for the python user surface (C10).

Each class here is a small, declarative dataclass that lowers to the
corresponding ``leibniz._native`` comms DTO via ``to_native()`` (the
``api/mission`` ``GroundStation``/``Instrument`` idiom). Validation is
delegated to the native constructors — the wrapped ``native_core`` spec
types are the single validation source; ``ValueError`` messages surface
from core unchanged.

FROZEN conventions: degrees at the python boundary (radians in core);
frequencies Hz, power W, temperatures K, rates bit/s, dB link math;
``margin_db = achieved - required``; uplink = ground to space, downlink
= space to ground; time is TDB ``et`` seconds past J2000; antenna frame
``{position_b (m), boresight_b, reference_b}`` body-frame vectors;
quaternions scalar-first Hamilton ``[qw, qx, qy, qz]`` body-to-inertial.
"""

from __future__ import annotations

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
    "GainPattern",
    "GroundTerminal",
    "LinkSelection",
    "Loads",
    "Modem",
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

    def to_native(self):
        """Lower to the ``leibniz._native.DataGeneration`` DTO."""
        if self.kind == "constant_rate":
            return _native.DataGeneration.constant_rate(self.rate_bps)
        if self.kind == "duty_cycled":
            return _native.DataGeneration.duty_cycled(
                self.rate_bps, self.period_s, self.duty_fraction
            )
        if self.kind == "piecewise":
            return _native.DataGeneration.piecewise(list(self.steps))
        raise ValueError(
            f"unknown data generation kind '{self.kind}'; expected "
            "'constant_rate', 'duty_cycled', or 'piecewise'"
        )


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

    def to_native(self):
        """Lower to the ``leibniz._native.SolarArray`` DTO."""
        if self.kind == "sun_tracking":
            return _native.SolarArray.sun_tracking(self.area_m2, self.cell_efficiency)
        if self.kind == "body_fixed_lvlh":
            return _native.SolarArray.body_fixed_lvlh(
                self.area_m2, self.cell_efficiency, list(self.normal_lvlh)
            )
        raise ValueError(
            f"unknown solar array kind '{self.kind}'; expected 'sun_tracking' "
            "or 'body_fixed_lvlh'"
        )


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

    def to_native(self):
        """Lower to the ``leibniz._native.Battery`` DTO."""
        return _native.Battery(
            self.capacity_wh,
            self.depth_of_discharge_limit,
            self.charge_efficiency,
            self.discharge_efficiency,
        )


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

    def to_native(self):
        """Lower to the ``leibniz._native.Loads`` DTO."""
        return _native.Loads(
            self.base_load_w,
            [(name, float(watts)) for name, watts in self.transmit_loads],
        )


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

    def to_native(self):
        """Lower to the ``leibniz._native.PowerSubsystem`` DTO."""
        return _native.PowerSubsystem(
            self.solar_array.to_native(),
            self.battery.to_native(),
            self.loads.to_native(),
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
        times = np.ascontiguousarray(self.times_s, dtype=np.float64)
        quats = np.ascontiguousarray(self.q_bi, dtype=np.float64)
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
