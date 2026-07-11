"""Power spec builders for the python user surface (P8).

Each class here is a small, declarative dataclass that lowers to the
corresponding ``leibniz._native`` power DTO via ``to_native()`` (the
``api/comms`` specs idiom). Validation is delegated to the native
constructors — the wrapped ``native_core`` spec types are the single
validation source; ``ValueError`` messages surface from core unchanged.

FROZEN conventions: units power W, battery energy Wh, capacity Ah,
voltage V, current A, temperature K; all epochs and schedule windows are
absolute TDB ``et`` seconds past J2000; SoC in [0,1] over FULL capacity
(``soc_floor = 1 - depth_of_discharge_limit``); battery current positive
= CHARGING; per-panel body-frame unit normal ``normal_b`` with incidence
``max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))``; the march is
fully deterministic (no RNG anywhere).

Load sources compose onto the FROZEN P5 channel names ``base`` /
``modes`` / ``comms:x`` / ``payload:y``. DOCUMENTED v1 python deferral:
the core ADCS-actuator load source (wheel motor + MTQ coil power from
ADCS telemetry) has no python spec here — it needs ADCS telemetry
plumbing at the python boundary, deferred past P8.

``AttitudeTelemetry`` is re-exported from ``api/comms`` (its single
python home) — quaternions are FROZEN scalar-first Hamilton
``[qw, qx, qy, qz]`` BODY-to-INERTIAL.
"""

from __future__ import annotations

from dataclasses import dataclass

import leibniz._native as _native

from ..comms.specs import AttitudeTelemetry

__all__ = [
    "ArrayCircuit",
    "ArrayDegradation",
    "ArrayThermal",
    "AttitudeTelemetry",
    "BaseLoad",
    "Battery",
    "BatteryCell",
    "BatteryDegradation",
    "BatteryPack",
    "CommsTransmitLoad",
    "ElectricalPower",
    "Eps",
    "Loads",
    "ModeScheduleLoad",
    "Panel",
    "PanelArray",
    "PayloadDutyLoad",
    "PowerDegradation",
    "PowerSubsystem",
    "SolarArray",
    "SolarCell",
]


# ---------------------------------------------------------------------------
# Energy-balance (C7) component specs
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class SolarArray:
    """Legacy single-effective-normal solar array.

    Attributes:
        area_m2: Total collecting area, m^2 (strictly positive).
        cell_efficiency: Conversion efficiency, fraction in (0, 1].
        pointing: ``"sun_tracking"`` (the default; rejects a provided
            ``normal_lvlh``) or ``"body_fixed_lvlh"`` (requires
            ``normal_lvlh``).
        normal_lvlh: LVLH-frame array unit normal (frozen M4 RSW triad),
            required iff ``pointing="body_fixed_lvlh"``.
    """

    area_m2: float
    cell_efficiency: float
    pointing: str = "sun_tracking"
    normal_lvlh: tuple[float, float, float] | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.SolarArray`` DTO."""
        return _native.SolarArray(
            self.area_m2,
            self.cell_efficiency,
            pointing=self.pointing,
            normal_lvlh=None if self.normal_lvlh is None else list(self.normal_lvlh),
        )


@dataclass(frozen=True, kw_only=True)
class Battery:
    """Energy-balance battery (Wh bookkeeping tier).

    The usable floor is ``soc_floor = 1 - depth_of_discharge_limit``
    (single home ``BatterySpec::soc_floor`` in core — never re-derived).

    Attributes:
        capacity_wh: Full battery capacity, Wh (strictly positive).
        depth_of_discharge_limit: Usable-depth fraction in (0, 1].
        charge_efficiency: Charge efficiency, fraction in (0, 1].
        discharge_efficiency: Discharge efficiency, fraction in (0, 1].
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


@dataclass(frozen=True, kw_only=True)
class Loads:
    """Base + per-transmitter electrical loads.

    The named transmit loads are the mission single home of
    per-transmitter wattage — :class:`CommsTransmitLoad` resolves its
    wattage against these entries at compute time.

    Attributes:
        base_load_w: Constant platform load, W (finite, non-negative).
        transmit_loads_w: ``(transmitter, load_w)`` pairs (name-unique).
    """

    base_load_w: float
    transmit_loads_w: tuple[tuple[str, float], ...] = ()

    def to_native(self):
        """Lower to the ``leibniz._native.PowerLoads`` DTO."""
        return _native.PowerLoads(
            self.base_load_w,
            [(str(name), float(load_w)) for name, load_w in self.transmit_loads_w],
        )


# ---------------------------------------------------------------------------
# Electrical-tier (P1/P2/P3) component specs
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class SolarCell:
    """Solar-cell IV-curve spec at datasheet reference conditions.

    Attributes:
        voc_v: Open-circuit voltage at reference, V.
        isc_a: Short-circuit current at reference, A.
        vmp_v: Maximum-power-point voltage at reference, V.
        imp_a: Maximum-power-point current at reference, A.
        g_ref_w_m2: Reference irradiance, W/m^2.
        t_ref_k: Reference cell temperature, K.
        alpha_isc_a_per_k: Short-circuit current temperature
            coefficient, A/K.
        beta_voc_v_per_k: Open-circuit voltage temperature coefficient,
            V/K.
    """

    voc_v: float
    isc_a: float
    vmp_v: float
    imp_a: float
    g_ref_w_m2: float
    t_ref_k: float
    alpha_isc_a_per_k: float
    beta_voc_v_per_k: float

    def to_native(self):
        """Lower to the ``leibniz._native.SolarCell`` DTO."""
        return _native.SolarCell(
            self.voc_v,
            self.isc_a,
            self.vmp_v,
            self.imp_a,
            self.g_ref_w_m2,
            self.t_ref_k,
            self.alpha_isc_a_per_k,
            self.beta_voc_v_per_k,
        )


@dataclass(frozen=True, kw_only=True)
class ArrayCircuit:
    """Array series/parallel circuit topology.

    Attributes:
        cells_per_string: Series cells per string (at least 1).
        strings: Parallel strings (at least 1).
    """

    cells_per_string: int
    strings: int

    def to_native(self):
        """Lower to the ``leibniz._native.ArrayCircuit`` DTO."""
        return _native.ArrayCircuit(self.cells_per_string, self.strings)


@dataclass(frozen=True, kw_only=True)
class ArrayThermal:
    """Flat-plate array thermal model (temperatures K).

    When absent from :class:`ElectricalPower` the array is held at the
    cell reference temperature during the march.

    Attributes:
        absorptivity: Solar absorptivity, fraction in (0, 1].
        emissivity_effective: Effective (two-sided) emissivity, fraction
            in (0, 1].
        sink_temperature_k: Radiative sink temperature, K.
        areal_heat_capacity_j_per_m2_k: Areal heat capacity, J/(m^2 K).
    """

    absorptivity: float
    emissivity_effective: float
    sink_temperature_k: float
    areal_heat_capacity_j_per_m2_k: float

    def to_native(self):
        """Lower to the ``leibniz._native.ArrayThermal`` DTO."""
        return _native.ArrayThermal(
            self.absorptivity,
            self.emissivity_effective,
            self.sink_temperature_k,
            self.areal_heat_capacity_j_per_m2_k,
        )


@dataclass(frozen=True, kw_only=True)
class BatteryCell:
    """Equivalent-circuit battery cell (capacity Ah, voltage V).

    FROZEN sign convention: battery current positive = CHARGING.

    Attributes:
        voc_points: ``(soc, voc_v)`` pairs (SoC in [0,1] over FULL
            capacity; first exactly 0.0, last exactly 1.0, strictly
            increasing SoC, non-decreasing voltage).
        r_int_ohm: Internal resistance, ohm (finite, non-negative;
            ``0.0`` legal — the lossless idealization, where the
            electrical-tier terminal solve degenerates to ``V = Voc``).
        capacity_ah: Cell capacity, Ah (strictly positive).
        coulombic_efficiency: Charge coulombic efficiency, fraction in
            (0, 1]; ``None`` resolves to the ideal ``1.0``.
    """

    voc_points: tuple[tuple[float, float], ...]
    r_int_ohm: float
    capacity_ah: float
    coulombic_efficiency: float | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.BatteryCell`` DTO."""
        return _native.BatteryCell(
            [(float(soc), float(voc_v)) for soc, voc_v in self.voc_points],
            self.r_int_ohm,
            self.capacity_ah,
            coulombic_efficiency=self.coulombic_efficiency,
        )


@dataclass(frozen=True, kw_only=True)
class BatteryPack:
    """Battery pack series/parallel topology.

    Attributes:
        series: Series cells per string (at least 1).
        parallel: Parallel strings (at least 1).
    """

    series: int
    parallel: int

    def to_native(self):
        """Lower to the ``leibniz._native.BatteryPack`` DTO."""
        return _native.BatteryPack(self.series, self.parallel)


@dataclass(frozen=True, kw_only=True)
class Eps:
    """EPS bus spec (topology + efficiencies + charge taper).

    Attributes:
        topology: ``"direct_energy_transfer"`` (rejects a provided
            ``mppt_efficiency``) or ``"peak_power_tracking"`` (requires
            ``mppt_efficiency``).
        harness_efficiency: Harness/distribution efficiency, fraction in
            (0, 1].
        soc_taper_start: SoC in [0, 1) above which the charge current
            tapers toward zero at full.
        mppt_efficiency: MPPT converter efficiency, fraction in (0, 1];
            required iff ``topology="peak_power_tracking"``.
    """

    topology: str
    harness_efficiency: float
    soc_taper_start: float
    mppt_efficiency: float | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.Eps`` DTO."""
        return _native.Eps(
            self.topology,
            self.harness_efficiency,
            self.soc_taper_start,
            mppt_efficiency=self.mppt_efficiency,
        )


@dataclass(frozen=True, kw_only=True)
class ElectricalPower:
    """Electrical-tier component bundle (cell + circuit + pack + EPS).

    Attaching this to :class:`PowerSubsystem` selects the ``electrical``
    fidelity tier — ``energy_balance`` stays the bit-frozen C7 math.

    Attributes:
        solar_cell: The :class:`SolarCell` IV-curve spec.
        array_circuit: The :class:`ArrayCircuit` topology.
        battery_cell: The :class:`BatteryCell` equivalent circuit.
        battery_pack: The :class:`BatteryPack` topology.
        eps: The :class:`Eps` bus spec.
        array_thermal: Optional :class:`ArrayThermal`; ``None`` holds
            the array at the cell reference temperature.
    """

    solar_cell: SolarCell
    array_circuit: ArrayCircuit
    battery_cell: BatteryCell
    battery_pack: BatteryPack
    eps: Eps
    array_thermal: ArrayThermal | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.ElectricalPower`` DTO."""
        return _native.ElectricalPower(
            self.solar_cell.to_native(),
            self.array_circuit.to_native(),
            self.battery_cell.to_native(),
            self.battery_pack.to_native(),
            self.eps.to_native(),
            array_thermal=None
            if self.array_thermal is None
            else self.array_thermal.to_native(),
        )


# ---------------------------------------------------------------------------
# Mission-life degradation (P9)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class ArrayDegradation:
    """Solar-array mission-life power fade model (P9).

    Exactly ONE parameter group must be provided (the native
    constructor owns the selection and all validation — fields pass
    straight through):

    - ``rate_per_year`` alone: constant fractional power fade per
      Julian year (31 557 600 s), compounded — factor
      ``(1 - rate_per_year)^years``, rate a fraction in [0, 1).
    - ``bol_factor`` + ``eol_factor`` + ``eol_years`` together:
      begin-of-life / end-of-life factor anchors, linearly
      interpolated on the years axis and held at ``eol_factor`` past
      end-of-life.

    Mission-life degradation requires the ``electrical`` fidelity tier
    (``energy_balance`` is the bit-frozen C7 path).

    Attributes:
        rate_per_year: Fractional power fade per Julian year
            (dimensionless), in [0, 1); selects the annual-rate model.
        bol_factor: Begin-of-life power factor (dimensionless), in
            (0, 1].
        eol_factor: End-of-life power factor (dimensionless), in
            (0, 1] and at most ``bol_factor``.
        eol_years: Mission years (Julian years) at which
            ``eol_factor`` is reached, strictly positive.
    """

    rate_per_year: float | None = None
    bol_factor: float | None = None
    eol_factor: float | None = None
    eol_years: float | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.ArrayDegradation`` DTO."""
        return _native.ArrayDegradation(
            rate_per_year=self.rate_per_year,
            bol_factor=self.bol_factor,
            eol_factor=self.eol_factor,
            eol_years=self.eol_years,
        )


@dataclass(frozen=True, kw_only=True)
class BatteryDegradation:
    """Battery mission-life capacity fade model (P9).

    Combined fade: calendar fade compounded per Julian year
    (31 557 600 s) times cycle fade booked per FEC (full equivalent
    cycle — SoC throughput over FULL capacity). Requires the
    ``electrical`` fidelity tier.

    Attributes:
        calendar_fade_per_year: Fractional capacity fade per Julian
            year (dimensionless), in [0, 1).
        cycle_fade_per_fec: Fractional capacity fade per FEC
            (dimensionless), in [0, 1).
        initial_fec: FEC count already accumulated at mission start
            (prior mission life; finite, non-negative); ``None``
            resolves to ``0.0`` (a fresh battery).
    """

    calendar_fade_per_year: float
    cycle_fade_per_fec: float
    initial_fec: float | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.BatteryDegradation`` DTO."""
        return _native.BatteryDegradation(
            self.calendar_fade_per_year,
            self.cycle_fade_per_fec,
            initial_fec=self.initial_fec,
        )


@dataclass(frozen=True, kw_only=True)
class PowerDegradation:
    """Whole mission-life degradation block (P9).

    Both components ``None`` is legal and equivalent to zero
    degradation (every factor exactly 1.0). Requires the
    ``electrical`` fidelity tier on the enclosing
    :class:`PowerSubsystem` — attaching it to the bit-frozen
    ``energy_balance`` C7 path is a validation error.

    Attributes:
        mission_start_et_s: Hardware begin-of-life epoch, absolute TDB
            ``et`` seconds past J2000 (elapsed mission life is measured
            from it in Julian years of 31 557 600 s).
        array: Optional :class:`ArrayDegradation` power fade model.
        battery: Optional :class:`BatteryDegradation` capacity fade
            model.
    """

    mission_start_et_s: float
    array: ArrayDegradation | None = None
    battery: BatteryDegradation | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.PowerDegradation`` DTO."""
        return _native.PowerDegradation(
            self.mission_start_et_s,
            array=None if self.array is None else self.array.to_native(),
            battery=None if self.battery is None else self.battery.to_native(),
        )


@dataclass(frozen=True, kw_only=True)
class PowerSubsystem:
    """Whole power subsystem: array + battery + loads (+ electrical).

    Fidelity tier rules (core single home): attaching ``electrical``
    selects the ``electrical`` tier; an explicit
    ``fidelity="energy_balance"`` downgrade afterwards sticks (the
    electrical data is carried but ignored); ``fidelity="electrical"``
    without an ``electrical`` block is a validation error; a
    ``degradation`` block requires the ``electrical`` tier
    (``energy_balance`` is the bit-frozen C7 path).

    Attributes:
        solar_array: The :class:`SolarArray` spec.
        battery: The :class:`Battery` spec.
        loads: The :class:`Loads` spec.
        electrical: Optional :class:`ElectricalPower` bundle.
        fidelity: Optional explicit tier: ``"energy_balance"`` or
            ``"electrical"``; ``None`` keeps the tier implied above.
        initial_soc: SoC at march start, in [``soc_floor``, 1.0] over
            FULL capacity; ``None`` starts full (exactly 1.0).
        degradation: Optional :class:`PowerDegradation` mission-life
            block (P9); ``None`` means zero degradation, bit-identical
            to a run that never mentioned degradation.
    """

    solar_array: SolarArray
    battery: Battery
    loads: Loads
    electrical: ElectricalPower | None = None
    fidelity: str | None = None
    initial_soc: float | None = None
    degradation: PowerDegradation | None = None

    def to_native(self):
        """Lower to the ``leibniz._native.PowerSubsystem`` DTO."""
        return _native.PowerSubsystem(
            self.solar_array.to_native(),
            self.battery.to_native(),
            self.loads.to_native(),
            electrical=None if self.electrical is None else self.electrical.to_native(),
            fidelity=self.fidelity,
            initial_soc=self.initial_soc,
            degradation=None if self.degradation is None else self.degradation.to_native(),
        )


# ---------------------------------------------------------------------------
# Panel geometry (P4)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class Panel:
    """One solar panel with a body-frame unit normal.

    FROZEN incidence (convention 9):
    ``incidence = max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))``.

    Attributes:
        name: Unique panel name.
        normal_b: Body-frame UNIT normal (unit within core tolerance).
        area_m2: Panel area, m^2 (strictly positive).
    """

    name: str
    normal_b: tuple[float, float, float]
    area_m2: float

    def to_native(self):
        """Lower to the ``leibniz._native.Panel`` DTO."""
        return _native.Panel(self.name, list(self.normal_b), self.area_m2)


@dataclass(frozen=True, kw_only=True)
class PanelArray:
    """Multi-panel solar array.

    A multi-panel array requires a true attitude source (the analytic
    pointing fallbacks carry one shared effective-normal incidence).

    Attributes:
        panels: The :class:`Panel` entries (name-unique, at least one).
    """

    panels: tuple[Panel, ...]

    def to_native(self):
        """Lower to the ``leibniz._native.PanelArray`` DTO."""
        return _native.PanelArray([panel.to_native() for panel in self.panels])


# ---------------------------------------------------------------------------
# Load-timeline sources (P5; FROZEN channel names)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class BaseLoad:
    """Constant base load (FROZEN channel name ``base``).

    Attributes:
        load_w: Constant load, W (finite, non-negative).
    """

    load_w: float

    def to_native(self):
        """Lower via ``leibniz._native.PowerLoad.base``."""
        return _native.PowerLoad.base(self.load_w)


@dataclass(frozen=True, kw_only=True)
class ModeScheduleLoad:
    """Mode-schedule load (FROZEN channel name ``modes``).

    Attributes:
        modes: ``(mode, load_w)`` pairs naming each mode's draw, W.
        schedule: ``(mode, start_et_s, end_et_s)`` half-open windows,
            absolute TDB ``et`` seconds past J2000 (non-overlapping —
            overlap is a validation error).
    """

    modes: tuple[tuple[str, float], ...]
    schedule: tuple[tuple[str, float, float], ...]

    def to_native(self):
        """Lower via ``leibniz._native.PowerLoad.mode_schedule``."""
        return _native.PowerLoad.mode_schedule(
            [(str(mode), float(load_w)) for mode, load_w in self.modes],
            [
                (str(mode), float(start_et_s), float(end_et_s))
                for mode, start_et_s, end_et_s in self.schedule
            ],
        )


@dataclass(frozen=True, kw_only=True)
class CommsTransmitLoad:
    """Comms transmit load (FROZEN channel name ``comms:x``).

    The wattage is resolved at compute time from the subsystem
    :class:`Loads` ``transmit_loads_w`` entry matching ``transmitter``
    (the mission single home of per-transmitter wattage).

    Attributes:
        transmitter: Transmitter name (must have a subsystem entry).
        schedule: ``(start_et_s, end_et_s)`` half-open transmit
            intervals, absolute TDB ``et`` seconds past J2000.
    """

    transmitter: str
    schedule: tuple[tuple[float, float], ...]

    def to_native(self):
        """Lower via ``leibniz._native.PowerLoad.comms_transmit``."""
        return _native.PowerLoad.comms_transmit(
            self.transmitter,
            [(float(start_et_s), float(end_et_s)) for start_et_s, end_et_s in self.schedule],
        )


@dataclass(frozen=True, kw_only=True)
class PayloadDutyLoad:
    """Payload duty-cycle load (FROZEN channel name ``payload:y``).

    Attributes:
        name: Payload name (channel becomes ``payload:name``).
        power_w: Draw while a window is active, W.
        windows: ``(start_et_s, end_et_s)`` half-open duty windows,
            absolute TDB ``et`` seconds past J2000 (disjoint, sorted).
    """

    name: str
    power_w: float
    windows: tuple[tuple[float, float], ...]

    def to_native(self):
        """Lower via ``leibniz._native.PowerLoad.payload_duty``."""
        return _native.PowerLoad.payload_duty(
            self.name,
            self.power_w,
            [(float(start_et_s), float(end_et_s)) for start_et_s, end_et_s in self.windows],
        )
