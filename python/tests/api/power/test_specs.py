"""P8 power spec tests: lowering, validation delegation, tier rules.

Every dataclass lowers via ``to_native()`` to its ``leibniz._native``
DTO; validation is delegated to the core validated constructors —
``ValueError`` messages surface from core unchanged and name the
offending field.

FROZEN conventions under test: units power W, energy Wh, capacity Ah,
voltage V, temperature K; SoC in [0,1] over FULL capacity
(``soc_floor = 1 - depth_of_discharge_limit``); fractions in the
half-open (0, 1]; per-panel body-frame unit ``normal_b``; schedule
windows absolute TDB ``et`` seconds, non-overlapping.
"""

import pytest

import leibniz._native as _native
from leibniz.api.comms.specs import AttitudeTelemetry as CommsAttitudeTelemetry
from leibniz.api.power.specs import (
    ArrayCircuit,
    ArrayThermal,
    AttitudeTelemetry,
    BaseLoad,
    Battery,
    BatteryCell,
    BatteryPack,
    CommsTransmitLoad,
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    Panel,
    PanelArray,
    PayloadDutyLoad,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)


def _solar_array() -> SolarArray:
    return SolarArray(area_m2=4.0, cell_efficiency=0.3)


def _battery() -> Battery:
    return Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    )


def _loads() -> Loads:
    return Loads(base_load_w=150.0, transmit_loads_w=(("x-tx", 80.0),))


def _electrical() -> ElectricalPower:
    """The canonical simulate-power electrical block (config example)."""
    return ElectricalPower(
        solar_cell=SolarCell(
            voc_v=2.7,
            isc_a=0.52,
            vmp_v=2.4,
            imp_a=0.50,
            g_ref_w_m2=1361.0,
            t_ref_k=298.15,
            alpha_isc_a_per_k=0.00032,
            beta_voc_v_per_k=-0.0062,
        ),
        array_circuit=ArrayCircuit(cells_per_string=20, strings=8),
        array_thermal=ArrayThermal(
            absorptivity=0.92,
            emissivity_effective=0.85,
            sink_temperature_k=3.0,
            areal_heat_capacity_j_per_m2_k=9000.0,
        ),
        battery_cell=BatteryCell(
            voc_points=((0.0, 3.0), (0.25, 3.45), (0.5, 3.7), (0.75, 3.95), (1.0, 4.2)),
            r_int_ohm=0.05,
            capacity_ah=5.2,
            coulombic_efficiency=0.99,
        ),
        battery_pack=BatteryPack(series=8, parallel=3),
        eps=Eps(
            topology="peak_power_tracking",
            harness_efficiency=0.98,
            soc_taper_start=0.9,
            mppt_efficiency=0.97,
        ),
    )


def test_specs_lower_to_native():
    """Every spec dataclass lowers to its native DTO on realistic
    values (the canonical simulate-power electrical numbers)."""
    assert isinstance(_solar_array().to_native(), _native.SolarArray)
    tracking = SolarArray(
        area_m2=4.0,
        cell_efficiency=0.3,
        pointing="body_fixed_lvlh",
        normal_lvlh=(0.0, 0.0, 1.0),
    )
    assert isinstance(tracking.to_native(), _native.SolarArray)
    assert isinstance(_battery().to_native(), _native.Battery)
    assert isinstance(_loads().to_native(), _native.PowerLoads)

    electrical = _electrical()
    assert isinstance(electrical.solar_cell.to_native(), _native.SolarCell)
    assert isinstance(electrical.array_circuit.to_native(), _native.ArrayCircuit)
    assert isinstance(electrical.array_thermal.to_native(), _native.ArrayThermal)
    assert isinstance(electrical.battery_cell.to_native(), _native.BatteryCell)
    assert isinstance(electrical.battery_pack.to_native(), _native.BatteryPack)
    assert isinstance(electrical.eps.to_native(), _native.Eps)
    assert isinstance(electrical.to_native(), _native.ElectricalPower)

    subsystem = PowerSubsystem(
        solar_array=_solar_array(),
        battery=_battery(),
        loads=_loads(),
        electrical=electrical,
        initial_soc=0.75,
    )
    assert isinstance(subsystem.to_native(), _native.PowerSubsystem)

    panel = Panel(name="px", normal_b=(0.0, 0.0, 1.0), area_m2=2.0)
    assert isinstance(panel.to_native(), _native.Panel)
    assert isinstance(PanelArray(panels=(panel,)).to_native(), _native.PanelArray)

    # The four load-timeline sources (FROZEN channel names base / modes
    # / comms:x / payload:y), each through its PowerLoad staticmethod.
    assert isinstance(BaseLoad(load_w=150.0).to_native(), _native.PowerLoad)
    modes = ModeScheduleLoad(
        modes=(("safe", 20.0), ("science", 60.0)),
        schedule=(("science", 300.0, 900.0), ("safe", 900.0, 1500.0)),
    )
    assert isinstance(modes.to_native(), _native.PowerLoad)
    transmit = CommsTransmitLoad(transmitter="x-tx", schedule=((1800.0, 2400.0),))
    assert isinstance(transmit.to_native(), _native.PowerLoad)
    payload = PayloadDutyLoad(name="imager", power_w=45.0, windows=((600.0, 1200.0),))
    assert isinstance(payload.to_native(), _native.PowerLoad)

    # AttitudeTelemetry is the SAME class as the comms spec (single
    # python home — re-exported, never redefined).
    assert AttitudeTelemetry is CommsAttitudeTelemetry


def test_spec_validation_errors_raise_value_error():
    """Invalid inputs raise ``ValueError`` carrying the CORE message
    that names the offending field (validation is delegated)."""
    # Bad DoD fraction: outside the half-open (0, 1].
    with pytest.raises(ValueError, match="depth_of_discharge_limit"):
        Battery(
            capacity_wh=420.0,
            depth_of_discharge_limit=1.5,
            charge_efficiency=0.95,
            discharge_efficiency=0.92,
        ).to_native()

    # Non-unit panel normal.
    with pytest.raises(ValueError, match="normal_b"):
        Panel(name="px", normal_b=(0.0, 0.0, 2.0), area_m2=2.0).to_native()

    # Overlapping mode-schedule windows.
    with pytest.raises(ValueError, match="mode schedule windows"):
        ModeScheduleLoad(
            modes=(("idle", 5.0),),
            schedule=(("idle", 0.0, 100.0), ("idle", 50.0, 150.0)),
        ).to_native()


def test_battery_cell_r_int_zero_is_legal_lossless_idealization():
    """``r_int_ohm`` is finite and NON-NEGATIVE per the core single
    validation home (``BatteryCellSpec::validate``): ``0.0`` is the
    documented lossless idealization (the electrical-tier terminal
    solve degenerates to ``V = Voc``), matching the config-surface DTO
    docs — it must lower, never reject. Negative values reject with
    the core message naming the field."""
    lossless = BatteryCell(
        voc_points=((0.0, 3.0), (0.5, 3.7), (1.0, 4.2)),
        r_int_ohm=0.0,
        capacity_ah=5.2,
        coulombic_efficiency=0.99,
    )
    assert isinstance(lossless.to_native(), _native.BatteryCell)

    with pytest.raises(ValueError, match="r_int_ohm"):
        BatteryCell(
            voc_points=((0.0, 3.0), (0.5, 3.7), (1.0, 4.2)),
            r_int_ohm=-0.05,
            capacity_ah=5.2,
            coulombic_efficiency=0.99,
        ).to_native()


def test_power_subsystem_tier_rules():
    """Fidelity tier rules: electrical without a block rejects;
    attaching electrical flips the tier; an explicit downgrade sticks."""
    # fidelity="electrical" without an electrical block is a core
    # validation error.
    with pytest.raises(ValueError, match="electrical"):
        PowerSubsystem(
            solar_array=_solar_array(),
            battery=_battery(),
            loads=_loads(),
            fidelity="electrical",
        ).to_native()

    # Default tier is the bit-frozen energy balance.
    plain = PowerSubsystem(
        solar_array=_solar_array(), battery=_battery(), loads=_loads()
    ).to_native()
    assert plain.fidelity == "energy_balance"

    # Attaching the electrical block flips the fidelity getter.
    electrical = PowerSubsystem(
        solar_array=_solar_array(),
        battery=_battery(),
        loads=_loads(),
        electrical=_electrical(),
    ).to_native()
    assert electrical.fidelity == "electrical"

    # An explicit energy_balance downgrade sticks (the data is carried,
    # the tier ignores it).
    downgraded = PowerSubsystem(
        solar_array=_solar_array(),
        battery=_battery(),
        loads=_loads(),
        electrical=_electrical(),
        fidelity="energy_balance",
    ).to_native()
    assert downgraded.fidelity == "energy_balance"
