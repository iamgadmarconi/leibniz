"""Power analysis python surface (P8).

Exports :class:`PowerAnalyzer` plus the power spec dataclasses (each
lowering to its ``leibniz._native`` DTO via ``to_native()``).
``AttitudeTelemetry`` is re-exported from ``api/comms`` — its single
python home.

Simulation execution is owned by ``Simulation.run()`` /
``run_simulation()``; power consumes those trajectories as an analysis
layer.
"""

from .analyzer import PowerAnalyzer
from .specs import (
    ArrayCircuit,
    ArrayDegradation,
    ArrayThermal,
    AttitudeTelemetry,
    BaseLoad,
    Battery,
    BatteryCell,
    BatteryDegradation,
    BatteryPack,
    CommsTransmitLoad,
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    Panel,
    PanelArray,
    PayloadDutyLoad,
    PowerDegradation,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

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
    "PowerAnalyzer",
    "PowerDegradation",
    "PowerSubsystem",
    "SolarArray",
    "SolarCell",
]
