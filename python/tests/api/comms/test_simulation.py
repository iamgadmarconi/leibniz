"""Retirement tests for the old comms data-flow simulation facade."""

import leibniz._native as _native
from leibniz.api import CommsAnalyzer


def test_comms_analyzer_no_longer_exposes_data_flow_simulation() -> None:
    assert not hasattr(CommsAnalyzer, "simulate")
    assert not hasattr(_native, "simulate_comms")
    assert not hasattr(_native, "CommsSimulationResult")
