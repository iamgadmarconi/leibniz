"""Shared server dependencies - singletons available to all route modules."""

from .state import SimulationState

state = SimulationState()
