from __future__ import annotations

from typing import Optional

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .frames import ReferenceFrame


class Trajectory(LeibnizBaseModel):
    """Time-ordered sequence of states from a propagation.

    This is a **serialization DTO** used by Lambert/MGA transfer models
    for JSON output.  For analysis and computation, use the native
    ``_native.Trajectory`` object via ``TrajectoryResult``.
    """

    times: list[float]
    states: list[list[float]]  # each entry is a 6-element state vector
    frame: ReferenceFrame = ReferenceFrame.J2000
    epoch_offset: Optional[Epoch] = None  # epoch corresponding to times[0]
    central_body: Optional[str] = None

    @classmethod
    def from_native(cls, native_traj) -> "Trajectory":
        """Create a Pydantic DTO from a native ``_native.Trajectory``."""
        times = native_traj.times
        states = native_traj.states
        return cls(
            times=times.tolist() if hasattr(times, "tolist") else list(times),
            states=states.tolist() if hasattr(states, "tolist") else list(states),
            epoch_offset=Epoch(value=native_traj.epoch_et) if native_traj.epoch_et is not None else None,
            central_body=native_traj.central_body,
        )
