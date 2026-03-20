from typing import Optional

from enum import Enum

from ..base import LeibnizBaseModel
from ..models.epoch import EpochWithFrame
from ..models.state import DeltaV
from ..specs.events import EventTriggerSpec


class BurnType(str, Enum):
    IMPULSIVE = "impulsive"
    CONTINUOUS = "continuous"

class BaseBurnSpec(LeibnizBaseModel):
    type: BurnType
    epoch_with_frame: Optional[EpochWithFrame] = None
    trigger: Optional[EventTriggerSpec] = None
    frame_origin_body: Optional[str] = None


class ImpulsiveBurnSpec(BaseBurnSpec):
    type: BurnType = BurnType.IMPULSIVE
    delta_v: DeltaV


class ContinuousBurnSpec(BaseBurnSpec):
    # TODO: Reserved for future use
    type: BurnType = BurnType.CONTINUOUS
    duration: float
    delta_v: DeltaV
    