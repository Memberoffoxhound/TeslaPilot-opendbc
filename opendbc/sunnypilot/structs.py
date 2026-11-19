# Ported from sunnypilot, see LICENSE.sunnypilot.
from dataclasses import dataclass, field
from enum import StrEnum


@dataclass
class CarParamsSP:
  flags: int = 0        # car specific quirks
  safetyParam: int = 0  # panda safety flags (param_sp)


class MadsState(StrEnum):
  disabled = "disabled"
  paused = "paused"
  enabled = "enabled"
  softDisabling = "softDisabling"
  overriding = "overriding"


@dataclass
class ModularAssistiveDrivingSystem:
  state: MadsState = MadsState.disabled
  enabled: bool = False
  active: bool = False
  available: bool = False


@dataclass
class CarControlSP:
  mads: ModularAssistiveDrivingSystem = field(default_factory=ModularAssistiveDrivingSystem)
