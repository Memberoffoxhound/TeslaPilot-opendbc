# Ported from sunnypilot, see LICENSE.sunnypilot.
from opendbc.car import Bus, structs
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.mads_base import MadsCarStateBase
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type


class MadsCarState(MadsCarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.main_cruise_enabled = False

  # openpilot long: main cruise follows the main button, as panda does
  def get_main_cruise(self, ret) -> bool:
    if self.CP_SP.flags & HyundaiFlagsSP.LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE:
      if any(be.type == ButtonType.mainCruise and be.pressed for be in ret.buttonEvents):
        self.main_cruise_enabled = not self.main_cruise_enabled
    else:
      self.main_cruise_enabled = True
    return self.main_cruise_enabled if ret.cruiseState.available else False

  def update_mads(self, ret, can_parsers) -> None:
    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = self.get_main_cruise(ret)
    elif self.CP.flags & HyundaiFlags.CANFD:
      cp = can_parsers[Bus.cam] if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else can_parsers[Bus.pt]
      ret.cruiseState.available = cp.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
