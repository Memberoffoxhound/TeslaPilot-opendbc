# Ported from sunnypilot, see LICENSE.sunnypilot.
from opendbc.can import CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.tesla.values import CANBUS
from opendbc.sunnypilot.mads_base import MadsCarStateBase
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type
FINGER_FLAGS = {TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER: 3, TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER: 4,
                TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER: 5}


class MadsCarState(MadsCarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.active_touch_points = 0
    self.finger_count = next((n for flag, n in FINGER_FLAGS.items() if CP_SP.flags & flag), None)

  @staticmethod
  def get_parsers(CP, CP_SP):
    if CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      return {Bus.adas: CANParser("tesla_model3_vehicle", [], CANBUS.vehicle)}
    return {}

  # screen touch with the chosen finger count acts as the MADS button
  def update_mads(self, ret, can_parsers) -> None:
    if Bus.adas not in can_parsers or self.finger_count is None:
      return
    prev = self.active_touch_points
    self.active_touch_points = int(can_parsers[Bus.adas].vl["UI_status2"]["UI_activeTouchPoints"])
    ret.buttonEvents = [*ret.buttonEvents, *create_button_events(self.active_touch_points, prev, {self.finger_count: ButtonType.lkas})]
