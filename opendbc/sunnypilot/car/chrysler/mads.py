# Ported from sunnypilot, see LICENSE.sunnypilot.
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.chrysler.values import RAM_CARS
from opendbc.sunnypilot.mads_base import MadsCarStateBase

ButtonType = structs.CarState.ButtonEvent.Type


class MadsCarState(MadsCarStateBase):
  def update_mads(self, ret, can_parsers) -> None:
    cp = can_parsers[Bus.pt]
    self.prev_lkas_button = self.lkas_button
    if self.CP.carFingerprint in RAM_CARS:
      self.lkas_button = cp.vl["Center_Stack_2"]["LKAS_Button"]
    else:
      self.lkas_button = cp.vl["TRACTION_BUTTON"]["TOGGLE_LKAS"]
    ret.buttonEvents = [*ret.buttonEvents, *create_button_events(self.lkas_button, self.prev_lkas_button, {1: ButtonType.lkas})]
