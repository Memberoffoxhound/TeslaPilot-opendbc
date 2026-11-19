# Ported from sunnypilot, see LICENSE.sunnypilot.
from opendbc.car import Bus, structs
from opendbc.car.subaru.values import SubaruFlags
from opendbc.sunnypilot.mads_base import MadsCarStateBase

ButtonType = structs.CarState.ButtonEvent.Type


class MadsCarState(MadsCarStateBase):
  @staticmethod
  def create_lkas_button_events(cur_btn: int, prev_btn: int, buttons_dict) -> list[structs.CarState.ButtonEvent]:
    events: list[structs.CarState.ButtonEvent] = []
    if cur_btn == prev_btn:
      return events

    state_changes = [
      prev_btn != cur_btn and cur_btn != 2 and not (prev_btn == 2 and cur_btn == 1),
      prev_btn != cur_btn and cur_btn == 2 and cur_btn != 1,
    ]
    for pressed in state_changes:
      if pressed:
        events.append(structs.CarState.ButtonEvent(pressed=pressed, type=buttons_dict.get(cur_btn, ButtonType.unknown)))
    return events

  def update_mads(self, ret, can_parsers) -> None:
    self.prev_lkas_button = self.lkas_button
    if not self.CP.flags & SubaruFlags.PREGLOBAL:
      self.lkas_button = can_parsers[Bus.cam].vl["ES_LKAS_State"]["LKAS_Dash_State"]
    ret.buttonEvents = [*ret.buttonEvents, *self.create_lkas_button_events(self.lkas_button, self.prev_lkas_button, {1: ButtonType.lkas})]
