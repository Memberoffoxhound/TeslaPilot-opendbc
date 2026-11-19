#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_subaru as t


class SubaruMadsMixin(MadsRxChecksMixin):
  # MADS button and main cruise, ported from sunnypilot, see LICENSE.sunnypilot

  def _acc_state_msg(self, enabled):
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, {"Cruise_On": enabled})

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    return self.packer.make_can_msg_safety("ES_LKAS_State", t.SUBARU_CAM_BUS, {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud})

  def test_enable_control_allowed_with_mads_button(self):
    for enable_mads in (True, False):
      for mads_button_press in range(4):
        with self.subTest(enable_mads=enable_mads, button_state=mads_button_press):
          self._reset_safety_hooks()
          self.safety.set_mads_params(enable_mads, False, False)
          self._rx(self._lkas_button_msg(False, mads_button_press))
          self.assertEqual(enable_mads and mads_button_press in range(1, 4), self.safety.get_controls_allowed_lateral())


class TestSubaruGen1MadsSafety(SubaruMadsMixin, t.TestSubaruGen1TorqueStockLongitudinalSafety):
  pass


class TestSubaruGen2MadsSafety(SubaruMadsMixin, t.TestSubaruGen2TorqueStockLongitudinalSafety):
  pass


if __name__ == "__main__":
  unittest.main()
