#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.car.nissan.values import NissanSafetyFlags
from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_nissan as t


class TestNissanMadsSafety(MadsRxChecksMixin, t.TestNissanSafety):
  # MADS main cruise state, ported from sunnypilot, see LICENSE.sunnypilot
  ACC_MAIN_BUS = 1

  def _acc_state_msg(self, main_on):
    return self.packer.make_can_msg_safety("PRO_PILOT", self.ACC_MAIN_BUS, {"CRUISE_ON": main_on})


class TestNissanMadsSafetyAltEpsBus(TestNissanMadsSafety):
  SAFETY_PARAM = NissanSafetyFlags.ALT_EPS_BUS
  EPS_BUS = 1
  CRUISE_BUS = 1
  ACC_MAIN_BUS = 2


if __name__ == "__main__":
  unittest.main()
