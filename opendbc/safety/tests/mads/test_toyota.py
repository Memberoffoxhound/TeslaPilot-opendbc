#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_toyota as t


class TestToyotaMadsSafety(MadsRxChecksMixin, t.TestToyotaSafetyTorque):
  # MADS main cruise state, ported from sunnypilot, see LICENSE.sunnypilot

  def _acc_state_msg(self, enabled):
    return self.packer.make_can_msg_safety("PCM_CRUISE_2", 0, {"MAIN_ON": enabled})


if __name__ == "__main__":
  unittest.main()
