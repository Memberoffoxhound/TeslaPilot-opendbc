#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_ford as t


class TestFordMadsSafety(MadsRxChecksMixin, t.TestFordCANFDStockSafety):
  def _lkas_button_msg(self, enabled):
    return self.packer.make_can_msg_safety("Steering_Data_FD1", 0, {"TjaButtnOnOffPress": 1 if enabled else 0})

  def _acc_state_msg(self, enabled):
    return self.packer.make_can_msg_safety("EngBrakeData", 0, {"CcStat_D_Actl": 3 if enabled else 0})


if __name__ == "__main__":
  unittest.main()
