#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

import opendbc.safety.tests.common as common
from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_chrysler as t


def _bit_msg(addr, bit, on):
  dat = bytearray(8)
  if on:
    dat[bit // 8] |= 1 << (bit % 8)
  return common.make_msg(0, addr, 8, bytes(dat))


class ChryslerMadsMixin(MadsRxChecksMixin):
  # MADS button and main cruise, ported from sunnypilot, see LICENSE.sunnypilot
  MADS_LOW_RATE_LAG_US = {5: 10000000}  # 1 Hz button check

  def _acc_state_msg(self, enabled):
    return self.packer.make_can_msg_safety("DAS_3", self.DAS_BUS, {"ACC_AVAILABLE": enabled})


class TestChryslerMadsSafety(ChryslerMadsMixin, t.TestChryslerSafety):
  # LKAS heartbit 0x2D9 stays stock until its car controller side is ported
  def test_lkas_heartbit_passthrough(self):
    for mads in (False, True):
      with self.subTest(mads=mads):
        self.safety.set_mads_params(mads, False, False)
        self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
        self.assertEqual(mads, self.safety.get_enable_mads())
        self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x2D9))
        self.assertFalse(self._tx(common.make_msg(0, 0x2D9, 5)))

  def _lkas_button_msg(self, enabled):
    return _bit_msg(0x330, 53, enabled)


class TestChryslerRamDTMadsSafety(ChryslerMadsMixin, t.TestChryslerRamDTSafety):
  def _lkas_button_msg(self, enabled):
    return _bit_msg(0x28A, 57, enabled)


class TestChryslerRamHDMadsSafety(ChryslerMadsMixin, t.TestChryslerRamHDSafety):
  def _lkas_button_msg(self, enabled):
    return _bit_msg(0x28A, 57, enabled)


if __name__ == "__main__":
  unittest.main()
