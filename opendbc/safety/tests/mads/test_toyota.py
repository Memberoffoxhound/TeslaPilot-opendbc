#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_toyota as t


class ToyotaMadsMixin(MadsRxChecksMixin):
  def _acc_state_msg(self, enabled):
    return self.packer.make_can_msg_safety("PCM_CRUISE_2", 0, {"MAIN_ON": enabled})


class TestToyotaMadsSafety(ToyotaMadsMixin, t.TestToyotaSafetyTorque):
  pass


class TestToyotaMadsSafetyAngle(ToyotaMadsMixin, t.TestToyotaSafetyAngle):
  pass


class TestToyotaMadsAltBrakeSafety(ToyotaMadsMixin, t.TestToyotaAltBrakeSafety):
  pass


class TestToyotaMadsSecOcSafety(ToyotaMadsMixin, t.TestToyotaSecOcSafety):
  pass


if __name__ == "__main__":
  unittest.main()
