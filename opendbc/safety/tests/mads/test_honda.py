#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.safety.tests.mads_common import MadsLateralSteerMixin, MadsSafetyTestBase
import opendbc.safety.tests.test_honda as t


class HondaMadsMixin(MadsLateralSteerMixin, MadsSafetyTestBase):
  # MADS button, ported from sunnypilot, see LICENSE.sunnypilot
  cnt_mads_button = 0

  def _lkas_button_msg(self, lkas_button=False, setting_btn=0):
    values = {"CRUISE_SETTING": 1 if lkas_button else setting_btn, "COUNTER": self.cnt_mads_button % 4}
    self.__class__.cnt_mads_button += 1
    return self.packer.make_can_msg_safety("SCM_BUTTONS", self.PT_BUS, values)

  def test_enable_control_allowed_with_mads_button(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        self._rx(self._lkas_button_msg(False, 0))
        self.assertEqual(0, self.safety.get_mads_button_press())
        self.assertFalse(self.safety.get_controls_allowed_lateral())

        self._rx(self._lkas_button_msg(False, 1))
        self.assertEqual(1, self.safety.get_mads_button_press())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        self._rx(self._lkas_button_msg(False, 0))
        self.assertEqual(0, self.safety.get_mads_button_press())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        # other settings leave the button state alone
        for invalid_setting in (2, 3):
          self._rx(self._lkas_button_msg(False, invalid_setting))
          self.assertEqual(0, self.safety.get_mads_button_press())
          self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        self._rx(self._lkas_button_msg(False, 1))
        self.assertEqual(1, self.safety.get_mads_button_press())
        self._rx(self._lkas_button_msg(False, 0))
        self.assertEqual(0, self.safety.get_mads_button_press())

  def test_steer_allowed_with_lateral_only(self):
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(True)
    self.assertTrue(self._tx(self._send_steer_msg(0x1000)))
    self.safety.set_controls_allowed_lateral(False)
    self.assertFalse(self._tx(self._send_steer_msg(0x1000)))

  def test_tx_hook_on_wrong_safety_mode(self):
    # run comma's check on a comma-class view of this test, so its per-class exceptions apply
    base = next(c for c in type(self).__mro__ if 'Mads' not in c.__name__)
    view = base.__new__(base)
    view.__dict__.update(self.__dict__)
    base.test_tx_hook_on_wrong_safety_mode(view)


class TestHondaNidecPcmSafetyMads(HondaMadsMixin, t.TestHondaNidecPcmSafety):
  pass


class TestHondaNidecPcmAltSafetyMads(HondaMadsMixin, t.TestHondaNidecPcmAltSafety):
  pass


class TestHondaBoschSafetyMads(HondaMadsMixin, t.TestHondaBoschSafety):
  pass


class TestHondaBoschAltBrakeSafetyMads(HondaMadsMixin, t.TestHondaBoschAltBrakeSafety):
  pass


class TestHondaBoschLongSafetyMads(HondaMadsMixin, t.TestHondaBoschLongSafety):
  pass


class TestHondaBoschRadarlessSafetyMads(HondaMadsMixin, t.TestHondaBoschRadarlessSafety):
  pass


class TestHondaBoschRadarlessAltBrakeSafetyMads(HondaMadsMixin, t.TestHondaBoschRadarlessAltBrakeSafety):
  pass


class TestHondaBoschRadarlessLongSafetyMads(HondaMadsMixin, t.TestHondaBoschRadarlessLongSafety):
  pass


class TestHondaBoschCANFDSafetyMads(HondaMadsMixin, t.TestHondaBoschCANFDSafety):
  pass


class TestHondaBoschCANFDAltBrakeSafetyMads(HondaMadsMixin, t.TestHondaBoschCANFDAltBrakeSafety):
  pass


if __name__ == "__main__":
  unittest.main()
