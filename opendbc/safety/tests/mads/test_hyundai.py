#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.safety.tests.mads_common import MadsRxChecksMixin
import opendbc.safety.tests.test_hyundai as t


class HyundaiLongMadsMixin:
  # MADS main cruise toggle and desync, ported from sunnypilot, see LICENSE.sunnypilot
  LONG_MAIN_CRUISE_TOGGLEABLE = 2

  def _main_cruise_button_msg(self, enabled):
    return self._button_msg(0, enabled)

  def _tx_acc_state_msg(self, enable):
    raise NotImplementedError

  def _set_toggleable(self, toggleable, enable_mads):
    mode, param = self.safety.get_current_safety_mode(), self.safety.get_current_safety_param()
    flag = self.LONG_MAIN_CRUISE_TOGGLEABLE if toggleable else 0
    self.safety.set_current_safety_param_sp(self.MADS_PARAM_SP | flag)
    self.safety.set_mads_params(enable_mads, False, False)
    self.safety.set_safety_hooks(mode, param)

  def test_main_cruise_button(self):
    for enable_mads in (True, False):
      for toggleable in (True, False):
        with self.subTest(enable_mads=enable_mads, toggleable=toggleable):
          self._set_toggleable(toggleable, enable_mads)
          self.assertFalse(self.safety.get_acc_main_on())

          self._rx(self._main_cruise_button_msg(0))
          self._rx(self._main_cruise_button_msg(1))
          self.assertEqual(enable_mads and toggleable, self.safety.get_controls_allowed_lateral())

          self._rx(self._main_cruise_button_msg(0))
          self.assertEqual(enable_mads and toggleable, self.safety.get_controls_allowed_lateral())

          self._rx(self._main_cruise_button_msg(1))
          self.assertFalse(self.safety.get_controls_allowed_lateral())

          for _ in range(10):
            self._rx(self._main_cruise_button_msg(1))
            self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_acc_main_sync_mismatches_reset(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self._set_toggleable(True, enable_mads)

        self._rx(self._main_cruise_button_msg(0))
        self.assertFalse(self.safety.get_acc_main_on())

        self._rx(self._main_cruise_button_msg(1))
        self._rx(self._main_cruise_button_msg(0))
        self._tx(self._tx_acc_state_msg(False))
        self.assertTrue(self.safety.get_acc_main_on())
        self.assertEqual(1, self.safety.get_hyundai_acc_main_on_mismatches())

        # falling edge of acc_main_on clears it
        self._rx(self._main_cruise_button_msg(1))
        self._rx(self._main_cruise_button_msg(0))
        self._tx(self._tx_acc_state_msg(False))
        self.assertFalse(self.safety.get_acc_main_on())
        self.assertEqual(0, self.safety.get_hyundai_acc_main_on_mismatches())

  def test_acc_main_sync_mismatch_counter(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self._set_toggleable(True, enable_mads)
        self.safety.set_controls_allowed_lateral(True)

        self._rx(self._main_cruise_button_msg(0))
        self._tx(self._tx_acc_state_msg(False))
        self.assertEqual(0, self.safety.get_hyundai_acc_main_on_mismatches())

        self._rx(self._main_cruise_button_msg(1))
        self._rx(self._main_cruise_button_msg(0))
        self._tx(self._tx_acc_state_msg(False))
        self.assertTrue(self.safety.get_acc_main_on())
        self.assertEqual(1, self.safety.get_hyundai_acc_main_on_mismatches())

        self._tx(self._tx_acc_state_msg(False))
        self.assertTrue(self.safety.get_acc_main_on())
        self.assertEqual(2, self.safety.get_hyundai_acc_main_on_mismatches())

        # third mismatch disengages
        self._tx(self._tx_acc_state_msg(False))
        self.assertFalse(self.safety.get_acc_main_on())
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._tx(self._tx_acc_state_msg(False))
        self.assertEqual(0, self.safety.get_hyundai_acc_main_on_mismatches())

  def test_acc_main_sync_mismatch_recovery(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self._set_toggleable(True, enable_mads)

        self._rx(self._main_cruise_button_msg(1))
        self._rx(self._main_cruise_button_msg(0))
        self._tx(self._tx_acc_state_msg(False))
        self.assertEqual(1, self.safety.get_hyundai_acc_main_on_mismatches())

        self._tx(self._tx_acc_state_msg(True))
        self.assertEqual(0, self.safety.get_hyundai_acc_main_on_mismatches())


class HyundaiMadsMixin(MadsRxChecksMixin):
  # MADS main cruise and LDA button, ported from sunnypilot, see LICENSE.sunnypilot
  HAS_LDA_BUTTON = 4
  MADS_PARAM_SP = HAS_LDA_BUTTON

  def _acc_state_msg(self, enable):
    return self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": enable})

  def _lkas_button_msg(self, enabled):
    if not self.MADS_PARAM_SP & self.HAS_LDA_BUTTON:
      raise NotImplementedError
    return self.packer.make_can_msg_safety("BCM_PO_11", 0, {"LDA_BTN": enabled})

  def test_lda_button_needs_param(self):
    for has_lda in (True, False):
      with self.subTest(has_lda=has_lda):
        self.safety.set_current_safety_param_sp(self.HAS_LDA_BUTTON if has_lda else 0)
        self.safety.set_mads_params(True, False, False)
        self._reset_hooks_raw()
        lda_checked = self.safety.get_rx_checks_len()
        self.safety.set_current_safety_param_sp(0)
        self._reset_hooks_raw()
        self.assertEqual(has_lda, lda_checked > self.safety.get_rx_checks_len())


class TestHyundaiMadsSafety(HyundaiMadsMixin, t.TestHyundaiSafety):
  pass


class TestHyundaiMadsSafetyCameraSCC(HyundaiMadsMixin, t.TestHyundaiSafetyCameraSCC):
  pass


class TestHyundaiMadsSafetyFCEV(HyundaiMadsMixin, t.TestHyundaiSafetyFCEV):
  pass


class TestHyundaiLegacyMadsSafety(HyundaiMadsMixin, t.TestHyundaiLegacySafety):
  MADS_PARAM_SP = 0

  def test_lda_button_needs_param(self):
    pass


class HyundaiLongMadsSafetyMixin(HyundaiLongMadsMixin, HyundaiMadsMixin):
  # main cruise comes from the button, not SCC11
  def _acc_state_msg(self, enable):
    raise NotImplementedError

  def _tx_acc_state_msg(self, enable):
    return self.packer.make_can_msg_safety("SCC11", 0, {"MainMode_ACC": enable})

  def test_scc11_ignored(self):
    for main_on in (True, False):
      self._rx(self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": main_on}))
      self.assertFalse(self.safety.get_acc_main_on())


class TestHyundaiLongitudinalMadsSafety(HyundaiLongMadsSafetyMixin, t.TestHyundaiLongitudinalSafety):
  pass


class TestHyundaiLongitudinalMadsSafetyCameraSCC(HyundaiLongMadsSafetyMixin, t.TestHyundaiLongitudinalSafetyCameraSCC):
  pass


class TestHyundaiFCEVLongMadsSafety(HyundaiLongMadsSafetyMixin, t.TestHyundaiSafetyFCEVLong):
  pass


if __name__ == "__main__":
  unittest.main()
