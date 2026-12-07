#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety.tests.mads_common import MadsRxChecksMixin
from opendbc.safety.tests.mads.test_hyundai import HyundaiLongMadsMixin
import opendbc.safety.tests.test_hyundai_canfd as t

ICE = {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": 0}
CAM_EV = {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC}


class CanfdMadsMixin(MadsRxChecksMixin):
  def _lkas_button_msg(self, enabled):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.PT_BUS, {"LDA_BTN": enabled})

  def _acc_state_msg(self, enabled):
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"MainMode_ACC": enabled})

  def test_mads_rx_checks_only_with_mads(self):
    # CAN FD MADS reads messages comma already checks, so the rx set never changes
    for enabled in (True, False):
      self.safety.set_mads_params(enabled, False, False)
      self._reset_hooks_raw()
      if enabled:
        mads_len = self.safety.get_rx_checks_len()
    self.assertEqual(mads_len, self.safety.get_rx_checks_len())


class CanfdAltButtonsMadsMixin(CanfdMadsMixin):
  def _lkas_button_msg(self, enabled):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, {"LDA_BTN": enabled})


class CanfdLongMadsMixin(HyundaiLongMadsMixin, CanfdMadsMixin):
  # main cruise comes from the button, not SCC_CONTROL
  TX_ACC_BUS = 0

  def _acc_state_msg(self, enabled):
    raise NotImplementedError

  def _tx_acc_state_msg(self, enable):
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.TX_ACC_BUS, {"MainMode_ACC": enable})


class TestHyundaiCanfdMadsLFASteering(CanfdMadsMixin, t.TestHyundaiCanfdLFASteeringBase):
  GAS_MSG, SCC_BUS, EXTRA_SAFETY_PARAM = ICE.values()


class TestHyundaiCanfdMadsLFASteeringCamEV(CanfdMadsMixin, t.TestHyundaiCanfdLFASteeringBase):
  GAS_MSG, SCC_BUS, EXTRA_SAFETY_PARAM = CAM_EV.values()


class TestHyundaiCanfdMadsLFASteeringAltButtons(CanfdAltButtonsMadsMixin, t.TestHyundaiCanfdLFASteeringAltButtonsBase):
  GAS_MSG, SCC_BUS, EXTRA_SAFETY_PARAM = ICE.values()


class TestHyundaiCanfdMadsLKASteeringEV(CanfdMadsMixin, t.TestHyundaiCanfdLKASteeringEV):
  pass


class TestHyundaiCanfdMadsLKASteeringAltEV(CanfdMadsMixin, t.TestHyundaiCanfdLKASteeringAltEV):
  pass


class TestHyundaiCanfdMadsLKASteeringLongEV(CanfdLongMadsMixin, t.TestHyundaiCanfdLKASteeringLongEV):
  TX_ACC_BUS = 1


class TestHyundaiCanfdMadsLFASteeringLong(CanfdLongMadsMixin, t.TestHyundaiCanfdLFASteeringLongBase):
  GAS_MSG, SCC_BUS, EXTRA_SAFETY_PARAM = ICE.values()


if __name__ == "__main__":
  unittest.main()
