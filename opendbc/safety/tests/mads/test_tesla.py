#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import CANBUS
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.sunnypilot.car.tesla.values import TeslaSafetyFlagsSP
import opendbc.safety.tests.test_tesla as t


class TestTeslaVehicleBusSafety(t.TestTeslaStockSafety):
  # MADS screen button, ported from sunnypilot, see LICENSE.sunnypilot

  def setUp(self):
    super().setUp()
    self.packer_vehicle = CANPackerSafety("tesla_model3_vehicle")
    self._set_mads_screen_button_config(TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER)

  def _lkas_button_msg(self, enabled):
    return self._touch_points_msg(3 if enabled else 0)

  def _reset_safety_hooks(self):
    self.safety.set_current_safety_param_sp(self.param_sp)
    self.safety.set_mads_params(True, False, False)
    super()._reset_safety_hooks()

  def test_rx_lagging(self):
    # the 2 Hz screen button check lags after 10 missed messages (5 s), the rest after 1 s
    n = self.safety.get_rx_checks_len()
    for stale in range(n):
      lag_us = 5000000 if stale == n - 1 else 1000000
      for age, allowed in ((lag_us, True), (lag_us + 1, False)):
        with self.subTest(stale=stale, age=age):
          self._reset_safety_hooks()
          self.safety.set_timer(2 * lag_us)
          self.safety.set_rx_checks_received(stale, age)
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick()
          self.assertEqual(allowed, self.safety.get_controls_allowed())

  def _touch_points_msg(self, touch_points):
    return self.packer_vehicle.make_can_msg_safety("UI_status2", CANBUS.vehicle, {"UI_activeTouchPoints": touch_points})

  def _set_mads_screen_button_config(self, finger_flag):
    param_sp = TeslaSafetyFlagsSP.HAS_VEHICLE_BUS
    if finger_flag is not None:
      param_sp |= finger_flag
    self.param_sp = param_sp
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_mads_params(True, False, False)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    self.safety.init_tests()

  def test_mads_screen_button_finger_count_match(self):
    configs = [
      (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER, 3),
      (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER, 4),
      (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, 5),
    ]
    for config_flag, config_count in configs:
      for actual in (0, 3, 4, 5):
        with self.subTest(configured=config_count, actual=actual):
          self._set_mads_screen_button_config(config_flag)
          self._rx(self._touch_points_msg(actual))
          self.assertEqual(1 if actual == config_count else 0, self.safety.get_mads_button_press())

  def test_mads_screen_button_disabled(self):
    self._set_mads_screen_button_config(None)
    for actual in (0, 3, 4, 5):
      with self.subTest(actual=actual):
        self._rx(self._touch_points_msg(actual))
        self.assertEqual(-1, self.safety.get_mads_button_press())

  def test_vehicle_bus_rx_check_only_with_mads(self):
    for enabled in (True, False):
      with self.subTest(enabled=enabled):
        self.safety.set_current_safety_param_sp(TeslaSafetyFlagsSP.HAS_VEHICLE_BUS)
        self.safety.set_mads_params(enabled, False, False)
        self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
        self.assertEqual(self.safety.get_rx_checks_len(), 10 if enabled else 9)


if __name__ == "__main__":
  unittest.main()
