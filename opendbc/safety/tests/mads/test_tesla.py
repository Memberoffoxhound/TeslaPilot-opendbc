#!/usr/bin/env python3
# MADS variants of comma safety tests, ported from sunnypilot, see LICENSE.sunnypilot
import copy
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.tesla.values import CANBUS
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.mads_common import MadsLateralSteerMixin, MadsParamSpResetMixin, MadsSafetyTestBase, _nulled
from opendbc.sunnypilot.car.tesla.values import TeslaSafetyFlagsSP
import opendbc.safety.tests.test_tesla as t


class TestTeslaVehicleBusSafety(MadsLateralSteerMixin, MadsParamSpResetMixin, MadsSafetyTestBase, t.TestTeslaStockSafety):
  # MADS screen button, ported from sunnypilot, see LICENSE.sunnypilot
  MADS_BRAKE_FORCED = True

  def setUp(self):
    super().setUp()
    self.packer_vehicle = CANPackerSafety("tesla_model3_vehicle")
    # the screen button msg is in the vehicle DBC, so comma's RX tests can build it
    ui = self.packer_vehicle.dbc.addr_to_msg[0x3DF]
    dbc = copy.copy(self.packer.dbc)
    dbc.addr_to_msg = {**dbc.addr_to_msg, ui.address: ui}
    dbc.name_to_msg = {**dbc.name_to_msg, ui.name: ui}
    self.packer.dbc = dbc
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
    self.assertGreater(n, 0)
    for stale in range(n):
      lag_us = 5000000 if stale == n - 1 else 1000000
      for age, allowed in ((lag_us, True), (lag_us + 1, False)):
        with self.subTest(stale=stale, age=age):
          self._reset_safety_hooks()
          self.safety.set_timer(2 * lag_us)
          self.safety.set_rx_checks_received(stale, age)
          self.assertTrue(self.safety.safety_config_valid())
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


TestTeslaMadsStockSafety = type(
  "TestTeslaMadsStockSafety",
  (MadsParamSpResetMixin, MadsSafetyTestBase, t.TestTeslaStockSafety),
  {**_nulled(t.TestTeslaStockSafety), "MADS_BRAKE_FORCED": True},
)


class TestTeslaMadsLongitudinalSafety(MadsParamSpResetMixin, MadsSafetyTestBase, t.TestTeslaLongitudinalSafety):
  MADS_BRAKE_FORCED = True


class TestTeslaMadsCancelSafety(MadsParamSpResetMixin, t.TestTeslaStockSafety):
  # cruise cancel (stalkless scroll wheel) ends longitudinal only while MADS holds lateral
  def _di_state_msg(self, cruise_state):
    return self.packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": cruise_state})

  def _engage(self, enable_mads, disengage_on_brake):
    self.safety.set_mads_params(enable_mads, disengage_on_brake, False)
    self.safety.set_heartbeat_engaged_mads(True)
    self._rx(self._di_state_msg(1))
    self._rx(self._di_state_msg(2))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

  def test_cancel_keeps_lateral_with_mads(self):
    for cancel_state in (1, 0):  # STANDBY, UNAVAILABLE
      with self.subTest(cancel_state=cancel_state):
        self._engage(True, True)
        self._rx(self._di_state_msg(cancel_state))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_longitudinal_allowed())
        self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_cancel_ends_everything_without_mads(self):
    self._engage(False, False)
    self._rx(self._di_state_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_brake_ends_everything_with_mads(self):
    # Tesla is forced to disengage lateral on brake
    self._engage(True, True)
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_brake_ends_lateral_in_every_mode(self):
    # the panda forces disengage on Tesla, even if openpilot asks for keep or pause
    for disengage, pause in ((False, False), (False, True), (True, False)):
      with self.subTest(disengage=disengage, pause=pause):
        self._engage(True, disengage)
        self.safety.set_mads_params(True, disengage, pause)
        self.safety.set_controls_allowed_lateral(True)
        self._rx(self._user_brake_msg(True))
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        for _ in range(3):
          self._rx(self._user_brake_msg(False))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_forced_brake_mode_cleared_on_mode_change(self):
    self.assertTrue(self.safety.get_mads_force_disengage_on_brake())
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, 0)
    self.assertFalse(self.safety.get_mads_force_disengage_on_brake())


class TestTeslaMadsStockLkasSafety(MadsParamSpResetMixin, t.TestTeslaStockSafety):
  # a stock LKAS rising edge is only a takeover when openpilot holds nothing, lateral included
  def _lkas_cam(self):
    return self._angle_cmd_msg(0, state=self.steer_control_types['LANE_KEEP_ASSIST'], bus=2)

  def test_stock_lkas_ignored_while_lateral_only(self):
    self.safety.set_mads_params(True, True, False)
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(True)
    self.assertTrue(self._rx(self._lkas_cam()))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, state=True)))

  def test_stock_lkas_blocks_when_disengaged(self):
    self.safety.set_mads_params(True, True, False)
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(False)
    self.assertTrue(self._rx(self._lkas_cam()))
    self.safety.set_controls_allowed_lateral(True)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, state=True)))


def _corrupt(packer, name, values, byte):
  addr, dat, bus = packer.make_can_msg(name, 0, values)
  dat = bytearray(dat)
  dat[byte] ^= 0xFF
  return libsafety_py.make_CANPacket(addr, bus, bytes(dat))


class TestTeslaMadsInvalidRxSafety(MadsParamSpResetMixin, t.TestTeslaStockSafety):
  # a corrupt safety message ends MADS lateral like it ends controls_allowed
  def _lateral_only(self):
    self.safety.set_mads_params(True, True, False)
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(True)

  def test_bad_epas_status_drops_lateral(self):
    self._lateral_only()
    bad = _corrupt(self.packer, "EPAS3S_sysStatus", {"EPAS3S_eacStatus": 1}, 7)
    for _ in range(10):
      self.assertFalse(self._rx(bad))
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

  def test_bad_esp_status_with_brake_drops_lateral(self):
    self._lateral_only()
    bad = _corrupt(self.packer, "ESP_status", {"ESP_driverBrakeApply": 2}, 0)
    self.assertFalse(self._rx(bad))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

  def test_good_epas_status_keeps_lateral(self):
    self._lateral_only()
    self.assertTrue(self._rx(self._angle_meas_msg(0)))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

if __name__ == "__main__":
  unittest.main()
