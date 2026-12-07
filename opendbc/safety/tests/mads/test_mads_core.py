#!/usr/bin/env python3
# MADS checks on the safety core, not tied to a brand
import importlib
import inspect
import os
import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests import common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.mads_common import MadsSafetyTestBase

# the only rx checks allowed under 10 Hz: MADS-only button msgs (Chrysler 0x28A/0x330, Tesla UI_status2 0x3DF)
EXEMPT_ADDRS = {0x28A, 0x330, 0x3DF}


def comma_safety_configs():
  pairs = set()
  tests_dir = os.path.join(os.path.dirname(libsafety_py.__file__), "..")
  for f in sorted(os.listdir(tests_dir)):
    if f.startswith("test_") and f.endswith(".py"):
      m = importlib.import_module("opendbc.safety.tests." + f[:-3])
      for c in vars(m).values():
        if isinstance(c, type) and issubclass(c, common.SafetyTest) and getattr(c, "SAFETY_MODEL", None) is not None:
          pairs.add((int(c.SAFETY_MODEL), c.SAFETY_PARAM if isinstance(c.SAFETY_PARAM, int) else 0))
  return sorted(pairs)


class TestMadsSafetyCore(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, 0)
    self.safety.init_tests()
    self.safety.set_mads_params(True, False, False)
    self.safety.set_timer(10_000_000)

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_mads_params(False, False, False)

  def _engaged(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_controls_allowed_lateral(True)

  # a low rate check lags after 1 s like comma's, ending lateral as well as controls_allowed
  def test_low_rate_rx_check_blocks_lateral(self):
    self._engaged()
    self.assertFalse(self.safety.tick_with_low_rate_rx_check(False, 1_000_000))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    for _ in range(3):
      self._engaged()
      self.assertTrue(self.safety.tick_with_low_rate_rx_check(False, 1_000_001))
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertFalse(self.safety.get_controls_allowed_lateral())

  # an exempt 2 Hz MADS button check lags after 10 missed msgs
  def test_exempt_low_rate_rx_check(self):
    self._engaged()
    self.assertFalse(self.safety.tick_with_low_rate_rx_check(True, 5_000_000))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.tick_with_low_rate_rx_check(True, 5_000_001))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  # ignore_frequency_check stays pinned to the MADS button msgs, and only with MADS on
  def test_frequency_exemption_only_on_mads_buttons(self):
    for mode, param in comma_safety_configs():
      for mads, param_sp in ((False, 0), (True, 0), (True, 0xFFFF)):
        with self.subTest(mode=mode, param=param, mads=mads, param_sp=param_sp):
          self.safety.set_current_safety_param_sp(param_sp)
          self.safety.set_mads_params(mads, False, False)
          self.safety.set_safety_hooks(mode, param)
          for i in range(self.safety.get_rx_checks_len()):
            exempt = self.safety.get_rx_check_ignore_frequency(i)
            low_rate = self.safety.get_rx_check_frequency(i) < 10
            self.assertEqual(exempt, low_rate)
            if exempt:
              self.assertTrue(mads)
              self.assertIn(self.safety.get_rx_check_addr(i), EXEMPT_ADDRS)

  # end to end through safety_heartbeat_check: three missed MADS heartbeats end lateral
  def test_heartbeat_check_ends_lateral(self):
    self.safety.set_controls_allowed_lateral(True)
    self.safety.set_heartbeat_engaged_mads(False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_heartbeat_check_keeps_lateral(self):
    self.safety.set_controls_allowed_lateral(True)
    self.safety.set_heartbeat_engaged_mads(True)
    for _ in range(5):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_no_reengage_after_brake_with_pending_request(self):
    # request left set while engaged must not re-enable after a brake disengage
    self.safety.set_mads_params(True, True, False)
    self.safety.set_controls_allowed_lateral(True)
    self.safety.set_controls_requested_lateral(True)

    self.safety.tick_mads_state(False, True, False, True, False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_requested_lateral())

    self.safety.tick_mads_state(False, True, False, False, False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_no_reengage_same_cycle_brake(self):
    # a request and a brake in the same tick must not enable lateral
    self.safety.set_mads_params(True, True, False)
    self.safety.set_controls_allowed_lateral(False)
    self.safety.set_controls_requested_lateral(False)

    self.safety.tick_mads_state(False, True, False, True, False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())


def _comma_car_safety_classes():
  tests_dir = os.path.join(os.path.dirname(libsafety_py.__file__), "..")
  out = []
  for f in sorted(os.listdir(tests_dir)):
    if f.startswith("test_") and f.endswith(".py"):
      m = importlib.import_module("opendbc.safety.tests." + f[:-3])
      for c in vars(m).values():
        if isinstance(c, type) and issubclass(c, common.CarSafetyTest) and c is not common.CarSafetyTest \
            and getattr(c, "SAFETY_MODEL", None) is not None:
          out.append(c)
  return out


def _explicit_mads_comma_bases():
  bases = set()
  mads_dir = os.path.join(os.path.dirname(libsafety_py.__file__), "..", "mads")
  for f in sorted(os.listdir(mads_dir)):
    if f.startswith("test_") and f.endswith(".py") and f != os.path.basename(__file__):
      m = importlib.import_module("opendbc.safety.tests.mads." + f[:-3])
      for c in vars(m).values():
        if isinstance(c, type) and issubclass(c, MadsSafetyTestBase):
          for b in c.__mro__:
            if b.__module__.startswith("opendbc.safety.tests.test_") and issubclass(b, common.CarSafetyTest):
              bases.add(b)
              break
  return bases


# MADS tests for comma CarSafetyTest classes that have no explicit MADS subclass
def _self_skips(cls):
  # comma templates skip themselves by name; a TestMads_ prefix would bypass that
  fn = getattr(cls, "setUpClass", None)
  if fn is None:
    return False
  try:
    src = inspect.getsource(fn)
  except OSError:
    return False
  return "SkipTest" in src and (f'"{cls.__name__}"' in src or f"'{cls.__name__}'" in src)


_used = set()
_covered = _explicit_mads_comma_bases()
for _cls in _comma_car_safety_classes():
  if _cls in _covered or _self_skips(_cls):
    continue
  name = "TestMads_" + "".join(ch if (ch.isalnum() or ch == "_") else "_" for ch in _cls.__name__)
  while name in _used:
    name += "_"
  _used.add(name)
  # keep the car's setup and helpers, but do not rerun its comma tests
  ns = {n: None for n in dir(_cls) if n.startswith("test_") and not hasattr(MadsSafetyTestBase, n)}
  globals()[name] = type(name, (MadsSafetyTestBase, _cls), ns)


if __name__ == "__main__":
  unittest.main()
