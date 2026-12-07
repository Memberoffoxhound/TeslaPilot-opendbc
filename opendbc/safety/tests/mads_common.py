# Ported from sunnypilot, see LICENSE.sunnypilot.
from opendbc.testing import parameterized
import unittest

from opendbc.safety.tests.libsafety import libsafety_py

MADS_RX_INVALID = 128


class MadsSafetyTestBase:
  safety: libsafety_py.LibSafety

  def _lkas_button_msg(self, enabled):
    fn = getattr(super(), "_lkas_button_msg", None)
    if fn is None:
      raise NotImplementedError
    return fn(enabled)

  def _acc_state_msg(self, enabled):
    fn = getattr(super(), "_acc_state_msg", None)
    if fn is None:
      raise NotImplementedError
    return fn(enabled)

  def setUp(self):
    super().setUp()
    self.safety.set_controls_allowed(False)
    self.safety.set_mads_button_press(-1)
    self.safety.set_controls_allowed_lateral(False)
    self.safety.set_controls_requested_lateral(False)
    self.safety.set_acc_main_on(False)
    self.safety.set_mads_params(False, False, False)
    self.safety.set_heartbeat_engaged_mads(True)

  def tearDown(self):
    # MADS params outlive set_safety_hooks, keep them out of the next test
    self.safety.set_mads_params(False, False, False)
    super().tearDown()

  def _skip_if_brake_mode_forced(self):
    if self.safety.get_mads_force_disengage_on_brake():
      raise unittest.SkipTest("this safety mode always ends lateral on brake")

  # ban-safety: brake always ends longitudinal and it never comes back on release, in every lateral brake mode
  BRAKE_MODES = ((False, False), (True, False), (False, True))  # keep, disengage, pause

  def test_ban_safety_brake_disengages_longitudinal(self):
    for disengage, pause in self.BRAKE_MODES:
      with self.subTest(disengage=disengage, pause=pause):
        self.safety.set_mads_params(True, disengage, pause)
        self._rx(self._user_brake_msg(False))
        self.safety.set_controls_allowed(True)
        self.safety.set_controls_allowed_lateral(True)

        self._rx(self._user_brake_msg(True))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_longitudinal_allowed())
        if not disengage and not pause and not self.safety.get_mads_force_disengage_on_brake():
          self.assertTrue(self.safety.get_controls_allowed_lateral())

        for _ in range(3):
          self._rx(self._user_brake_msg(False))
          self._rx(self._speed_msg(0))
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self.safety.get_longitudinal_allowed())

  def test_ban_safety_main_off_disengages_lateral(self):
    try:
      self._acc_state_msg(False)
    except NotImplementedError:
      raise unittest.SkipTest("no main cruise msg") from None
    for disengage, pause in self.BRAKE_MODES:
      with self.subTest(disengage=disengage, pause=pause):
        self.safety.set_mads_params(True, disengage, pause)
        self._rx(self._acc_state_msg(False))
        self._rx(self._acc_state_msg(True))
        self.assertTrue(self.safety.get_controls_allowed_lateral())
        self._rx(self._acc_state_msg(False))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  # ban-safety: a bad checksum, quality flag or counter on any rx check ends lateral too, like controls_allowed
  def test_ban_safety_invalid_rx_disengages_lateral(self):
    n = self.safety.get_rx_checks_len()
    if n == 0:
      raise unittest.SkipTest("no rx checks")
    for i in range(n):
      for kind in (0, 1, 2):
        with self.subTest(check=i, kind=kind):
          self.safety.set_mads_params(True, False, False)
          self.safety.set_timer(10_000_000)
          self.safety.set_rx_checks_received(-1, 0)
          self.safety.set_controls_allowed(True)
          self.safety.set_controls_allowed_lateral(True)
          self.safety.set_rx_check_invalid(i, kind)
          self.safety.safety_tick()
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self.safety.get_controls_allowed_lateral())

  # ban-safety: one bad frame of a checked msg ends lateral on the rx path, before any tick
  def test_ban_safety_bad_frame_disengages_lateral_before_tick(self):
    n = self.safety.get_rx_checks_len()
    if n == 0:
      raise unittest.SkipTest("no rx checks")
    rejected = 0
    for i in range(n):
      with self.subTest(check=i):
        self.safety.set_mads_params(True, False, False)
        self.safety.set_controls_allowed(True)
        self.safety.set_controls_allowed_lateral(True)
        msg = libsafety_py.make_CANPacket(self.safety.get_rx_check_addr(i), self.safety.get_rx_check_bus(i),
                                          b"\x00" * self.safety.get_rx_check_len(i))
        self.safety.set_bad_frame_hooks(True)
        try:
          valid = self.safety.safety_rx_hook(msg)
        finally:
          self.safety.set_bad_frame_hooks(False)
        # checks that ignore checksum, counter and quality can't be bad
        if not valid:
          rejected += 1
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self.safety.get_controls_allowed_lateral())
    if rejected == 0:
      raise unittest.SkipTest("no checksum, counter or quality checks in this mode")

  # panda health reports MADS lateral through safety_controls_allowed_lateral()
  def test_health_reports_lateral(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self.safety.set_controls_allowed(False)
        self._rx(self._speed_msg(0))
        self.assertFalse(self.safety.safety_controls_allowed_lateral())
        self.safety.set_controls_allowed(True)
        self._rx(self._speed_msg(0))
        self.assertEqual(enable_mads, self.safety.safety_controls_allowed_lateral())

  def test_heartbeat_engaged_mads_check(self):
    for boolean in (True, False):
      # If boolean is True, the heartbeat is engaged and should remain engaged, otherwise it should disengage.
      with self.subTest(heartbeat_engaged=boolean, should_remain_engaged=boolean):
        # Setup initial conditions
        self.safety.set_mads_params(True, False, False)  # Enable MADS
        self.safety.set_controls_allowed_lateral(True)
        self.assertTrue(self.safety.get_controls_allowed_lateral())

        # Set heartbeat engaged state based on test case
        self.safety.set_heartbeat_engaged_mads(boolean)

        # Call the heartbeat check function multiple times
        # We know from the implementation that it takes 3 mismatches to disengage
        for _ in range(4):  # More than 3 times to ensure we pass the threshold
          self.safety.mads_heartbeat_engaged_check_both()

        # Verify engagement state matches expectation
        self.assertEqual(self.safety.get_controls_allowed_lateral(), boolean,
                         f"Expected controls_allowed_lateral to be [{boolean}] but got [{self.safety.get_controls_allowed_lateral()}]")

  def test_enable_control_allowed_with_mads_button(self):
    try:
      self._lkas_button_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("Skipping test because MADS button is not supported") from err

    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self.assertEqual(enable_mads, self.safety.get_enable_mads())

        self._rx(self._lkas_button_msg(True))
        self._rx(self._lkas_button_msg(False))
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

  def test_enable_control_allowed_with_manual_acc_main_on_state(self):
    try:
      self._acc_state_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("Skipping test because _acc_state_msg is not implemented for this car") from err

    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self._rx(self._acc_state_msg(True))
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

  def test_enable_control_allowed_with_manual_mads_button_state(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for mads_button_press in (-1, 0, 1):
          with self.subTest("mads_button_press", button_state=mads_button_press):
            self.safety.set_mads_params(enable_mads, False, False)

            self.safety.set_mads_button_press(mads_button_press)
            self._rx(self._speed_msg(0))
            self.assertEqual(enable_mads and mads_button_press == 1, self.safety.get_controls_allowed_lateral())

  def test_enable_control_allowed_from_acc_main_on(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for acc_main_on in (True, False):
          with self.subTest("initial_acc_main", initial_acc_main=acc_main_on):
            self.safety.set_controls_allowed(False)
            self.safety.set_mads_params(enable_mads, False, False)

            # Set initial state
            self.safety.set_acc_main_on(acc_main_on)
            self._rx(self._speed_msg(0))
            expected_lat = enable_mads and acc_main_on
            self.assertEqual(expected_lat, self.safety.get_controls_allowed_lateral(),
                             f"Expected lat: [{expected_lat}] when acc_main_on goes to [{acc_main_on}]")

            # Test transition to opposite state
            self.safety.set_acc_main_on(not acc_main_on)
            self._rx(self._speed_msg(0))
            expected_lat = enable_mads and not acc_main_on
            self.assertEqual(expected_lat, self.safety.get_controls_allowed_lateral(),
                             f"Expected lat: [{expected_lat}] when acc_main_on goes from [{acc_main_on}] to [{not acc_main_on}]")

            # Test transition back to initial state
            self.safety.set_acc_main_on(acc_main_on)
            self._rx(self._speed_msg(0))
            expected_lat = enable_mads and acc_main_on
            self.assertEqual(expected_lat, self.safety.get_controls_allowed_lateral(),
                             f"Expected lat: [{expected_lat}] when acc_main_on goes from [{not acc_main_on}] to [{acc_main_on}]")

  def test_mads_with_acc_main_on(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        self.safety.set_acc_main_on(True)
        self._rx(self._speed_msg(0))
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        self.safety.set_acc_main_on(False)
        self._rx(self._speed_msg(0))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_pause_lateral_on_brake_setup(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", enable_mads=enable_mads):
        for pause_lateral_on_brake in (True, False):
          with self.subTest("pause_lateral_on_brake", pause_lateral_on_brake=pause_lateral_on_brake):
            self.safety.set_mads_params(enable_mads, False, pause_lateral_on_brake)
            self.assertEqual(enable_mads and pause_lateral_on_brake, self.safety.get_pause_lateral_on_brake())

  def test_pause_lateral_on_brake(self):
    self._skip_if_brake_mode_forced()
    self.safety.set_mads_params(True, False, True)

    self._rx(self._user_brake_msg(False))
    self.safety.set_controls_requested_lateral(True)
    self.safety.set_controls_allowed_lateral(True)

    self._rx(self._user_brake_msg(True))
    # Test we pause lateral
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    # Make sure we can re-gain lateral actuation
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_no_pause_lateral_on_brake(self):
    self._skip_if_brake_mode_forced()
    self.safety.set_mads_params(True, False, False)

    self._rx(self._user_brake_msg(False))
    self.safety.set_controls_requested_lateral(True)
    self.safety.set_controls_allowed_lateral(True)

    self._rx(self._user_brake_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  @parameterized("engage_method", ["mads_button", "acc_main_on"])
  def test_engage_with_brake_pressed(self, engage_method):
    self._skip_if_brake_mode_forced()
    if engage_method == "mads_button":
      try:
        self._lkas_button_msg(False)
      except NotImplementedError as err:
        raise unittest.SkipTest("Skipping test because MADS button is not supported") from err
    elif engage_method == "acc_main_on":
      try:
        self._acc_state_msg(False)
      except NotImplementedError as err:
        raise unittest.SkipTest("Skipping test because ACC main is not supported") from err

    for enable_mads in (True, False):
      with self.subTest("enable_mads", enable_mads=enable_mads):
        for pause_lateral_on_brake in (True, False):
          with self.subTest("pause_lateral_on_brake", pause_lateral_on_brake=pause_lateral_on_brake):
            with self.subTest(engage_method):
              self.safety.set_mads_params(enable_mads, False, pause_lateral_on_brake)

              # Brake press rising edge
              self._rx(self._user_brake_msg(True))

              if engage_method == "mads_button":
                self._rx(self._lkas_button_msg(True))
              elif engage_method == "acc_main_on":
                self.safety.set_acc_main_on(True)
                self.assertTrue(self.safety.get_acc_main_on())
              else:
                raise ValueError(f"Invalid engage_method: {engage_method}")
              self._rx(self._speed_msg(0))

              self.assertEqual(enable_mads and not pause_lateral_on_brake, self.safety.get_controls_allowed_lateral())

              # Continuous braking after the first frame of brake press rising edge
              for _ in range(400):
                self.assertEqual(enable_mads and not pause_lateral_on_brake, self.safety.get_controls_allowed_lateral())

  def test_pause_lateral_on_brake_with_pressed_and_released(self):
    self._skip_if_brake_mode_forced()
    for enable_mads in (True, False):
      with self.subTest("enable_mads", enable_mads=enable_mads):
        for pause_lateral_on_brake in (True, False):
          with self.subTest("pause_lateral_on_brake", pause_lateral_on_brake=pause_lateral_on_brake):
            self.safety.set_mads_params(enable_mads, False, pause_lateral_on_brake)

            # Set controls_allowed_lateral rising edge
            self.safety.set_controls_requested_lateral(True)
            self._rx(self._speed_msg(0))
            self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

            # User brake press, validate controls_allowed_lateral is false
            self._rx(self._user_brake_msg(True))
            self.assertEqual(enable_mads and not pause_lateral_on_brake, self.safety.get_controls_allowed_lateral())

            # User brake release, validate controls_allowed_lateral is true
            self._rx(self._user_brake_msg(False))
            self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

  def test_pause_lateral_on_brake_persistent_control_allowed_off(self):
    self.safety.set_mads_params(True, False, True)

    self.safety.set_controls_requested_lateral(True)

    # Vehicle moving, validate controls_allowed_lateral is true
    for _ in range(10):
      self._rx(self._speed_msg(10))
      self.assertTrue(self.safety.get_controls_allowed_lateral())

    # User braked, vehicle slowed down in 10 frames, then stopped for 10 frames
    # Validate controls_allowed_lateral is false
    self._rx(self._user_brake_msg(True))
    for _ in range(10):
      self._rx(self._speed_msg(5))
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    for _ in range(10):
      self._rx(self._speed_msg(0))
      self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_enable_lateral_control_with_controls_allowed_rising_edge(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        self.safety.set_controls_allowed(False)
        self._rx(self._speed_msg(0))
        self.safety.set_controls_allowed(True)
        self._rx(self._speed_msg(0))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_enable_control_allowed_with_mads_button_and_disable_with_main_cruise(self):
    try:
      self._lkas_button_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("Skipping test because MADS button is not supported") from err

    try:
      self._acc_state_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("Skipping test because _acc_state_msg is not implemented for this car") from err

    for enable_mads in (True, False):
      with self.subTest("enable_mads", enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        self._rx(self._lkas_button_msg(True))
        self._rx(self._lkas_button_msg(False))
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        self._rx(self._acc_state_msg(True))
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())

        self._rx(self._acc_state_msg(False))
        self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_brake_disengage_with_control_request(self):
    self.safety.set_mads_params(True, False, True)  # enable MADS with pause lateral on brake

    # Initial state
    self.safety.set_controls_allowed_lateral(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Brake press disengages lateral
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Request controls while braking
    self.safety.set_controls_requested_lateral(True)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Release brake - should enable since controls were requested
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_brake_disengage_with_acc_main_off(self):
    self.safety.set_mads_params(True, False, True)  # enable MADS with pause lateral on brake

    # Initial state - enable with ACC main
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Brake press disengages lateral
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Turn ACC main off while braking
    self.safety.set_acc_main_on(False)
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Release brake - should remain disabled since ACC main is off
    self._rx(self._user_brake_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_steering_disengage_with_control_request(self):
    self.safety.set_mads_params(True, False, False)

    self.safety.set_controls_allowed_lateral(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self.safety.set_steering_disengage(True)
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_disengage_on_brake(self):
    self._skip_if_brake_mode_forced()
    for disengage_on_brake in (True, False):
      self.safety.set_mads_params(True, disengage_on_brake, False)

      self.safety.set_controls_allowed_lateral(True)
      self._rx(self._speed_msg(0))
      self.assertTrue(self.safety.get_controls_allowed_lateral())

      self._rx(self._user_brake_msg(True))
      self.assertEqual(not disengage_on_brake, self.safety.get_controls_allowed_lateral())

      self._rx(self._user_brake_msg(False))
      self.assertEqual(not disengage_on_brake, self.safety.get_controls_allowed_lateral())

  def test_heartbeat_engaged_mads_exact_threshold(self):
    self.safety.set_mads_params(True, False, False)
    self.safety.set_controls_allowed_lateral(True)
    self.safety.set_heartbeat_engaged_mads(False)

    # After 2 mismatches: still engaged
    for _ in range(2):
      self.safety.mads_heartbeat_engaged_check_both()
    self.assertTrue(self.safety.get_controls_allowed_lateral(),
                    "Should still be engaged after 2 mismatches")

    # 3rd mismatch: disengaged
    self.safety.mads_heartbeat_engaged_check_both()
    self.assertFalse(self.safety.get_controls_allowed_lateral(),
                     "Should disengage after exactly 3 mismatches")

  def test_heartbeat_engaged_mads_reset_on_match(self):
    self.safety.set_mads_params(True, False, False)
    self.safety.set_controls_allowed_lateral(True)
    self.safety.set_heartbeat_engaged_mads(False)

    # 2 mismatches
    for _ in range(2):
      self.safety.mads_heartbeat_engaged_check_both()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Match resets counter
    self.safety.set_heartbeat_engaged_mads(True)
    self.safety.mads_heartbeat_engaged_check_both()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Need 3 more mismatches from scratch to disengage
    self.safety.set_heartbeat_engaged_mads(False)
    for _ in range(2):
      self.safety.mads_heartbeat_engaged_check_both()
    self.assertTrue(self.safety.get_controls_allowed_lateral(),
                    "Counter should have reset; 2 mismatches after reset should not disengage")

  def test_mads_button_not_engaged_without_press(self):
    try:
      self._lkas_button_msg(False)
    except NotImplementedError as err:
      raise unittest.SkipTest("MADS button not supported") from err

    self.safety.set_mads_params(True, False, False)

    # Only send idle/release, should NOT engage
    self._rx(self._lkas_button_msg(False))
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral(),
                     "Button idle/release alone should not engage lateral control")

  def test_mads_params_individual_flags(self):
    for enable, disengage, pause in [
      (False, False, False),
      (True, False, False),
      (True, True, False),
      (True, False, True),
    ]:
      with self.subTest(enable=enable, disengage=disengage, pause=pause):
        self.safety.set_mads_params(enable, disengage, pause)
        self.assertEqual(enable, self.safety.get_enable_mads())
        self.assertEqual(enable and disengage, self.safety.get_disengage_lateral_on_brake())
        self.assertEqual(enable and pause, self.safety.get_pause_lateral_on_brake())

  def test_lat_active_only_with_mads_enabled(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        self.safety.set_controls_allowed(False)

        # Engage via ACC main
        self.safety.set_acc_main_on(True)
        self._rx(self._speed_msg(0))

        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.get_longitudinal_allowed())

  def test_longitudinal_allowed_independent_of_mads(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)

        self.safety.set_controls_allowed(True)
        self.assertTrue(self.safety.get_longitudinal_allowed())

        self.safety.set_controls_allowed(False)
        self.assertFalse(self.safety.get_longitudinal_allowed())

  def test_lat_active_with_controls_allowed_and_mads(self):
    self.safety.set_mads_params(True, False, False)
    self.safety.set_controls_allowed(False)

    # MADS lat only
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())

    # controls_allowed only (disable MADS lat)
    self.safety.set_acc_main_on(False)
    self._rx(self._speed_msg(0))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.get_controls_allowed() or self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Both active
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed() or self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_lat_active_false_when_mads_disabled_and_controls_not_allowed(self):
    self.safety.set_mads_params(False, False, False)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_longitudinal_allowed())

  def test_mads_lateral_only_controls_split(self):
    self.safety.set_mads_params(True, False, False)
    self.safety.set_controls_allowed(False)

    # Engage MADS lateral via ACC main
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))

    # Lateral active, longitudinal not
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_longitudinal_allowed())

    # Engage cruise (controls_allowed), both active
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_longitudinal_allowed())

    # Disengage cruise, back to lateral only
    self.safety.set_controls_allowed(False)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_longitudinal_allowed())

    # Disengage MADS lateral, nothing active
    self.safety.set_acc_main_on(False)
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_longitudinal_allowed())

  def test_mads_brake_disengage_lateral_only_mode(self):
    self.safety.set_mads_params(True, True, False)  # disengage lateral on brake

    # MADS lateral only (cruise not engaged)
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_longitudinal_allowed())

    # Brake: MADS lateral disengages, controls_allowed stays off
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_longitudinal_allowed())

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

  def test_lateral_defaults_false_on_safety_init(self):
    self.safety.set_mads_params(True, False, False)
    # After init, system_enabled is True but controls_allowed_lateral must be False
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())
    # Requires explicit user action to enable
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_safety_tick_clears_lateral(self):
    self.safety.set_mads_params(True, False, False)
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Simulate message lag, safety_tick clears both controls_allowed and controls_allowed_lateral
    self.safety.set_timer(int(2e6))
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_heartbeat_agreement_disengage_on_brake(self):
    self.safety.set_mads_params(True, True, False)  # disengage lateral on brake

    self._rx(self._user_brake_msg(False))
    self.safety.set_controls_allowed_lateral(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Heartbeat matches, both active
    self.safety.set_heartbeat_engaged_mads(True)
    self.safety.mads_heartbeat_engaged_check_both()
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Brake: safety clears controls_allowed_lateral
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Python side: disengage mode → state=disabled → enabled=False → heartbeat sends False
    self.safety.set_heartbeat_engaged_mads(False)
    for _ in range(4):
      self.safety.mads_heartbeat_engaged_check_both()
    # No mismatch: controls_allowed_lateral=False, so check doesn't trigger
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_heartbeat_agreement_pause_on_brake(self):
    self._skip_if_brake_mode_forced()
    self.safety.set_mads_params(True, False, True)  # pause lateral on brake

    self._rx(self._user_brake_msg(False))
    self.safety.set_controls_requested_lateral(True)
    self.safety.set_controls_allowed_lateral(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # Brake: safety pauses, controls_allowed_lateral goes False
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Python side: pause mode → state=paused → enabled=True → heartbeat sends True
    self.safety.set_heartbeat_engaged_mads(True)
    for _ in range(4):
      self.safety.mads_heartbeat_engaged_check_both()
    # No mismatch: controls_allowed_lateral=False, check condition (lat && !hb) = False
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # Brake release: safety re-enables lateral
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    # Heartbeat still True (Python side: paused→enabled, enabled=True)
    self.safety.set_heartbeat_engaged_mads(True)
    for _ in range(4):
      self.safety.mads_heartbeat_engaged_check_both()
    # No mismatch: both agree lateral is active
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_button_rising_edge_from_not_pressed(self):
    self.safety.set_mads_params(True, False, False)

    self.safety.set_mads_button_press(0)
    self.safety.tick_mads_state(False, False, False, False, False)
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    self.safety.set_mads_button_press(1)
    self.safety.tick_mads_state(False, False, False, False, False)
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_alt_exp_bit_discrimination(self):
    self.safety.mads_apply_alternative_experience(1)
    self.assertFalse(self.safety.get_enable_mads())
    self.assertFalse(self.safety.get_disengage_lateral_on_brake())
    self.assertFalse(self.safety.get_pause_lateral_on_brake())


class MadsParamSpResetMixin:
  # param_sp and MADS params outlive set_safety_hooks, so they must not leak into the next test
  def setUp(self):
    libsafety_py.libsafety.set_current_safety_param_sp(0)
    super().setUp()

  def tearDown(self):
    libsafety_py.libsafety.set_current_safety_param_sp(0)
    libsafety_py.libsafety.set_mads_params(False, False, False)
    super().tearDown()

  def _rx_invalid(self, msg, err_msg):
    # with MADS on, a failing msg also ends lateral and marks RX_INVALID, so paused lateral can't resume by itself
    lib, ffi = libsafety_py.libsafety, libsafety_py.ffi
    if not lib.safety_a.setup.mads_system_enabled:
      return super()._rx_invalid(msg, err_msg)
    for copy in (lib.safety_a, lib.safety_b):
      copy.state.mads.pending_reasons &= ~MADS_RX_INVALID
    skip = [(ffi.offsetof("SafetyState", "rx_status"), ffi.sizeof(lib.safety_a.state.rx_status)),
            (ffi.offsetof("SafetyState", "controls_allowed_lateral"), 1)]
    skip += [(ffi.offsetof("SafetyState", "mads") + ffi.offsetof("MADSState", f), ffi.sizeof("int")) for f in ("active_reason", "pending_reasons")]

    def state():
      buf = bytearray(ffi.buffer(ffi.addressof(lib, "safety_a"))[:])
      for start, size in skip:
        buf[start:start + size] = bytes(size)
      return bytes(buf)

    self.safety.set_controls_allowed(True)
    before = state()
    if self._rx(msg):
      return False
    self.assertFalse(self.safety.get_controls_allowed(), err_msg)
    self.assertFalse(self.safety.get_controls_allowed_lateral(), err_msg)
    self.assertTrue(lib.safety_a.state.mads.pending_reasons & MADS_RX_INVALID, err_msg)
    self.safety.set_controls_allowed(True)
    self.assertEqual(before, state(), err_msg)
    return True


class _LateralOnly:
  # the safety lib, with set_controls_allowed granting MADS lateral alone
  def __init__(self, lib):
    self._lib = lib

  def __getattr__(self, name):
    return getattr(self._lib, name)

  def set_controls_allowed(self, allowed):
    self._lib.set_controls_allowed(False)
    self._lib.set_controls_allowed_lateral(allowed)


class MadsLateralSteerMixin:
  # comma's steering checks, with MADS lateral alone in place of controls_allowed
  def test_mads_lateral_alone_steers(self):
    names = [n for n in ("test_steer_safety_check", "test_angle_cmd_when_disabled", "test_steer_allowed") if hasattr(super(), n)]
    if not names:
      raise unittest.SkipTest("no comma steering check")
    lib = self.safety
    lib.set_mads_params(True, False, False)
    self.safety = _LateralOnly(lib)
    try:
      for name in names:
        getattr(super(), name)()
    finally:
      self.safety = lib


class MadsRxChecksMixin(MadsLateralSteerMixin, MadsParamSpResetMixin, MadsSafetyTestBase):
  # Builds the safety config with MADS on, so the MADS-only rx checks are present
  MADS_PARAM_SP = 0
  MADS_LOW_RATE_LAG_US: dict[int, int] = {}  # rx check index -> lag time, for button msgs under 10 Hz

  def _reset_safety_hooks(self):
    enabled = self.safety.get_enable_mads()
    disengage = self.safety.get_disengage_lateral_on_brake()
    pause = self.safety.get_pause_lateral_on_brake()
    self.safety.set_current_safety_param_sp(self.MADS_PARAM_SP)
    self.safety.set_mads_params(True, False, False)
    super()._reset_safety_hooks()
    self.safety.set_mads_params(enabled, disengage, pause)

  def setUp(self):
    super().setUp()
    self._reset_safety_hooks()
    self.safety.init_tests()

  def test_mads_rx_checks_only_with_mads(self):
    self.safety.set_current_safety_param_sp(self.MADS_PARAM_SP)
    self.safety.set_mads_params(True, False, False)
    MadsRxChecksMixin._reset_hooks_raw(self)
    mads_len = self.safety.get_rx_checks_len()
    self.safety.set_mads_params(False, False, False)
    MadsRxChecksMixin._reset_hooks_raw(self)
    self.assertGreater(mads_len, self.safety.get_rx_checks_len())

  def test_tx_hook_on_wrong_safety_mode(self):
    # run comma's check on a comma-class view of this test (same state, MADS hooks), so its per-class exceptions apply
    base = next(c for c in type(self).__mro__ if 'Mads' not in c.__name__)
    view = base.__new__(base)
    view.__dict__.update(self.__dict__)
    base.test_tx_hook_on_wrong_safety_mode(view)

  def _reset_hooks_raw(self):
    self.safety.set_safety_hooks(self.safety.get_current_safety_mode(), self.safety.get_current_safety_param())

  def test_rx_lagging(self):
    self.assertGreater(self.safety.get_rx_checks_len(), 0)
    for stale in range(self.safety.get_rx_checks_len()):
      lag_us = self.MADS_LOW_RATE_LAG_US.get(stale, 1000000)
      for age, allowed in ((lag_us, True), (lag_us + 1, False)):
        with self.subTest(stale=stale, age=age):
          self._reset_safety_hooks()
          self.safety.set_timer(2 * lag_us)
          self.safety.set_rx_checks_received(stale, age)
          self.assertTrue(self.safety.safety_config_valid())
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick()
          self.assertEqual(allowed, self.safety.get_controls_allowed())

  def test_mads_acc_main_from_can(self):
    try:
      self._acc_state_msg(True)
    except NotImplementedError:
      raise unittest.SkipTest("no main cruise msg") from None
    for main_on in (True, False, True):
      self._rx(self._acc_state_msg(main_on))
      self.assertEqual(main_on, self.safety.get_acc_main_on())

  def test_mads_button_from_can(self):
    try:
      self._lkas_button_msg(True)
    except NotImplementedError:
      raise unittest.SkipTest("no MADS button msg") from None
    self._rx(self._lkas_button_msg(True))
    self.assertEqual(1, self.safety.get_mads_button_press())
