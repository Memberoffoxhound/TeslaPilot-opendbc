from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.can_definitions import CanData
from opendbc.can import CANPacker
from opendbc.sunnypilot.car.interfaces import get_params_sp, setup_mads
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type


def _ci(car, fingerprint=None, params=None):
  CI = interfaces[car]
  CP = CI.get_non_essential_params(car)
  CP_SP = get_params_sp(CP, fingerprint or {0: {}, 1: {}}, params)
  ci = CI(CP)
  setup_mads(ci, CP_SP)
  return ci, CP_SP


class TestMadsCar:
  def test_tesla_params_sp(self):
    _, sp = _ci("TESLA_MODEL_3")
    assert sp.flags == 0 and sp.safetyParam == 0
    _, sp = _ci("TESLA_MODEL_3", {0: {}, 1: {0x3DF: 8}}, {"TeslaMadsScreenButton": "2"})
    assert sp.flags == TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER
    assert sp.safetyParam == TeslaSafetyFlagsSP.HAS_VEHICLE_BUS | TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER

  def test_tesla_screen_button(self):
    ci, _ = _ci("TESLA_MODEL_3", {0: {}, 1: {0x3DF: 8}}, {"TeslaMadsScreenButton": "1"})
    packer = CANPacker("tesla_model3_vehicle")
    pressed = []
    for t, fingers in enumerate((0, 3, 3, 0, 4)):
      addr, dat, bus = packer.make_can_msg("UI_status2", 1, {"UI_activeTouchPoints": fingers})
      ret = ci.update([(int((t + 1) * 1e8), [CanData(addr, dat, bus)])])
      pressed += [be.pressed for be in ret.buttonEvents if be.type == ButtonType.lkas]
    assert pressed == [True, False]

  def test_no_mads_state_on_other_brands(self):
    ci, sp = _ci("TOYOTA_RAV4_TSS2")
    assert ci.mads_cs is None and sp.safetyParam == 0

  def test_nissan_leaf_param_sp(self):
    _, sp = _ci("NISSAN_LEAF")
    assert sp.safetyParam == 1
