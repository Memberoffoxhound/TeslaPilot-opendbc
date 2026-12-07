# MADS car setup, ported from sunnypilot, see LICENSE.sunnypilot.
from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.nissan.values import CAR as NISSAN
from opendbc.sunnypilot.structs import CarParamsSP
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP, TeslaSafetyFlagsSP

NISSAN_LEAF_SAFETY_FLAG_SP = 1
TESLA_SCREEN_BUTTONS = {
  MadsScreenButtonType.THREE_FINGER: (TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER, TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER),
  MadsScreenButtonType.FOUR_FINGER: (TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER, TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER),
  MadsScreenButtonType.FIVE_FINGER: (TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER),
}


def get_params_sp(CP: structs.CarParams, fingerprint: dict[int, dict[int, int]], params: dict[str, str] | None = None) -> CarParamsSP:
  params = params or {}
  ret = CarParamsSP()
  if CP.brand == "tesla" and 0x3DF in fingerprint.get(1, {}):
    ret.flags |= TeslaFlagsSP.HAS_VEHICLE_BUS
    ret.safetyParam |= TeslaSafetyFlagsSP.HAS_VEHICLE_BUS
    selection = int(params.get("TeslaMadsScreenButton", MadsScreenButtonType.OFF))
    if selection in TESLA_SCREEN_BUTTONS:
      flag, safety_flag = TESLA_SCREEN_BUTTONS[selection]
      ret.flags |= flag
      ret.safetyParam |= safety_flag
  elif CP.brand == "hyundai" and CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
    ret.safetyParam |= HyundaiSafetyFlagsSP.HAS_LDA_BUTTON
  elif CP.brand == "nissan" and CP.carFingerprint in (NISSAN.NISSAN_LEAF, NISSAN.NISSAN_LEAF_IC):
    ret.safetyParam |= NISSAN_LEAF_SAFETY_FLAG_SP
  return ret


def get_mads_car_state(CP: structs.CarParams, CP_SP: CarParamsSP):
  if CP.brand == "subaru":
    from opendbc.sunnypilot.car.subaru.mads import MadsCarState
  elif CP.brand == "chrysler":
    from opendbc.sunnypilot.car.chrysler.mads import MadsCarState
  elif CP.brand == "hyundai":
    from opendbc.sunnypilot.car.hyundai.mads import MadsCarState
  elif CP.brand == "tesla":
    from opendbc.sunnypilot.car.tesla.mads import MadsCarState
  else:
    return None
  return MadsCarState(CP, CP_SP)


def setup_mads(CI, CP_SP: CarParamsSP) -> None:
  CI.CP_SP = CP_SP
  CI.mads_cs = get_mads_car_state(CI.CP, CP_SP)
  if CI.mads_cs is not None:
    CI.can_parsers.update(CI.mads_cs.get_parsers(CI.CP, CP_SP))
