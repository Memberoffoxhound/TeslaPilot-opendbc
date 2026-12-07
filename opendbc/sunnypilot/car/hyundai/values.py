# Ported from sunnypilot, see LICENSE.sunnypilot.
from enum import IntFlag


class HyundaiFlagsSP(IntFlag):
  LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE = 2


class HyundaiSafetyFlagsSP:
  LONG_MAIN_CRUISE_TOGGLEABLE = 2
  HAS_LDA_BUTTON = 4
