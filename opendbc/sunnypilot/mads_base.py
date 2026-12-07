# Ported from sunnypilot, see LICENSE.sunnypilot.
from abc import ABC, abstractmethod
from enum import StrEnum

from opendbc.can import CANParser
from opendbc.car import structs
from opendbc.sunnypilot.structs import CarParamsSP


class MadsCarStateBase(ABC):
  def __init__(self, CP: structs.CarParams, CP_SP: CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.lkas_button = 0
    self.prev_lkas_button = 0

  @staticmethod
  def get_parsers(CP: structs.CarParams, CP_SP: CarParamsSP) -> dict[StrEnum, CANParser]:
    return {}

  @abstractmethod
  def update_mads(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    pass
