from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import DBC, STEER_DISENGAGE_THRESHOLD
from opendbc.car.vehicle_model import VehicleModel

ButtonType = structs.CarState.ButtonEvent.Type


def _cp():
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


def _vl(**updates):
  msgs = {
    "DI_speed": {"DI_vehicleSpeed": 40},
    "DI_systemStatus": {"DI_accelPedalPos": 0, "DI_gear": 4},
    "ESP_status": {"ESP_driverBrakeApply": 1},
    "EPAS3S_sysStatus": {"EPAS3S_handsOnLevel": 0, "EPAS3S_internalSAS": 0, "EPAS3S_torsionBarTorque": 0,
                         "EPAS3S_eacStatus": 1, "EPAS3S_eacErrorCode": 0},
    "SCCM_steeringAngleSensor": {"SCCM_steeringAngleSpeed": 0},
    "DI_state": {"DI_cruiseState": 2, "DI_speedUnits": 0, "DI_autoparkState": 0, "DI_digitalSpeed": 25},
    "ESP_B": {"ESP_vehicleStandstillSts": 0},
    "DAS_control": {"DAS_accState": 0, "DAS_aebEvent": 0},
    "UI_warning": {"anyDoorOpen": 0, "leftBlinkerBlinking": 0, "rightBlinkerBlinking": 0, "buckleStatus": 1},
    "DAS_status": {"DAS_blindSpotRearLeft": 0, "DAS_blindSpotRearRight": 0},
    "DAS_steeringControl": {"DAS_steeringControlType": 0},
  }
  for name, fields in updates.items():
    msgs[name] = {**msgs[name], **fields}
  return msgs


class _Parser:
  def __init__(self, **updates):
    self.vl = _vl(**updates)


def _update(cs, **updates):
  p = _Parser(**updates)
  return cs.update({Bus.party: p, Bus.ap_party: p})


def test_steering_disengage_matches_panda():
  assert not _update(CarState(_cp()), EPAS3S_sysStatus={"EPAS3S_torsionBarTorque": -(STEER_DISENGAGE_THRESHOLD + 1)}).steeringDisengage
  assert _update(CarState(_cp()), EPAS3S_sysStatus={"EPAS3S_handsOnLevel": 3}).steeringDisengage
  assert _update(CarState(_cp()), EPAS3S_sysStatus={"EPAS3S_eacStatus": 0, "EPAS3S_eacErrorCode": 9}).steeringDisengage


def _steer_control_type(torque: float) -> int:
  CP = _cp()
  cc = CarController(DBC[CP.carFingerprint], CP)

  class Actuators:
    steeringAngleDeg = 0.0
    accel = 0.0

    def as_builder(self):
      return SimpleNamespace()

  CS = SimpleNamespace(out=SimpleNamespace(steeringDisengage=False, steeringTorque=torque,
                                           vEgoRaw=10.0, steeringAngleDeg=0.0, vEgo=10.0))
  CC = SimpleNamespace(latActive=True, actuators=Actuators(), cruiseControl=SimpleNamespace(cancel=False), longActive=False)
  _, sends = cc.update(CC, CS, 0)
  p = CANParser(DBC[CP.carFingerprint][Bus.party], [("DAS_steeringControl", 0)], 0)
  p.update([(0, sends)])
  return int(p.vl["DAS_steeringControl"]["DAS_steeringControlType"])


def test_lat_cuts_at_5nm():
  assert _steer_control_type(STEER_DISENGAGE_THRESHOLD + 0.1) == 0
  assert _steer_control_type(STEER_DISENGAGE_THRESHOLD) == 1
  assert _steer_control_type(4.0) == 1


def test_coop_override_unwinds_at_standstill():
  VM = VehicleModel(_cp())
  coop = CoopSteeringCarController()
  CS = SimpleNamespace(out=SimpleNamespace(steeringTorque=2.0, vEgo=0.0, vEgoRaw=0.0, steeringAngleDeg=0.0))
  for _ in range(80):
    angle, active = coop.update(0.0, True, CS, VM)
  assert active and abs(coop.angle_override) > 1.0
  held = coop.angle_override
  CS.out.steeringTorque = 0.0
  for _ in range(80):
    coop.update(0.0, True, CS, VM)
  assert abs(coop.angle_override) < abs(held) * 0.5


def test_scroll_wheel_cancel():
  cs = CarState(_cp())
  ev = _update(cs, DAS_control={"DAS_accState": 13}).buttonEvents
  assert len(ev) == 1 and ev[0].pressed and ev[0].type == ButtonType.cancel
  ev = _update(cs, DAS_control={"DAS_accState": 13}).buttonEvents
  assert len(ev) == 0
  ev = _update(cs, DAS_control={"DAS_accState": 0}).buttonEvents
  assert len(ev) == 1 and not ev[0].pressed and ev[0].type == ButtonType.cancel
