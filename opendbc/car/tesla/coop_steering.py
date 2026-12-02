import math
import numpy as np

from opendbc.car import rate_limit, DT_CTRL
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.tesla.values import CarControllerParams

DT_LAT_CTRL = DT_CTRL * CarControllerParams.STEER_STEP

STEER_RESUME_RATE_LIMIT_RAMP_RATE = 300  # deg/s^2

STEER_OVERRIDE_MIN_TORQUE = 0.5  # Nm, deadzone
STEER_OVERRIDE_MAX_TORQUE = 2.5  # Nm, below EPS hands_on_level 3
STEER_OVERRIDE_TORQUE_RANGE = STEER_OVERRIDE_MAX_TORQUE - STEER_OVERRIDE_MIN_TORQUE
STEER_OVERRIDE_MAX_LAT_ACCEL = 2.0  # m/s^2
STEER_OVERRIDE_TARGET_ANGLE_MAX = CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX  # deg
STEER_OVERRIDE_DELTA_PER_NM = CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE / STEER_OVERRIDE_TORQUE_RANGE  # deg/frame/Nm


def apply_bounds(signal: float, limit: float) -> float:
  return float(np.clip(signal, -limit, limit))


def apply_deadzone(signal: float, deadzone: float) -> float:
  return signal - apply_bounds(signal, deadzone)


def get_override_torque_to_angle(vEgo: float, VM: VehicleModel) -> float:
  curvature = STEER_OVERRIDE_MAX_LAT_ACCEL / (max(1, vEgo) ** 2)
  steer = math.degrees(VM.get_steer_from_curvature(curvature, vEgo, 0))
  return apply_bounds(steer, STEER_OVERRIDE_TARGET_ANGLE_MAX) / STEER_OVERRIDE_TORQUE_RANGE


class SteerRateLimiter:
  def __init__(self):
    self._last = 0.0

  def reset(self, angle: float) -> None:
    self._last = angle

  def update(self, angle: float, angle_delta_lim: float) -> float:
    self._last = rate_limit(angle, self._last, -angle_delta_lim, angle_delta_lim)
    return self._last


class CoopSteeringCarController:
  def __init__(self):
    self.apply_angle_last = 0
    self.coop_apply_angle_sat_last = 0
    self.angle_override = 0
    self.resume_rate_limiter_delta = SteerRateLimiter()
    self.resume_rate_limiter = SteerRateLimiter()

  def reset_override_state(self, apply_angle: float) -> None:
    self.apply_angle_last = apply_angle
    self.angle_override = 0
    self.coop_apply_angle_sat_last = apply_angle

  def update_override_angle(self, apply_angle_delta: float, driver_torque: float, vEgo: float, VM: VehicleModel) -> float:
    torque = apply_deadzone(driver_torque, STEER_OVERRIDE_MIN_TORQUE)
    torque_to_angle = get_override_torque_to_angle(vEgo, VM)
    target_error = torque * torque_to_angle - self.angle_override
    holding_torque = self.angle_override / torque_to_angle if abs(vEgo) > 0.1 else 0
    delta_limit = abs(torque - holding_torque) * STEER_OVERRIDE_DELTA_PER_NM
    delta = apply_bounds(target_error, delta_limit)

    # subtract same-direction angle delta already applied upstream
    if delta * apply_angle_delta > 0:
      delta -= apply_bounds(apply_angle_delta, abs(delta))

    self.angle_override += delta
    return self.angle_override

  def unwind_override_angle(self, sat_error: float) -> None:
    if self.angle_override * sat_error > 0:
      self.angle_override -= apply_bounds(sat_error, abs(self.angle_override))

  def resume_rate_limit(self, lat_active: bool, apply_angle: float) -> float:
    if not lat_active:
      self.resume_rate_limiter_delta.reset(0)
      self.resume_rate_limiter.reset(apply_angle)
      return apply_angle

    rate_lim = self.resume_rate_limiter_delta.update(CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE,
                                                     STEER_RESUME_RATE_LIMIT_RAMP_RATE * DT_LAT_CTRL ** 2)
    return self.resume_rate_limiter.update(apply_angle, rate_lim)

  def update(self, apply_angle: float, lat_active: bool, CS, VM: VehicleModel) -> tuple[float, bool]:
    apply_angle = self.resume_rate_limit(lat_active, apply_angle)

    if not lat_active:
      self.reset_override_state(apply_angle)
      return apply_angle, lat_active

    apply_angle_delta = apply_angle - self.apply_angle_last
    self.apply_angle_last = apply_angle
    apply_angle += self.update_override_angle(apply_angle_delta, CS.out.steeringTorque, CS.out.vEgo, VM)

    # final limit matches panda safety
    self.coop_apply_angle_sat_last = apply_steer_angle_limits_vm(apply_angle, self.coop_apply_angle_sat_last, CS.out.vEgoRaw,
                                                                 CS.out.steeringAngleDeg, lat_active, CarControllerParams, VM)
    self.unwind_override_angle(apply_angle - self.coop_apply_angle_sat_last)
    return self.coop_apply_angle_sat_last, lat_active
