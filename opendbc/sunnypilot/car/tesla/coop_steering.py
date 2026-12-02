"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from dataclasses import replace
from typing import NamedTuple

import numpy as np

from opendbc.car import DT_CTRL, rate_limit, structs
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

DT_LAT_CTRL = DT_CTRL * CarControllerParams.STEER_STEP

# Limit steering acceleration when engaging or resuming
STEER_RESUME_RATE_LIMIT_RAMP_RATE = 300.0  # deg/s^2


class CoopSteeringCarControllerParams(CarControllerParams):
  ANGLE_LIMITS = replace(CarControllerParams.ANGLE_LIMITS, MAX_ANGLE_RATE=5)


# Virtual Torsion Bar angle override parameters
STEER_OVERRIDE_MIN_TORQUE = 0.5  # Nm - based on typical steering bias + noise - used for the deadzone
STEER_OVERRIDE_MAX_TORQUE = 2.5  # Nm - typical torque before EPS disengages due to hands_on_level=3
STEER_OVERRIDE_TORQUE_RANGE = STEER_OVERRIDE_MAX_TORQUE - STEER_OVERRIDE_MIN_TORQUE

# EPAS3S_torsionBarTorque raw 4094/4095 are UNDEFINABLE_DATA/SNA (+/-20.44..20.45 Nm)
STEER_TORQUE_MAX_VALID = 20.0  # Nm

STEER_OVERRIDE_MAX_LAT_ACCEL = 2.0  # m/s^2 - speed-dependent stiffness similar to Tesla comfort steering mode
STEER_OVERRIDE_TARGET_ANGLE_MAX = CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX  # deg

# Override angle ramp control
STEER_OVERRIDE_DELTA_GAIN_LIMIT = 125.0  # deg/s/Nm
STEER_OVERRIDE_DELTA_GAIN_LIMIT_CENTERING = (
  CoopSteeringCarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE / DT_LAT_CTRL / STEER_OVERRIDE_TORQUE_RANGE
)


class CoopSteeringDataSP(NamedTuple):
  steeringAngleDeg: float
  lat_active: bool


def get_steer_from_lat_accel(lat_accel: float, v_ego: float, VM: VehicleModel) -> float:
  """Calculate the steering angle corresponding to a lateral acceleration."""
  curvature = lat_accel / (max(1.0, v_ego) ** 2)  # 1/m
  return math.degrees(VM.get_steer_from_curvature(curvature, v_ego, 0))  # deg


def apply_bounds(signal: float, limit: float) -> float:
  """Limit input to [-limit, limit]."""
  return float(np.clip(signal, -limit, limit))


def apply_deadzone(signal: float, deadzone: float) -> float:
  """Apply deadzone to input."""
  return signal - apply_bounds(signal, deadzone)


def get_override_torque_to_angle(v_ego: float, VM: VehicleModel, lat_accel: float) -> float:
  """Convert effective override torque to speed-dependent steering angle gain (deg/Nm)."""
  # Lateral accel is linear with respect to angle so it can be mapped linearly with torque
  steer_from_lat_accel = apply_bounds(get_steer_from_lat_accel(lat_accel, v_ego, VM), STEER_OVERRIDE_TARGET_ANGLE_MAX)
  return steer_from_lat_accel / STEER_OVERRIDE_TORQUE_RANGE


def calc_override_angle_delta_limit(torque: float, gain_limit: float) -> float:
  """Convert torque magnitude to a per-step steering angle delta limit."""
  delta_gain_limit_max = CoopSteeringCarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE / DT_LAT_CTRL / STEER_OVERRIDE_TORQUE_RANGE
  return torque * min(gain_limit, delta_gain_limit_max) * DT_LAT_CTRL


class SteerRateLimiter:
  """Handles rate limiting of steering angle changes with a configurable per-step delta."""

  def __init__(self) -> None:
    self._last = 0.0

  def reset(self, angle: float) -> None:
    """Reset the rate limiter state with the given angle."""
    self._last = angle

  def update(self, angle: float, angle_delta_lim: float) -> float:
    angle_lim = rate_limit(angle, self._last, -angle_delta_lim, angle_delta_lim)
    self._last = angle_lim
    return angle_lim


class CoopSteeringCarController:
  def __init__(self) -> None:
    self.apply_angle_last = 0.0
    self.coop_apply_angle_sat_last = 0.0
    self.angle_override = 0.0
    self.resume_rate_limiter_delta = SteerRateLimiter()
    self.resume_rate_limiter = SteerRateLimiter()

  def reset_override_state(self, apply_angle: float) -> None:
    self.apply_angle_last = apply_angle
    self.angle_override = 0.0
    self.coop_apply_angle_sat_last = apply_angle

  def update_override_angle(self, apply_angle_delta: float, driver_torque: float, v_ego: float, VM: VehicleModel) -> float:
    """Update angle_override toward the driver torque target subject to torque-based rate limits."""
    if not math.isfinite(driver_torque) or abs(driver_torque) > STEER_TORQUE_MAX_VALID:
      driver_torque = 0.0

    # Target angle
    driver_torque_with_deadzone = apply_deadzone(driver_torque, STEER_OVERRIDE_MIN_TORQUE)
    torque_to_angle = get_override_torque_to_angle(v_ego, VM, STEER_OVERRIDE_MAX_LAT_ACCEL)
    angle_override_target = driver_torque_with_deadzone * torque_to_angle
    target_error = angle_override_target - self.angle_override

    # Holding torque for centering and driving steering override rate determination
    if abs(v_ego) > 0.1 and torque_to_angle > 1e-6:
      holding_torque = self.angle_override / torque_to_angle
    else:
      holding_torque = 0.0

    hold_torque_delta = driver_torque_with_deadzone - holding_torque

    delta_limit_away = calc_override_angle_delta_limit(abs(hold_torque_delta), STEER_OVERRIDE_DELTA_GAIN_LIMIT)
    delta_limit_center = calc_override_angle_delta_limit(abs(hold_torque_delta), STEER_OVERRIDE_DELTA_GAIN_LIMIT_CENTERING)

    down_step = delta_limit_center if self.angle_override > 0 else delta_limit_away
    up_step = delta_limit_center if self.angle_override < 0 else delta_limit_away

    angle_override_delta = float(np.clip(target_error, -down_step, up_step))

    # Subtract same-direction angle delta already applied upstream
    if angle_override_delta * apply_angle_delta > 0:
      angle_override_delta -= apply_bounds(apply_angle_delta, abs(angle_override_delta))

    # Ramp the angle
    self.angle_override += angle_override_delta

    return self.angle_override

  def unwind_override_angle_progressive(self, sat_error: float) -> None:
    """Apply same-frame anti-windup after the final steering angle limiter."""
    if self.angle_override * sat_error > 0:
      sat_error = apply_bounds(sat_error, abs(self.angle_override))
      self.angle_override -= sat_error

  def resume_steer_desired_rate_limit(self, lat_active: bool, apply_angle: float) -> float:
    """Limit steering wheel acceleration when engaging or resuming steering."""
    if not lat_active:
      # Reset and bypass
      self.resume_rate_limiter_delta.reset(0.0)
      self.resume_rate_limiter.reset(apply_angle)
      return apply_angle

    angle_rate_delta_lim = self.resume_rate_limiter_delta.update(
      CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE,
      STEER_RESUME_RATE_LIMIT_RAMP_RATE * DT_LAT_CTRL**2,
    )
    return self.resume_rate_limiter.update(apply_angle, angle_rate_delta_lim)

  def update(self, apply_angle: float, lat_active: bool, CP_SP: structs.CarParamsSP,
             CS: structs.CarState, VM: VehicleModel) -> CoopSteeringDataSP:
    angle_coop_enabled = bool(CP_SP.flags & TeslaFlagsSP.COOP_STEERING.value)

    # Avoid sudden rotation on engagement
    apply_angle = self.resume_steer_desired_rate_limit(lat_active, apply_angle)

    if not lat_active or not angle_coop_enabled:
      self.reset_override_state(apply_angle)
      return CoopSteeringDataSP(apply_angle, lat_active)

    apply_angle_delta = apply_angle - self.apply_angle_last
    self.apply_angle_last = apply_angle
    apply_angle += self.update_override_angle(apply_angle_delta, CS.steeringTorque, CS.vEgo, VM)

    # Final rate limit matching panda safety
    self.coop_apply_angle_sat_last = apply_steer_angle_limits_vm(
      apply_angle, self.coop_apply_angle_sat_last, CS.vEgoRaw,
      CS.steeringAngleDeg, lat_active, CoopSteeringCarControllerParams, VM,
    )
    sat_error = apply_angle - self.coop_apply_angle_sat_last
    self.unwind_override_angle_progressive(sat_error)

    return CoopSteeringDataSP(self.coop_apply_angle_sat_last, lat_active)
