"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import enum

from opendbc.car import structs
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

GearShifter = structs.CarState.GearShifter

WHEEL_STOP_EPS = 1e-3  # m/s, same zero-speed boundary as panda
DISALLOWED_GEARS = (GearShifter.park, GearShifter.reverse, GearShifter.neutral)
SETTLE_FRAMES = 50  # 0.5 s at 100 Hz to let the body settle after the wheels stop
AUTO_HOLD_ACCEL = -1.0  # m/s^2, the standstill request accepted by the PCM and safety


class HoldPhase(enum.Enum):
  IDLE = enum.auto()
  SETTLING = enum.auto()
  HOLDING = enum.auto()
  RELEASED = enum.auto()


class AutoBrakeHold:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

  @property
  def enabled(self):
    return bool(self.CP_SP.flags & ToyotaFlagsSP.AUTO_BRAKE_HOLD)


class AutoBrakeHoldCarController(AutoBrakeHold):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)

    self.phase = HoldPhase.IDLE
    self._settle_frames = 0
    self._prev_brake_pressed = False
    self._hold_gear = None

  @property
  def active(self):
    return self.phase == HoldPhase.HOLDING

  @staticmethod
  def _wheels_stopped(CS: structs.CarState) -> bool:
    ws = CS.out.wheelSpeeds
    return max(abs(ws.fl), abs(ws.fr), abs(ws.rl), abs(ws.rr)) <= WHEEL_STOP_EPS

  def _reset(self):
    self.phase = HoldPhase.IDLE
    self._settle_frames = 0
    self._hold_gear = None

  def update(self, CS: structs.CarState, long_active: bool = False, cancel_requested: bool = False) -> bool:
    if not self.enabled:
      self._reset()
      return False

    stopped = self._wheels_stopped(CS)
    gear_allowed = CS.out.gearShifter not in DISALLOWED_GEARS
    hold_allowed = (stopped and gear_allowed and CS.out.cruiseState.available and
                    not CS.out.cruiseState.enabled and not CS.out.gasPressed and
                    not long_active and not cancel_requested)

    if not hold_allowed:
      self._reset()
    elif self.phase == HoldPhase.HOLDING:
      gear_changed = CS.out.gearShifter != self._hold_gear
      fresh_press = CS.out.brakePressed and not self._prev_brake_pressed
      if fresh_press or gear_changed:
        self.phase = HoldPhase.RELEASED
    elif self.phase == HoldPhase.RELEASED:
      pass
    else:
      if self.phase == HoldPhase.IDLE:
        self.phase = HoldPhase.SETTLING
        self._settle_frames = 0
      self._settle_frames += 1
      if self._settle_frames >= SETTLE_FRAMES:
        self.phase = HoldPhase.HOLDING
        self._hold_gear = CS.out.gearShifter

    self._prev_brake_pressed = CS.out.brakePressed
    return self.active
