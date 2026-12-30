"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.volkswagen.values import VolkswagenFlagsSP

SET_SPEED_INVALID = 327  # km/h


class CarStateExt:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

  def update_ext(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    if self.CP_SP.flags & VolkswagenFlagsSP.NON_ACC:
      set_speed = can_parsers[Bus.alt].vl["TSK_07"]["TSK_Wunschgeschw"]
      ret.cruiseState.speed = set_speed * CV.KPH_TO_MS if set_speed < SET_SPEED_INVALID else 0
