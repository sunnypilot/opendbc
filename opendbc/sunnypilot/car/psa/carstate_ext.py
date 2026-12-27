"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.sunnypilot.car.psa.values_ext import PSAFlagsSP


class CarStateExt:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

  def update_ext(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp = can_parsers[Bus.main]
    cp_adas = can_parsers[Bus.adas]

    if self.CP_SP.flags & PSAFlagsSP.NON_ACC:
      # VEHICLE_STANDSTILL is never set without ACC
      ret.standstill = cp.vl['HS2_DYN_ABR_38D']['VITESSE_VEHICULE_ROUES'] == 0  # same signal as safety
      # ACC_STATUS stays OFF without ACC; selecting CC (mode 1) is the main switch
      ret.cruiseState.available = cp_adas.vl['HS2_DAT_MDD_CMD_452']['LONGITUDINAL_REGULATION_TYPE'] == 1
      ret.cruiseState.nonAdaptive = False  # CC is the only cruise mode, no wrongCruiseMode
      ret.cruiseState.standstill = False  # no stop-and-go without ACC
