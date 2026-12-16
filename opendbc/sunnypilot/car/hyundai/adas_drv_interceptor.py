"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import copy
from enum import StrEnum

from opendbc.can import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

LFA_PRESS_FRAMES = 2  # 20 ms
LFA_PRESS_PERIOD = 50  # 0.5 s
HUD_TIMEOUT_FRAMES = 15  # 150 ms
LC_FUNC_ERROR = 7
ALT_ROUTING_OFFSET = 0x2000


def create_intercept_msg(packer, bus):
  values = {
    "REQUESTED_SAFETY_MODE": 5,
    "REQUESTED_SAFETY_PARAM": 1,
    "FEATURE_1": 1,
    "FEATURE_2": 1,
  }

  return packer.make_can_msg("ADAS_DRV_INTERCEPT_OPT", bus, values)


def create_lfa(packer, CAN, lfa, enabled, lat_active, apply_torque, lfa_button):
  values = {k: v for k, v in lfa.items() if k != "COUNTER"}

  values.update({
    "LKA_SysIndReq": 2 if enabled else 1,
    "StrTqReqVal": apply_torque,
    "ActToiSta": 1 if lat_active else 0,
    "ToiFltSta": 0,
    "LKA_SysWrn": 0,
    "LKA_HndsoffSnd": 0,
    "LKA_StrSnd": 0,
    "FCA_ESA_CtrlSta": 0,
    "Damping_Gain": 100,
    "LFA_BUTTON": 1 if lfa_button else 0,
  })

  return packer.make_can_msg("LFA", CAN.ECAN, values)


def create_lkas(packer, CP, CAN, lkas, lat_active, apply_torque, lfa_button):
  values = {k: v for k, v in lkas.items() if k != "COUNTER"}

  values.update({
    "StrTqReqVal": apply_torque,
    "ActToiSta": 1 if lat_active else 0,
    "LFA_BUTTON": 1 if lfa_button else 0,
  })

  lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
  return packer.make_can_msg(lkas_msg, CAN.ACAN, values)


def create_lfahda_cluster(packer, CAN, msg_1e0, enabled, lfa_icon):
  values = {k: v for k, v in msg_1e0.items() if k != "COUNTER"}

  values.update({
    "HDA_ICON": 1 if enabled else 0,
    "LFA_ICON": lfa_icon,
  })

  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


def create_adrv_0x1ea(packer, CAN, msg_1ea, lc_usm, lat_active):
  values = {k: v for k, v in msg_1ea.items() if k != "COUNTER"}

  values.update({
    "SET_ME_1C": (int(msg_1ea["SET_ME_1C"]) & 0xE3) | (lc_usm << 2),
    "NEW_SIGNAL_1": 1 if lat_active else 0,
    "NEW_SIGNAL_21": 0,
  })

  return packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values)


def latest(can_parsers: list[CANParser], msg: str) -> CANParser:
  return max(can_parsers, key=lambda cp: cp.ts_nanos[msg]["COUNTER"])


class OffsetCANParser(CANParser):
  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]

    return super().update([(t, [(addr - ALT_ROUTING_OFFSET, dat, src) for addr, dat, src in frames if src == self.bus])
                           for t, frames in strings], sendcan)


class AdasDrvInterceptorCarState:
  def __init__(self, CP_SP: structs.CarParamsSP):
    self.adas_drv_interceptor = bool(CP_SP.flags & HyundaiFlagsSP.ADAS_ECU_INTERCEPTOR)
    self.adas_drv_lfa = {}
    self.lkas = {}
    self.msg_1e0 = {}
    self.adas_drv_1ea = {}
    self.adas_drv_lc_usm = 2

  def update_adas_drv_interceptor(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp_adas = can_parsers[Bus.adas]
    cp_alt = can_parsers[Bus.alt]
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"

    self.adas_drv_lfa = copy.copy(latest([cp_adas, cp_alt], "LFA").vl["LFA"])
    self.lkas = copy.copy(can_parsers[Bus.cam].vl[lkas_msg])
    if not CP_SP.flags & HyundaiFlagsSP.CCNC:
      self.msg_1e0 = copy.copy(cp_adas.vl["LFAHDA_CLUSTER"])
      cp_1ea = latest([cp_adas, cp_alt], "ADRV_0x1ea")
      if cp_1ea.ts_nanos["ADRV_0x1ea"]["COUNTER"]:
        self.adas_drv_1ea = copy.copy(cp_1ea.vl["ADRV_0x1ea"])
      lc_usm = (int(self.adas_drv_1ea["SET_ME_1C"]) >> 2) & 0x7 if self.adas_drv_1ea else LC_FUNC_ERROR
      if lc_usm != LC_FUNC_ERROR:
        self.adas_drv_lc_usm = lc_usm


class AdasDrvInterceptorCarController:
  CP: structs.CarParams
  CAN: CanBus
  packer: CANPacker
  frame: int
  lfa_icon: int

  def __init__(self, CP_SP: structs.CarParamsSP):
    self.adas_drv_interceptor = bool(CP_SP.flags & HyundaiFlagsSP.ADAS_ECU_INTERCEPTOR)
    self.adas_drv_ccnc = bool(CP_SP.flags & HyundaiFlagsSP.CCNC)
    self.adas_drv_alt_routing = bool(CP_SP.flags & HyundaiFlagsSP.ALT_ROUTING)
    self.adas_drv_lfa_on = False
    self.adas_drv_hud_counter = None
    self.adas_drv_hud_frame = -HUD_TIMEOUT_FRAMES

  def adas_drv_lfa_press(self, hud) -> bool:
    counter = hud.get("COUNTER")
    if counter != self.adas_drv_hud_counter:
      if None not in (counter, self.adas_drv_hud_counter):
        self.adas_drv_hud_frame = self.frame
      self.adas_drv_hud_counter = counter

    hud_fresh = self.frame - self.adas_drv_hud_frame < HUD_TIMEOUT_FRAMES
    if hud_fresh and hud.get("LFA_ICON", 0) != 0:
      self.adas_drv_lfa_on = True

    return hud_fresh and not self.adas_drv_lfa_on and (self.frame + 1) % LFA_PRESS_PERIOD < LFA_PRESS_FRAMES

  def create_adas_drv_interceptor_msgs(self, CS, CC, apply_steer_req, apply_torque):
    hud = CS.msg_161 if self.adas_drv_ccnc else CS.msg_1e0
    lfa_button = self.adas_drv_lfa_press(hud)
    opt_bus = self.CAN.ECAN if self.adas_drv_alt_routing else self.CAN.ACAN

    can_sends = [
      create_intercept_msg(self.packer, opt_bus),
      create_lfa(self.packer, self.CAN, CS.adas_drv_lfa, CC.latActive, apply_steer_req, apply_torque, lfa_button),
      create_lkas(self.packer, self.CP, self.CAN, CS.lkas, apply_steer_req, apply_torque, lfa_button),
    ]

    if self.frame % 5 == 0 and not self.adas_drv_ccnc:
      can_sends.append(create_lfahda_cluster(self.packer, self.CAN, CS.msg_1e0, CC.enabled, self.lfa_icon))
      if CS.adas_drv_1ea:
        can_sends.append(create_adrv_0x1ea(self.packer, self.CAN, CS.adas_drv_1ea, CS.adas_drv_lc_usm, CC.latActive))

    return can_sends
