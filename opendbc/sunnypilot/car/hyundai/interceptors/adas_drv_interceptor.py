from enum import IntEnum

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiFlags

from opendbc.sunnypilot.car.hyundai.interceptors.ecu_interceptor import EcuInterceptorBase, \
  EcuInterceptorCarStateBase, EcuInterceptorCarControllerBase, EcuInterceptorRadarInterfaceBase
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LEAD_DISTANCE_MAX, SCC_LAT_POS_OFFSET, SCC_LAT_POS_SCALE
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

SAFETY_MODE_ADAS_SAFETY_HKG_ADAS_DRV_INTERCEPTOR = 5
ADAS_DRV_INTERCEPTOR_PROTOCOL_VERSION = 1
ADAS_INTERCEPTOR_HEARTBEAT_MSG = 0x1258
LFA_PRESS_FRAMES = 2  # 20 ms
LFA_PRESS_PERIOD = 50  # 0.5 s
ADAS_DRV_161_TIMEOUT_FRAMES = 15  # 150 ms
ADAS_DRV_RESUME_FRAMES = 2

# 0x1EA front vehicle slots, little endian bit offsets: 13 bit distance and 8 bit unsigned lateral, both 0.1 m, then
# status (1 or 4 with a car, 0 or 4 empty). (distance, lateral, status, lateral sign to positive right)
ADRV_1EA_FRONT_SLOTS = {
  "FRONT_LEFT": (46, 64, 72, -1),
  "FRONT_RIGHT": (75, 88, 96, 1),
}


def adas_drv_lead_slots(scc_control, adrv_1ea: bytes) -> tuple[tuple[float, float] | None, dict[str, tuple[float, float]]]:
  ecu_lead = None
  if scc_control and scc_control["ACC_ObjDist"] < LEAD_DISTANCE_MAX:
    ecu_lead = (scc_control["ACC_ObjDist"], scc_control["SET_ME_TMP_64"] * SCC_LAT_POS_SCALE + SCC_LAT_POS_OFFSET)

  bits = int.from_bytes(adrv_1ea, "little")
  side_slots = {}
  for slot, (dist, lat, _, sign) in ADRV_1EA_FRONT_SLOTS.items():
    distance = ((bits >> dist) & 0x1FFF) * 0.1
    if distance > 0:
      side_slots[slot] = (distance, sign * ((bits >> lat) & 0xFF) * 0.1)
  return ecu_lead, side_slots


def hide_adrv_1ea_slot(dat: bytearray, slot: str) -> None:
  dist, lat, status, _ = ADRV_1EA_FRONT_SLOTS[slot]
  bits = int.from_bytes(dat, "little")
  bits &= ~((0x1FFF << dist) | (0xFF << lat) | (1 << status))
  dat[:] = bits.to_bytes(len(dat), "little")


class ActvACISta(IntEnum):
  INIT = 0
  INACTIVE = 1
  ACTIVE = 2


class AdasDrvEcuInterceptor(EcuInterceptorBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    self.adas_drv_lfa_on = False
    self.frame = 0
    self.adas_drv_161_counter = None
    self.adas_drv_161_frame = -ADAS_DRV_161_TIMEOUT_FRAMES
    self.adrv_1ea_counter = 0

  @property
  def available(self):
    return self.CP_SP.flags & HyundaiFlagsSP.ADAS_ECU_INTERCEPTOR

  @property
  def trigger_msg(self):
    return 0x1A0

  def update_car_state(self, car_state):
    super().update_car_state(car_state)
    self.frame += 1

  @staticmethod
  def create_lfa_alt(packer, CAN, lat_active, apply_angle, apply_torque):
    values = {
      "ADAS_ActvACISta": ActvACISta.INIT,
      "ADAS_ActvACILvl2Sta": ActvACISta.ACTIVE if lat_active else ActvACISta.INACTIVE,
      "ADAS_StrAnglReqVal": apply_angle,
      "ADAS_ACIAnglTqRedcGainVal": apply_torque if lat_active else 0,
      "FCA_ESA_ActvSta": 0,
      "FCA_ESA_TqBstGainVal": 0,
    }
    return packer.make_can_msg("LFA_ALT", CAN.ECAN, values)

  @staticmethod
  def create_lfa(packer, CAN, adas_drv_lfa, lka_icon_active, lat_active, apply_torque, lfa_button):
    values = {k: v for k, v in adas_drv_lfa.items() if k not in ("CHECKSUM", "COUNTER")}
    values |= {
      "LKA_SysIndReq": 2 if lka_icon_active else 1,
      "StrTqReqVal": apply_torque,
      "ActToiSta": 1 if lat_active else 0,
      "ToiFltSta": 0,
      "LKA_SysWrn": 0,
      "LKA_HndsoffSnd": 0,
      "LKA_StrSnd": 0,
      "FCA_ESA_CtrlSta": 0,
      "Damping_Gain": 100,
      "LFA_BUTTON": 1 if lfa_button else 0,
    }
    return packer.make_can_msg("LFA", CAN.ECAN, values)

  @staticmethod
  def create_lfahda_cluster(packer, CAN, msg_1e0, enabled, lfa_icon):
    values = {k: v for k, v in msg_1e0.items() if k not in ("CHECKSUM", "COUNTER")}
    values |= {"HDA_ICON": 1 if enabled else 0, "LFA_ICON": lfa_icon}
    return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)

  def create_adrv_0x1ea(self, CAN, adas_drv_1ea, lc_usm, lat_active, hidden_slot=None):
    dat = bytearray(adas_drv_1ea)
    if hidden_slot is not None:
      hide_adrv_1ea_slot(dat, hidden_slot)
    dat[2] = self.adrv_1ea_counter
    dat[3] = (dat[3] & 0xE3) | (lc_usm << 2)
    dat[4] = (dat[4] & 0xF8) | int(lat_active)
    crc = hkg_can_fd_checksum(0x1EA, None, dat)
    dat[0], dat[1] = crc & 0xFF, crc >> 8
    self.adrv_1ea_counter = (self.adrv_1ea_counter + 1) % 256
    return CanData(0x1EA, bytes(dat), CAN.ECAN)

  def lfa_press(self, msg_161):
    counter = msg_161.get("COUNTER")
    if counter != self.adas_drv_161_counter:
      if None not in (counter, self.adas_drv_161_counter):
        self.adas_drv_161_frame = self.frame
      self.adas_drv_161_counter = counter
    adas_drv_161_fresh = self.frame - self.adas_drv_161_frame < ADAS_DRV_161_TIMEOUT_FRAMES
    self.adas_drv_lfa_on = self.adas_drv_lfa_on or (adas_drv_161_fresh and msg_161.get("LFA_ICON", 0) != 0)
    return adas_drv_161_fresh and not self.adas_drv_lfa_on and self.frame % LFA_PRESS_PERIOD < LFA_PRESS_FRAMES

  def create_lkas_alt(self, packer, CAN, lkas_alt, press, enabled, apply_angle):
    if not self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
      return []
    values = {k: v for k, v in lkas_alt.items() if k not in ("CHECKSUM", "COUNTER")}
    values.update({
      "LKA_OptUsmSta": 0,
      "LKA_SysIndReq": 2 if enabled else 1,
      "StrTqReqVal": 0,
      "LKA_SysWrn": 0,
      "ActToiSta": 0,
      "LKA_UsmMod": 0,
      "LKA_RcgSta": 0,
      "Damping_Gain": 100,
      "ADAS_StrAnglReqVal": apply_angle,
      "LKAS_ANGLE_ACTIVE": 1,
      "ADAS_ACIAnglTqRedcGainVal": 0,
    })
    values["LFA_BUTTON"] = 1 if press else 0
    return [packer.make_can_msg("LKAS_ALT", CAN.ACAN, values)]

  def create_lkas(self, packer, CAN, lkas, lfa_button, lat_active, apply_torque):
    values = {k: v for k, v in lkas.items() if k not in ("CHECKSUM", "COUNTER")}
    values |= {"StrTqReqVal": apply_torque, "ActToiSta": 1 if lat_active else 0, "LFA_BUTTON": 1 if lfa_button else 0}
    return packer.make_can_msg("LKAS_ALT" if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS", CAN.ACAN, values)

  def create_adas_drv_intercept_msg(self, packer, CAN):
    nav = int(self.CP.openpilotLongitudinalControl)
    values = {
      "REQUESTED_SAFETY_MODE": SAFETY_MODE_ADAS_SAFETY_HKG_ADAS_DRV_INTERCEPTOR,
      "REQUESTED_SAFETY_PARAM": ADAS_DRV_INTERCEPTOR_PROTOCOL_VERSION,
      "FEATURE_1": 1,
      "FEATURE_2": 1,
      "FEATURE_NAV_SEGMENT": nav,
      "FEATURE_NAV_SEGMENT_UPDATE": nav,
      "FEATURE_NAV_SEGMENT_LIMIT": 0,
      "FEATURE_NAV_SUMMARY": 0,
      "FEATURE_NAV_PROFILE": nav,
    }
    return [packer.make_can_msg("ADAS_DRV_INTERCEPT_OPT", CAN.ACAN, values)]


class AdasDrvEcuInterceptorCarState(EcuInterceptorCarStateBase):
  pass


class AdasDrvEcuInterceptorCarController(EcuInterceptorCarControllerBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)
    self.adas_drv_intercepted = bool(self.interceptor.available and CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.adas_drv_angle_steering = self.adas_drv_intercepted and bool(CP_SP.flags & HyundaiFlagsSP.CANFD_ANGLE_STEERING)
    self.adas_drv_resume_frames = 0

  def update_adas_drv_interceptor(self, car_state):
    super().update(car_state)
    if car_state.adas_drv_passthrough:
      self.adas_drv_resume_frames = ADAS_DRV_RESUME_FRAMES
    elif self.adas_drv_resume_frames > 0:
      self.adas_drv_resume_frames -= 1
      if self.adas_drv_angle_steering:
        self.apply_angle_last = car_state.out.steeringAngleDeg
        self.angle_filter.x = self.apply_angle_last
      else:
        self.apply_torque_last = 0

  def create_adas_drv_steering(self, CS, CC, apply_steer_req, apply_torque):
    press = self.interceptor.lfa_press(CS.msg_161 if self.ccnc_hud else CS.msg_1e0)
    if self.adas_drv_angle_steering:
      steer = [] if CS.adas_drv_passthrough else [self.interceptor.create_lfa_alt(self.packer, self.CAN, apply_steer_req, self.apply_angle_last, apply_torque)]
      return steer + self.interceptor.create_lkas_alt(self.packer, self.CAN, CS.lkas, press, CC.enabled, self.apply_angle_last)
    else:
      steer = [] if CS.adas_drv_passthrough else [self.interceptor.create_lfa(self.packer, self.CAN, CS.adas_drv_lfa, CC.latActive, apply_steer_req,
                                                                              apply_torque, press)]
      return steer + [self.interceptor.create_lkas(self.packer, self.CAN, CS.lkas, press, apply_steer_req, apply_torque)]

  def initialize(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> AdasDrvEcuInterceptor:
    """
      This method is invoked to initialize the ESCC object.
      It should be called before any other methods are invoked.
    """
    return AdasDrvEcuInterceptor(CP, CP_SP)


class AdasDrvEcuInterceptorRadarInterface(EcuInterceptorRadarInterfaceBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    super().__init__(CP, CP_SP)

  def initialize(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> AdasDrvEcuInterceptor:
    """
      This method is invoked to initialize the ESCC object.
      It should be called before any other methods are invoked.
    """
    return AdasDrvEcuInterceptor(CP, CP_SP)
