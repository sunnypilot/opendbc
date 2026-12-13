"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import NamedTuple

from opendbc.can.dbc import SignalType
from opendbc.can.parser import CANParser
from opendbc.car import structs, Bus
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.escc import EsccRadarInterfaceBase
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP


class RadarTrackLayout(NamedTuple):
  dbc: str
  addrs: range
  size: int
  slots: tuple[str, ...]
  state: str
  valid_states: tuple[int, ...]
  lat_sign: float  # yRel is positive left


# 3 = measured, 4 = coasted
LAYOUT_3A5 = RadarTrackLayout("hyundai_radar_3a5_3c4_generated", range(0x3A5, 0x3A5 + 32), 24, ("",), "STATE", (3, 4), 1.0)
# 2 = measured, 3 = coasted; LAT_DIST sign differs by radar
LAYOUT_210 = RadarTrackLayout("hyundai_radar_210_21f_generated", range(0x210, 0x210 + 16), 32, ("1_", "2_"), "STATE_ALT", (2, 3), 1.0)

# only these platforms may use tracks, each validated against the radar's own lead
RADAR_TRACK_LAYOUTS: dict[str, tuple[RadarTrackLayout, ...]] = {
  CAR.GENESIS_GV80_2025: (LAYOUT_3A5,),
  CAR.HYUNDAI_IONIQ_5_PE: (LAYOUT_3A5,),
  CAR.HYUNDAI_SONATA_2024: (LAYOUT_3A5,),
  CAR.HYUNDAI_TUCSON_4TH_GEN: (LAYOUT_210._replace(lat_sign=-1.0),),
  CAR.HYUNDAI_IONIQ_5: (LAYOUT_210, LAYOUT_3A5),  # 2022: 210, Ioniq 5 N: 3A5
}


def disables_ecu_for_long(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> bool:
  return CP.openpilotLongitudinalControl and not ((CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)) or
                                                  (CP_SP.flags & (HyundaiFlagsSP.ENHANCED_SCC | HyundaiFlagsSP.ADAS_ECU_INTERCEPTOR)))


def detect_radar_tracks(CP: structs.CarParams, CP_SP: structs.CarParamsSP, fingerprint: dict[int, dict[int, int]], bus: int) -> None:
  # the radar stops sending tracks without the ADAS ECU keeping it alive
  if disables_ecu_for_long(CP, CP_SP):
    return

  matches = [layout for layout in RADAR_TRACK_LAYOUTS.get(CP.carFingerprint, ())
             if all(fingerprint[bus].get(addr) == layout.size for addr in layout.addrs)]
  if len(matches) != 1:
    return

  CP_SP.flags |= HyundaiFlagsSP.RADAR_TRACKS.value
  if matches[0].dbc == LAYOUT_3A5.dbc:
    CP_SP.flags |= HyundaiFlagsSP.RADAR_TRACKS_3A5.value
  CP.radarUnavailable = False


def radar_track_layout(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> RadarTrackLayout | None:
  if not CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS:
    return None
  dbc = LAYOUT_3A5.dbc if CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS_3A5 else LAYOUT_210.dbc
  return next((layout for layout in RADAR_TRACK_LAYOUTS.get(CP.carFingerprint, ()) if layout.dbc == dbc), None)


def _decode_only(cp: CANParser, signals: tuple[str, ...]) -> CANParser:
  # ~0.7 ms device per radar update without this; the wide CAN FD frames carry signals we never read
  for state in cp.message_states.values():
    state.signals = [s for s in state.signals if s.name in signals or s.type != SignalType.DEFAULT]
  return cp


class RadarInterfaceExt(EsccRadarInterfaceBase):
  msg_src: str
  trigger_msg: int
  rcp: CANParser | None
  pts: dict[int, structs.RadarData.RadarPoint]

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    EsccRadarInterfaceBase.__init__(self, CP, CP_SP)
    self.CP = CP
    self.CP_SP = CP_SP

    self.track_id = 0
    self.layout = radar_track_layout(CP, CP_SP)

  @property
  def use_radar_tracks(self) -> bool:
    return self.layout is not None

  @property
  def use_radar_interface_ext(self) -> bool:
    return self.use_escc or self.use_radar_tracks or self.CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC)

  def get_msg_src(self) -> str:
    if self.use_escc:
      return "ESCC"
    return "SCC_CONTROL" if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else "SCC11"

  def get_radar_ext_can_parser(self) -> CANParser | None:
    if self.use_radar_tracks:
      layout = self.layout
      messages = [(f"RADAR_TRACK_{addr:x}", 20) for addr in layout.addrs]
      cp = CANParser(layout.dbc, messages, CanBus(self.CP).ACAN)
      signals = tuple(slot + sig for slot in layout.slots for sig in (layout.state, "LONG_DIST", "LAT_DIST", "REL_SPEED"))
      return _decode_only(cp, signals)

    if self.ESCC.enabled:
      lead_src, bus = "ESCC", 0
    elif self.CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC):
      lead_src = "SCC_CONTROL" if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else "SCC11"
      bus = CanBus(self.CP).CAM if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else 2
    else:
      return None

    messages = [(lead_src, 50)]
    return CANParser(DBC[self.CP.carFingerprint][Bus.pt], messages, bus)

  def get_trigger_msg(self, default_trigger_msg) -> int:
    if self.use_radar_tracks:
      return self.layout.addrs[-1]
    if self.ESCC.enabled:
      return self.ESCC.trigger_msg
    if self.CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC):
      return 0x1A0 if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else 0x420
    return default_trigger_msg

  def initialize_radar_ext(self, default_trigger_msg) -> None:
    if self.ESCC.enabled:
      self.use_escc = True

    self.rcp = self.get_radar_ext_can_parser()
    self.trigger_msg = self.get_trigger_msg(default_trigger_msg)

  def update_ext(self, rcp: CANParser, ret: structs.RadarData) -> structs.RadarData:
    if not rcp.can_valid:
      ret.errors.canError = True
      return ret

    if self.use_radar_tracks:
      return self.update_radar_tracks(rcp, ret)

    for ii in range(1):
      msg_src = self.get_msg_src()
      msg = rcp.vl[msg_src]

      if ii not in self.pts:
        self.pts[ii] = structs.RadarData.RadarPoint()
        self.pts[ii].trackId = self.track_id
        self.track_id += 1

      valid = msg['ACC_ObjDist'] < 204.6 if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else msg['ACC_ObjStatus']
      if valid:
        self.pts[ii].dRel = msg['ACC_ObjDist']
        self.pts[ii].yRel = float('nan')  # FIXME-SP: Only some cars have lateral position from SCC
        self.pts[ii].vRel = msg['ACC_ObjRelSpd']

      else:
        del self.pts[ii]

    ret.points = list(self.pts.values())
    return ret

  def update_radar_tracks(self, rcp: CANParser, ret: structs.RadarData) -> structs.RadarData:
    layout = self.layout
    for addr in layout.addrs:
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      for i, slot in enumerate(layout.slots):
        key = addr * len(layout.slots) + i

        if msg[f"{slot}{layout.state}"] not in layout.valid_states:
          self.pts.pop(key, None)
          continue

        if key not in self.pts:
          self.pts[key] = structs.RadarData.RadarPoint()
          self.pts[key].trackId = self.track_id
          self.track_id += 1

        self.pts[key].dRel = msg[f"{slot}LONG_DIST"]
        self.pts[key].yRel = layout.lat_sign * msg[f"{slot}LAT_DIST"]
        self.pts[key].vRel = msg[f"{slot}REL_SPEED"]

    ret.points = list(self.pts.values())
    return ret
