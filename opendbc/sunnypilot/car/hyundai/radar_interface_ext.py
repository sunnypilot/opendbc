from opendbc.can.parser import CANParser
from opendbc.car import structs, Bus
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.escc import EsccRadarInterfaceBase
from opendbc.car.carlog import carlog
from opendbc.sunnypilot.car.hyundai.radar_keepalive import RADAR_TRACK_ADDRS, TrackInfo, radar_keepalive_tracks_enabled, \
  radar_lat_sign, radar_tracks_can_parser, update_radar_tracks

# without a radar cycle (~every 50 ms) for this long, radard gets empty radar data at its usual 20 Hz. Past a cycle or
# two late or lost, which would only cost every track its identity; well inside radard's 0.5 s for its input
RADAR_SILENT_NS = 200_000_000
RADAR_EMPTY_NS = 50_000_000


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
    self.track_info: dict[int, TrackInfo] = {}
    self.radar_nanos: int | None = None  # CAN time of the last radar cycle (or of the first CAN seen)
    self.empty_nanos = 0  # and of the last empty radar data sent for a silent radar
    self.tracks_valid = False  # a valid cycle seen since the last invalid one (no warning before the first)
    self.lat_sign = radar_lat_sign(CP.carFw)  # the flag is only set with a known sign (radar_tracks_supported)

  @property
  def use_keepalive_tracks(self) -> bool:
    # the front radar's track list, brought back by the radar keep-alive on HDA II openpilot longitudinal
    return radar_keepalive_tracks_enabled(self.CP_SP) and self.lat_sign is not None

  @property
  def use_radar_interface_ext(self) -> bool:
    return self.use_keepalive_tracks or self.use_escc or self.CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC)

  def _new_track_id(self) -> int:
    self.track_id += 1
    return self.track_id - 1

  def update_keepalive_tracks(self, rcp: CANParser) -> structs.RadarDataT:
    # the tracks only refine the camera's leads (radard has no radar-only lead for them). When they're invalid,
    # radard goes on with the camera alone: no tracks and no CAN error, which would disengage openpilot longitudinal
    ret = structs.RadarData()
    if not rcp.can_valid:
      if self.tracks_valid:
        carlog.warning("radar keep-alive: front radar tracks invalid, camera only")
      self.tracks_valid = False
      self.pts.clear()
      self.track_info.clear()
      return ret
    self.tracks_valid = True
    ret.points = update_radar_tracks(rcp, self.pts, self.track_info, self._new_track_id, self.lat_sign)
    return ret

  def keepalive_tracks_when_silent(self, ret: structs.RadarDataT | None, can_strings) -> structs.RadarDataT | None:
    # while the radar sends nothing, radard still gets (empty) radar data at its usual 20 Hz: with none,
    # radarState goes invalid, which disengages too. Timed by the CAN's own clock
    if not can_strings:
      return ret
    now = can_strings[-1][0]
    if ret is not None or self.radar_nanos is None:
      self.radar_nanos = self.empty_nanos = now
      return ret
    if now - self.radar_nanos > RADAR_SILENT_NS and now - self.empty_nanos >= RADAR_EMPTY_NS:
      if self.tracks_valid:
        carlog.warning("radar keep-alive: front radar silent, camera only")
      self.tracks_valid = False
      self.empty_nanos = now
      self.pts.clear()
      self.track_info.clear()
      return structs.RadarData()
    return None

  def get_msg_src(self) -> str:
    if self.use_escc:
      return "ESCC"
    return "SCC_CONTROL" if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else "SCC11"

  def get_radar_ext_can_parser(self) -> CANParser | None:
    if self.use_keepalive_tracks:
      return radar_tracks_can_parser(self.CP)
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
    if self.use_keepalive_tracks:
      return RADAR_TRACK_ADDRS[-1]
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
