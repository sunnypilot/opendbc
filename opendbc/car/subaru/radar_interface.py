from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.subaru.values import DBC, CanBus, SubaruFlags


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    if CP.flags & SubaruFlags.PREGLOBAL and CP.openpilotLongitudinalControl:
      self.rcp = CANParser(DBC[CP.carFingerprint][Bus.pt], [("ES_Distance", 20)], CanBus.camera)
      self.trigger_msg = 0x161

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    ret.errors.radarFault = bool(rcp.vl["ES_Distance"]["Cruise_Fault"])
    return ret
