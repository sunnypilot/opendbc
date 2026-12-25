from opendbc.can import CANParser
from opendbc.car.common.conversions import Conversions as CV


def get_speed_limit(cp_cam: CANParser) -> float:
  msg = "Traffic_RecognitnData"
  timestamp = cp_cam.ts_nanos.get(msg, {}).get("TsrVLim1MsgTxt_D_Rq", 0)
  # Optional 1 Hz message: expire after two missed updates, using the CAN clock.
  if not timestamp or not 0 <= cp_cam._last_update_nanos - timestamp < 2_000_000_000:
    return 0.

  tsr = cp_cam.vl[msg]
  limit = tsr["TsrVLim1MsgTxt_D_Rq"]
  # Fusion, camera or navigation. Exclude message labels and cancellation codes.
  if tsr["TsrStatMsgTxt_D_Rq"] not in (2, 3, 4) or not 15 <= limit <= 250:
    return 0.

  unit = tsr["TsrVlUnitMsgTxt_D_Rq"]
  if unit == 1:
    return limit * CV.KPH_TO_MS
  if unit == 2:
    return limit * CV.MPH_TO_MS
  return 0.
