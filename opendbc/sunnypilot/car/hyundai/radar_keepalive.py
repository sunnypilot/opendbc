"""
Radar keep-alive for HDA II cars (CAN FD, LKA steering) on openpilot longitudinal. Experimental, off by default.

openpilot longitudinal silences the ADAS Driving ECU (UDS, 0x730). One of the messages that ECU sends is ADRV_0x51 on the
ADAS bus (A-CAN, 100 Hz): the car's gear and motion (speed, steering angle, yaw rate, turn radius) relayed to the front
radar and camera. openpilot keeps sending ADRV_0x51 to keep the car happy, but empty. On a 2022 Kia EV6 the front radar
then sends its track list (0x210-0x21F) empty on every drive; with the ECU on, 91% of its frames carry tracks. sunnypilot
found the same ("the radar stops sending tracks without the ADAS ECU keeping it alive") and keeps radar tracks off
whenever the ECU is silenced. This fills ADRV_0x51 the way the ECU does, to find out whether that is what the radar is
missing.

The values were read from the ECU on a 2022 Kia EV6 (see ADRV_0x51 in _hyundai_canfd_common.dbc). Even
with the ECU on, the radar sends no tracks outside Drive: it starts ~0.7 s after the shift into Drive, which the ECU
reports in GEAR_STATE. Yaw rate is the car's IMU (IMU_01_10ms) as is, steering angle and speed are carState's, the turn
radius is speed over the IMU's yaw rate, and the status bytes that aren't understood are sent as the ECU sends them idle.
"""
import math


from opendbc.car import DT_CTRL, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

GearShifter = structs.CarState.GearShifter

PARAM = "HyundaiRadarKeepAlive"
IMU_MSG = "IMU_01_10ms"
IMU_STALE_FRAMES = 10  # CarState updates (100 Hz) without a new IMU frame before the yaw rate falls back to the steering
# IMU_YawRtVal's invalid value (raw 0xFFFF; the valid range ends at 0xFFFE = 163.83 deg/s). IMU_YawSigSta is non-zero on a
# yaw rate failure (bit 0) or while initializing (bit 1; on the EV6 the first ~0.5 s of most drives)
IMU_YAW_RATE_INVALID = 163.835

# GEAR_STATE: 0x09 in Drive, 0x08 in Park and Reverse (EV6 drives with the ECU on, sampled at 10 Hz: 99% of 50,298 Drive samples,
# 100% of 7,865 P/R; 0x08 for ~0.5 s after a shift into Drive, 0x05 ~1% of Drive) and in Neutral (12 of 14 frames on six
# segments, 0x04 the rest). The EV6 only has P/R/N/D; the other forward gears are taken as Drive, as the radar tracks only
# with 0x09
GEAR_STATE_DRIVE, GEAR_STATE_OTHER = 0x09, 0x08
FORWARD_GEARS = (GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.brake, GearShifter.eco,
                 GearShifter.manumatic)
# TURN_RADIUS (m, positive left): the ECU sends +-8191 driving straight, -8192 at a standstill, and never under 10 m
TURN_RADIUS_MAX, TURN_RADIUS_STOPPED, TURN_RADIUS_MIN = 8191, -8192, 10
TURN_RADIUS_STOPPED_SPEED = 0.05  # m/s; below it the ECU sends TURN_RADIUS_STOPPED (20 of 22 samples) even before standstill
# low-pass on the yaw rate for TURN_RADIUS: of 0.2, 0.5 and 1 s and 0.1-0.3 deg/s deadbands, 0.5 s came closest to the ECU
# (median curvature error 1.4e-4 /m vs 2.4e-4 unfiltered, over 33 segments)
TURN_RADIUS_YAW_TAU = 0.5
# three status bytes that vary together like a record of something; these are their idle values (Park 100%, Drive 60%)
NEW_SIGNAL_2, NEW_SIGNAL_3, NEW_SIGNAL_4 = 0xFF, 0x00, 0xFF


def radar_keepalive_available(CP: structs.CarParams) -> bool:
  """openpilot longitudinal on an HDA II car: the ADAS Driving ECU is silenced and openpilot sends ADRV_0x51."""
  return bool(CP.brand == "hyundai" and CP.flags & HyundaiFlags.CANFD and CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and
              CP.openpilotLongitudinalControl)


def radar_keepalive_enabled(CP_SP: structs.CarParamsSP) -> bool:
  return bool(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE)


def kinematic_yaw_rate(CP: structs.CarParams, v_ego: float, steering_angle_deg: float, reverse: bool = False) -> float:
  """deg/s from the steering angle, positive left: the fallback while the car's IMU isn't heard. v_ego is a speed (not
  signed), so in reverse the yaw is turned around."""
  curvature = math.tan(math.radians(steering_angle_deg) / CP.steerRatio) / CP.wheelbase
  return math.degrees(abs(v_ego) * curvature) * (-1. if reverse else 1.)


class ImuYawRate:
  """The car's own yaw rate (IMU_01_10ms, E-CAN), or the steering estimate while it isn't coming in or the IMU flags it
  failed or initializing; and a low-passed copy for the turn radius."""

  def __init__(self):
    self.last_ts = 0
    self.last_counter = -1
    self.stale = IMU_STALE_FRAMES
    self.filtered = FirstOrderFilter(0., TURN_RADIUS_YAW_TAU, DT_CTRL)

  def update(self, cp, CP: structs.CarParams, v_ego: float, steering_angle_deg: float, reverse: bool = False) -> float:
    # a new frame, with a new alive counter: the IMU repeating one frame is as stale as one not heard (its CRC and counter
    # aren't the parser's CHECKSUM and COUNTER, so it doesn't check them)
    ts, counter = cp.ts_nanos[IMU_MSG]["IMU_YawRtVal"], cp.vl[IMU_MSG]["IMU_AlvCnt1Val"]
    fresh = ts != self.last_ts and counter != self.last_counter
    self.stale = 0 if fresh else min(self.stale + 1, IMU_STALE_FRAMES)
    self.last_ts, self.last_counter = ts, counter
    imu_yaw_rate = float(cp.vl[IMU_MSG]["IMU_YawRtVal"])
    imu_valid = cp.vl[IMU_MSG]["IMU_YawSigSta"] == 0 and imu_yaw_rate < IMU_YAW_RATE_INVALID - 0.001
    if ts == 0 or self.stale >= IMU_STALE_FRAMES or not imu_valid:
      yaw_rate = kinematic_yaw_rate(CP, v_ego, steering_angle_deg, reverse)
    else:
      yaw_rate = imu_yaw_rate
    self.filtered.update(yaw_rate)
    return yaw_rate


def turn_radius(v_ego: float, yaw_rate_deg: float, standstill: bool) -> int:
  """The ECU's TURN_RADIUS: m, positive left, +-TURN_RADIUS_MAX straight, TURN_RADIUS_STOPPED stopped or crawling,
  never tighter than TURN_RADIUS_MIN."""
  v = abs(v_ego)
  if standstill or v < TURN_RADIUS_STOPPED_SPEED:
    return TURN_RADIUS_STOPPED
  yaw = math.radians(yaw_rate_deg)
  if abs(yaw) * TURN_RADIUS_MAX <= v:
    return TURN_RADIUS_MAX if yaw >= 0. else -TURN_RADIUS_MAX
  return int(math.copysign(max(round(v / abs(yaw)), TURN_RADIUS_MIN), yaw))


def adrv_0x51_values(v_ego: float, steering_angle_deg: float, yaw_rate_deg: float, radius_yaw_rate_deg: float,
                     standstill: bool, gear: GearShifter) -> dict[str, float]:
  """ADRV_0x51's signals as the ADAS Driving ECU sends them (CHECKSUM and COUNTER are the packer's). radius_yaw_rate_deg is
  the low-passed yaw rate (ImuYawRate.filtered) the turn radius is figured from."""
  # VEHICLE_SPEED as the packer rounds it (0.01 m/s), so VEHICLE_SPEED_INT is the same speed rounded down, as the ECU sends
  v_centi = min(math.floor(max(v_ego, 0.) * 100. + 0.5), 65535)
  v = v_centi / 100.
  return {
    "GEAR_STATE": GEAR_STATE_DRIVE if gear in FORWARD_GEARS else GEAR_STATE_OTHER,
    "YAW_RATE": min(max(yaw_rate_deg, -327.68), 327.67),
    "STEERING_ANGLE": min(max(steering_angle_deg, -3276.8), 3276.7),
    "VEHICLE_SPEED": v,
    "TURN_RADIUS": turn_radius(v, radius_yaw_rate_deg, standstill),
    "NEW_SIGNAL_2": NEW_SIGNAL_2,
    "NEW_SIGNAL_4": NEW_SIGNAL_4,
    "NEW_SIGNAL_3": NEW_SIGNAL_3,
    "VEHICLE_SPEED_INT": min(v_centi // 100, 255),
    "STANDSTILL": int(standstill),
    "SET_ME_10": 0x10,
  }
