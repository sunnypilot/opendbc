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

With it, on the EV6's road test the radar sent tracks in 99-100% of Drive frames again. A second param,
HyundaiRadarKeepAliveTracks, also reads them as openpilot's radar: sunnypilot's 0x210-0x21F layout (hyundai_radar_210_21f.py),
checked on the EV6 against the ECU's own lead (distance 0.15-0.25 m, rel speed 0.05 m/s p50) and the camera's (lateral
positive left). It changes how radard picks leads, so it is its own opt-in, and only on a car whose tracks were checked
(RADAR_TRACK_CARS) with a front radar whose lateral sign is known (radar_lat_sign).
"""
import math

from collections.abc import Callable
from typing import NamedTuple

from opendbc.can import CANParser
from opendbc.can.dbc import SignalType
from opendbc.car import DT_CTRL, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

Ecu = structs.CarParams.Ecu
GearShifter = structs.CarState.GearShifter

PARAM = "HyundaiRadarKeepAlive"
TRACKS_PARAM = "HyundaiRadarKeepAliveTracks"  # also read the radar's tracks (implies the keep-alive where they can be read)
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


# the front radar's track list: 16 messages of two 16-byte slots (sunnypilot's hyundai_radar_210_21f.py), ~20 Hz on A-CAN
RADAR_TRACKS_DBC = "hyundai_radar_210_21f_generated"
RADAR_TRACK_ADDRS = range(0x210, 0x210 + 16)
RADAR_TRACK_MSG_LEN = 32
RADAR_TRACK_SLOTS = ("1_", "2_")
RADAR_TRACK_SIGNALS = ("STATE_ALT", "LONG_DIST", "LAT_DIST", "REL_SPEED", "RCS", "TRACK_QUALITY", "MOTION_STATE")
STATE_MEASURED, STATE_COASTED = 2, 3  # STATE_ALT: 0 empty, 1 tentative, 2 measured, 3 coasted (predicted)
# MOTION_STATE: 0 unknown, 1 stationary, 2 moving. On the EV6's radar a target seen moving almost always stays 2 after it
# stops (97-99.9% of frames in EV6 logs); objects first seen stopped are 0 or 1
MOTION_MOVING = 2
# weak clutter: a track the radar doesn't call moving, with TRACK_QUALITY below MIN_TRACK_QUALITY and RCS below
# MIN_CLUTTER_RCS, isn't published. TRACK_QUALITY p50 97 is for cars the ADAS ECU locked onto, mostly moving; a non-moving
# track's hovers near 35 (the test frames: a stopped car 37, roadside clutter 33-35, clutter going 13-15 -> 33-35 from one
# cycle to the next), so for non-moving tracks this is in effect RCS < 0 plus a TRACK_QUALITY dip. On EV6 drives those
# are mostly stationary clutter (fences, curbs, road markings): a fence radard made a stopped lead at an intersection had
# MOTION_STATE 1, TRACK_QUALITY 12-34 and RCS -26..-18. A stopped queue at 90-130 m (TRACK_QUALITY 36-40, RCS +6..+27)
# passes. Only MOTION_STATE 2 is exempt: a weak target not classified moving (0, e.g. a new track; 1; or 3 "stopped",
# which other radars with this layout send) is hidden as well, a pedestrian, cyclist or motorcycle included; radard then
# has the camera's lead alone for it. A non-moving track flips between hidden and published on 5.6% of consecutive cycles
# in EV6 logs: each time it comes back radard starts a new Track (its filter restarts), though it keeps its trackId in
# pts. Weak clutter hides no second return (is_second_return)
MIN_TRACK_QUALITY = 35
MIN_CLUTTER_RCS = 0.0
# a radar cycle's 16 messages come in a burst: each within 12 ms of its last, 0x21F (EV6 logs: p99 11 ms), cycles 50 ms apart
# (p1 41; a message missed once is 40-66 ms old at the next 0x21F). A message read (checksum and counter good) within
# RADAR_MSG_HOLD_NS is read as usual, so one missed once still gives its tracks: radard drops a track missing from a cycle,
# its filter (vLeadK, aLeadK) with it, and they still hide their second returns. Older, its tracks are gone: no frozen
# tracks for the parser's ~0.6 s timeout, nor old ones after a silence
RADAR_MSG_HOLD_NS = 80_000_000
# a car often makes a second track about a car length behind its rear (EV6 drives with the ECU on: in 16% of frames with a track on
# the ADAS ECU's lead, another trailed it at the same rel speed and lateral position, offsets clustered at 3.5-5 m, p50
# 4.2). radard can match the camera's lead to it and read the car ~4 m farther than it is, so it isn't published. It is much
# weaker than the car: RCS p50 -14 vs 8, the car stronger in 96% of 1,116 pairs (difference p10 6.5, p50 22). Only a
# measured track clearly stronger than one behind it hides it: never a real car behind a weak road marking or a coasted
# (predicted) track
TWIN_MAX_OFFSET, TWIN_MAX_DV, TWIN_MAX_DY, TWIN_MIN_RCS_DIFF = 6.0, 0.5, 1.0, 5  # m, m/s, m, RCS units


# the cars whose track list was checked with the keep-alive: the EV6 (against the ADAS ECU's own lead and the camera's).
# sunnypilot reads the same layout without the keep-alive on camera SCC cars (hkg-canfd-radar-tracks); the HDA II versions
# of those cars, with the keep-alive, aren't checked
RADAR_TRACK_CARS = frozenset({CAR.KIA_EV6})


def radar_keepalive_available(CP: structs.CarParams) -> bool:
  """openpilot longitudinal on an HDA II car: the ADAS Driving ECU is silenced and openpilot sends ADRV_0x51."""
  return bool(CP.brand == "hyundai" and CP.flags & HyundaiFlags.CANFD and CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and
              CP.openpilotLongitudinalControl)


def radar_keepalive_enabled(CP_SP: structs.CarParamsSP) -> bool:
  return bool(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE)


def radar_keepalive_tracks_enabled(CP_SP: structs.CarParamsSP) -> bool:
  return bool(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS)


def radar_lat_sign(car_fw: list[structs.CarParams.CarFw]) -> float | None:
  """LAT_DIST's sign for radard's yRel (positive left), from the front radar's firmware: it differs between radars.
  "CV1_ RDR ..." radars (EV6; checked against the camera) send it positive left, "NX4__ ..." ones positive right (found by
  sunnypilot, hkg-canfd-radar-tracks). None for a radar not known, or firmware that disagrees: then no tracks."""
  signs = set()
  for fw in car_fw:
    if fw.ecu != Ecu.fwdRadar or not fw.fwVersion.startswith(b"\xf1\x00"):
      continue  # the EV6 also logs its radar's reply to the manufacturing date request (b"\xf1\x8b...")
    tokens = fw.fwVersion[2:].split()
    if len(tokens) > 1 and tokens[1] == b"RDR":
      signs.add(1.)
    elif tokens and tokens[0].endswith(b"__"):
      signs.add(-1.)
    else:
      return None
  return signs.pop() if len(signs) == 1 else None


def radar_tracks_supported(CP: structs.CarParams) -> bool:
  """The track list may be read as openpilot's radar on this car: its tracks were checked and its radar's sign is known."""
  return CP.carFingerprint in RADAR_TRACK_CARS and radar_lat_sign(CP.carFw) is not None


def radar_tracks_in_fingerprint(fingerprint: dict[int, dict[int, int]], bus: int) -> bool:
  """All of the track list's messages, at their length, on the radar's bus. The radar sends them (empty) from power-on."""
  return all(fingerprint.get(bus, {}).get(addr) == RADAR_TRACK_MSG_LEN for addr in RADAR_TRACK_ADDRS)


def radar_tracks_can_parser(CP: structs.CarParams) -> CANParser:
  cp = CANParser(RADAR_TRACKS_DBC, [(f"RADAR_TRACK_{addr:x}", 20) for addr in RADAR_TRACK_ADDRS], CanBus(CP).ACAN)
  # decode only what's read (and the checksum and counter, which are checked): a frame carries ~30 signals per slot
  keep = {slot + sig for slot in RADAR_TRACK_SLOTS for sig in RADAR_TRACK_SIGNALS}
  for state in cp.message_states.values():
    state.signals = [s for s in state.signals if s.name in keep or s.type != SignalType.DEFAULT]
  return cp


class TrackInfo(NamedTuple):
  rcs: float
  measured: bool
  quality: int = MIN_TRACK_QUALITY
  motion_state: int = 0


def is_weak_clutter(info_entry: TrackInfo) -> bool:
  """A weak track the radar doesn't call moving (MOTION_STATE != 2), below both floors: stationary clutter (curbs, fences,
  road markings), but also any weak target not classified moving, a vulnerable road user included. Kept in pts (its
  trackId stays), not published."""
  return info_entry.motion_state != MOTION_MOVING and info_entry.quality < MIN_TRACK_QUALITY and info_entry.rcs < MIN_CLUTTER_RCS


def is_second_return(key: int, pts: dict[int, structs.RadarData.RadarPoint], info: dict[int, TrackInfo]) -> bool:
  """A second return from a nearer track's object: up to TWIN_MAX_OFFSET behind a measured non-clutter track with the
  same rel speed and lateral, and clearly weaker than it."""
  pt, rcs = pts[key], info[key].rcs
  return any(info[k].measured and not is_weak_clutter(info[k]) and 0. < pt.dRel - o.dRel <= TWIN_MAX_OFFSET and
             abs(pt.vRel - o.vRel) <= TWIN_MAX_DV and abs(pt.yRel - o.yRel) <= TWIN_MAX_DY and
             info[k].rcs >= rcs + TWIN_MIN_RCS_DIFF for k, o in pts.items() if k != key)


def update_radar_tracks(rcp: CANParser, pts: dict[int, structs.RadarData.RadarPoint], info: dict[int, TrackInfo],
                        new_track_id: Callable[[], int], lat_sign: float) -> list[structs.RadarData.RadarPoint]:
  """One point per slot while it holds a measured or coasted track; a slot that empties and fills again gets a new
  trackId. On the EV6's drives with the ECU on no slot changed object while valid (1.57 M consecutive updates checked). Returns the
  points to publish: all but weak clutter and second returns (both kept in pts, so their trackIds stay)."""
  now = rcp.ts_nanos[RADAR_TRACK_ADDRS[-1]]["1_STATE_ALT"]
  for addr in RADAR_TRACK_ADDRS:
    msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]
    age = now - rcp.ts_nanos[addr]["1_STATE_ALT"]
    keys = [(addr - RADAR_TRACK_ADDRS[0]) * len(RADAR_TRACK_SLOTS) + i for i in range(len(RADAR_TRACK_SLOTS))]
    if age > RADAR_MSG_HOLD_NS:
      for k in keys:
        pts.pop(k, None)
        info.pop(k, None)
      continue
    for key, slot in zip(keys, RADAR_TRACK_SLOTS, strict=True):
      state = msg[f"{slot}STATE_ALT"]
      if state not in (STATE_MEASURED, STATE_COASTED):
        pts.pop(key, None)
        info.pop(key, None)
        continue

      pt = pts.get(key)
      if pt is None:
        pt = pts[key] = structs.RadarData.RadarPoint()
        pt.trackId = new_track_id()
      pt.dRel = msg[f"{slot}LONG_DIST"]
      pt.yRel = lat_sign * msg[f"{slot}LAT_DIST"]  # positive left, as radard's yRel (radar_lat_sign)
      pt.vRel = msg[f"{slot}REL_SPEED"]
      # radard (StickyMatch) holds a lead's track only while the radar measures it, not while it predicts it (coasted).
      # The schema keeps the flag only under `deprecated`: upstream stopped reading it; it still goes through radarTracks
      pt.deprecated.measured = state == STATE_MEASURED
      info[key] = TrackInfo(msg[f"{slot}RCS"], state == STATE_MEASURED, int(msg[f"{slot}TRACK_QUALITY"]),
                            int(msg[f"{slot}MOTION_STATE"]))

  return [pt for key, pt in pts.items() if not is_weak_clutter(info[key]) and not is_second_return(key, pts, info)]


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
