"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.radar_keepalive import IMU_MSG, IMU_STALE_FRAMES, IMU_YAW_RATE_INVALID, PARAM, TURN_RADIUS_MAX, \
  TURN_RADIUS_MIN, TURN_RADIUS_STOPPED, TURN_RADIUS_YAW_TAU, GearShifter, ImuYawRate, adrv_0x51_values, kinematic_yaw_rate, turn_radius
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from opendbc.sunnypilot.car.interfaces import _initialize_hyundai_radar_keepalive, setup_interfaces

Ecu = structs.CarParams.Ecu
DBC_PT = DBC[CAR.KIA_EV6][Bus.pt]
ADRV_0x51 = 0x51

# the ADAS Driving ECU's own frames, a 2023 Kia EV6 drive (openpilot longitudinal off), in Drive: (frame, carState
# vEgo, steeringAngleDeg, IMU_01_10ms yaw rate, the ECU's turn radius)
ECU_FRAMES = [
  ("57d5c809320013000406000 0d00cffff00000f00000000000000000010000000", 15.40, 1.9, 0.50, 3280),
  ("2e314b0911fddcfc9c010000d13fffff0000040000000000000000001000000 0", 4.12, -80.4, -7.51, -47),
]


def parser(bus):
  return CANParser(DBC_PT, [("ADRV_0x51", 100)], bus)


def decode(dat: bytes, bus=0):
  p = parser(bus)
  p.update([(1000, [CanData(ADRV_0x51, dat, bus)])])
  return p.vl["ADRV_0x51"]


def hda2_params(alpha_long=True):
  fingerprint = gen_empty_fingerprint()
  fingerprint[CanBus(None, fingerprint).CAM] = {0x50: 16}  # the camera's LKAS: LKA steering (HDA II)
  car_fw = [structs.CarParams.CarFw(ecu=Ecu.adas, fwVersion=b"", address=0x730, subAddress=0)]
  CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, car_fw, alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.KIA_EV6, fingerprint, car_fw, alpha_long, False, False)
  return CP, CP_SP


def hda2_interface(alpha_long=True, keepalive=True):
  CP, CP_SP = hda2_params(alpha_long)
  _initialize_hyundai_radar_keepalive(CP, CP_SP, {PARAM: "1" if keepalive else "0"})
  return CarInterface(CP, CP_SP)


class TestAdrv0x51(unittest.TestCase):
  def test_ecu_frames_decode(self):
    for frame, v, steer, yaw, radius in ECU_FRAMES:
      dat = bytes.fromhex(frame.replace(" ", ""))
      self.assertEqual(hkg_can_fd_checksum(ADRV_0x51, None, bytearray(dat)), dat[0] | dat[1] << 8)
      vl = decode(dat)
      self.assertAlmostEqual(vl["VEHICLE_SPEED"], v, delta=0.01)
      self.assertEqual(vl["VEHICLE_SPEED_INT"], math.floor(v))
      self.assertAlmostEqual(vl["STEERING_ANGLE"], steer, delta=0.05)
      self.assertAlmostEqual(vl["YAW_RATE"], yaw, delta=0.15)
      self.assertEqual(vl["GEAR_STATE"], 0x09)
      self.assertEqual(vl["TURN_RADIUS"], radius)
      self.assertEqual((vl["NEW_SIGNAL_2"], vl["NEW_SIGNAL_3"], vl["NEW_SIGNAL_4"]), (0xFF, 0x00, 0xFF))  # idle
      self.assertEqual(vl["SET_ME_10"], 0x10)

  def test_values_round_trip(self):
    packer = CANPacker(DBC_PT)
    for v, steer, yaw, standstill in ((15.4, 1.9, 0.5, False), (0.0, -80.4, -7.51, True), (33.337, 512.3, 45.67, False)):
      vals = adrv_0x51_values(v, steer, yaw, yaw, standstill, GearShifter.drive)
      addr, dat, bus = packer.make_can_msg("ADRV_0x51", 0, vals)
      self.assertEqual(hkg_can_fd_checksum(addr, None, bytearray(dat)), dat[0] | dat[1] << 8)
      vl = decode(dat)
      self.assertAlmostEqual(vl["VEHICLE_SPEED"], v, delta=0.01)
      self.assertEqual(vl["VEHICLE_SPEED_INT"], math.floor(v))
      self.assertAlmostEqual(vl["STEERING_ANGLE"], steer, delta=0.05)
      self.assertAlmostEqual(vl["YAW_RATE"], yaw, delta=0.005)
      self.assertEqual(vl["STANDSTILL"], int(standstill))
      self.assertEqual(vl["TURN_RADIUS"], vals["TURN_RADIUS"])
      self.assertEqual(vl["GEAR_STATE"], 0x09)
      # as the ECU sends them: the gear, the idle status bytes, standstill's bit and turn radius
      self.assertEqual(dat[3], 0x09)
      self.assertEqual((dat[14], dat[15], dat[17]), (0xFF, 0xFF, 0x00))
      self.assertEqual(dat[24], 0x08 if standstill else 0x00)
      if standstill:
        self.assertEqual(dat[12:14], b"\x00\x20")

  def test_gear_state(self):
    # the radar only tracks in Drive; the ECU tells it 0x09 there and 0x08 in Park, Reverse and Neutral. Every forward
    # gear counts as Drive; an unknown gear doesn't
    forward = (GearShifter.drive, GearShifter.sport, GearShifter.low, GearShifter.brake, GearShifter.eco, GearShifter.manumatic)
    for gear in forward + (GearShifter.park, GearShifter.reverse, GearShifter.neutral, GearShifter.unknown):
      with self.subTest(gear=gear):
        vals = adrv_0x51_values(10.0, 0.0, 0.0, 0.0, False, gear)
        self.assertEqual(vals["GEAR_STATE"], 0x09 if gear in forward else 0x08)

  def test_speed_int_matches_packed_speed(self):
    # VEHICLE_SPEED_INT is the packed VEHICLE_SPEED rounded down, also right under a whole m/s
    packer = CANPacker(DBC_PT)
    for v, speed, speed_int in ((14.996, 15.0, 15), (14.994, 14.99, 14), (0.004, 0.0, 0), (700.0, 655.35, 255)):
      with self.subTest(v=v):
        vals = adrv_0x51_values(v, 0.0, 0.0, 0.0, False, GearShifter.drive)
        vl = decode(bytes(packer.make_can_msg("ADRV_0x51", 0, vals)[1]))
        self.assertAlmostEqual(vl["VEHICLE_SPEED"], speed, delta=0.001)
        self.assertEqual(vl["VEHICLE_SPEED_INT"], speed_int)

  def test_turn_radius(self):
    self.assertEqual(turn_radius(0.0, 5.0, True), TURN_RADIUS_STOPPED)
    self.assertEqual(turn_radius(20.0, 0.0, False), TURN_RADIUS_MAX)
    self.assertEqual(turn_radius(20.0, -0.01, False), -TURN_RADIUS_MAX)  # 115 km: straight
    self.assertEqual(turn_radius(10.0, math.degrees(0.1), False), 100)
    self.assertEqual(turn_radius(10.0, -math.degrees(0.1), False), -100)
    self.assertEqual(turn_radius(4.12, math.degrees(-4.12 / 47), False), -47)
    # crawling counts as stopped (the ECU's -8192 below ~0.05 m/s), and it never sends a turn tighter than 10 m
    self.assertEqual(turn_radius(0.0, 2.0, False), TURN_RADIUS_STOPPED)
    self.assertEqual(turn_radius(0.04, 30.0, False), TURN_RADIUS_STOPPED)
    self.assertEqual(turn_radius(0.5, 30.0, False), TURN_RADIUS_MIN)
    self.assertEqual(turn_radius(0.5, -30.0, False), -TURN_RADIUS_MIN)
    # the ECU's -47 m and stopped, as bytes
    packer = CANPacker(DBC_PT)
    for radius, raw in ((-47, b"\xd1\x3f"), (TURN_RADIUS_STOPPED, b"\x00\x20"), (TURN_RADIUS_MAX, b"\xff\x1f"),
                        (-TURN_RADIUS_MAX, b"\x01\x20")):
      vals = adrv_0x51_values(0.0, 0.0, 0.0, 0.0, False, GearShifter.drive) | {"TURN_RADIUS": radius}
      self.assertEqual(packer.make_can_msg("ADRV_0x51", 0, vals)[1][12:14], raw)

  def test_values_clipped(self):
    vals = adrv_0x51_values(-1.0, 5000.0, -400.0, -400.0, False, GearShifter.drive)
    self.assertEqual(vals["VEHICLE_SPEED"], 0.0)
    self.assertEqual(vals["STEERING_ANGLE"], 3276.7)
    self.assertEqual(vals["YAW_RATE"], -327.68)

  def test_empty_without_values(self):
    # openpilot's ADRV_0x51 as before: nothing past the checksum and counter
    packer = CANPacker(DBC_PT)
    CAN = CanBus(None, gen_empty_fingerprint())
    msg = next(m for m in hyundaicanfd.create_adrv_messages(packer, CAN, 0) if m[0] == ADRV_0x51)
    self.assertEqual(bytes(msg[1][3:]), bytes(29))


class TestImuYawRate(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params(CAR.KIA_EV6)
    self.cp = CANParser(DBC_PT, [(IMU_MSG, float("nan"))], 1)
    self.packer = CANPacker(DBC_PT)
    self.t = 0
    self.counter = 0

  def send(self, yaw, status=0, counter=None):
    self.t += 10_000_000
    self.counter = (self.counter + 1) % 256 if counter is None else counter
    self.cp.update([(self.t, [self.packer.make_can_msg(IMU_MSG, 1, {"IMU_YawRtVal": yaw, "IMU_YawSigSta": status,
                                                                     "IMU_AlvCnt1Val": self.counter})])])

  def tick(self):
    self.t += 10_000_000
    self.cp.update([(self.t, [])])

  def test_kinematic_until_heard(self):
    imu = ImuYawRate()
    self.tick()
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), kinematic_yaw_rate(self.CP, 10.0, 20.0))
    self.assertTrue(self.cp.can_valid)  # never heard, never a CAN error

  def test_imu_then_stale(self):
    imu = ImuYawRate()
    self.send(3.0)
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)
    for _ in range(IMU_STALE_FRAMES - 1):
      self.tick()
      self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)
    self.tick()
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), kinematic_yaw_rate(self.CP, 10.0, 20.0))
    self.assertTrue(self.cp.can_valid)
    self.send(-2.0)
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), -2.0, delta=0.005)

  def test_imu_flagged_or_invalid(self):
    # initializing (the first ~0.5 s of most EV6 drives), failed, or the invalid raw 0xFFFF: the steering estimate
    imu = ImuYawRate()
    kinematic = kinematic_yaw_rate(self.CP, 10.0, 20.0)
    for yaw, status in ((3.0, 2), (3.0, 1), (IMU_YAW_RATE_INVALID, 0)):
      with self.subTest(yaw=yaw, status=status):
        self.send(yaw, status)
        self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), kinematic)
    self.send(3.0)
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)
    self.send(163.83)  # the top of the valid range
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 163.83, delta=0.005)

  def test_imu_repeating_one_frame(self):
    # frames still coming, but the IMU's alive counter stuck: stale like a silent IMU, then the IMU again once it moves
    imu = ImuYawRate()
    self.send(3.0)
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)
    stuck = self.counter
    for _ in range(IMU_STALE_FRAMES - 1):
      self.send(3.0, counter=stuck)
      self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)
    self.send(3.0, counter=stuck)
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), kinematic_yaw_rate(self.CP, 10.0, 20.0))
    self.send(3.0)
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)

  def test_filtered(self):
    imu = ImuYawRate()
    steps = round(TURN_RADIUS_YAW_TAU / 0.01)
    for _ in range(steps):
      self.send(3.0)
      self.assertAlmostEqual(imu.update(self.cp, self.CP, 10.0, 20.0), 3.0, delta=0.005)
    self.assertAlmostEqual(imu.filtered.x, 3.0 * (1 - math.exp(-1)), delta=0.05)  # one time constant

  def test_kinematic_reverse(self):
    # backing up with the wheel turned left, the car yaws right
    self.assertAlmostEqual(kinematic_yaw_rate(self.CP, 3.0, 200.0, reverse=True), -kinematic_yaw_rate(self.CP, 3.0, 200.0))
    imu = ImuYawRate()
    self.tick()
    self.assertLess(imu.update(self.cp, self.CP, 3.0, 200.0, reverse=True), 0)
    self.send(-5.0)  # the IMU itself measures the true yaw
    self.assertAlmostEqual(imu.update(self.cp, self.CP, 3.0, 200.0, reverse=True), -5.0, delta=0.005)

  def test_kinematic_sign_and_size(self):
    # left is positive, as the IMU and the ECU; ~0.0216 deg/s per (m/s x deg) on the EV6 (ECU logs: 0.0216)
    self.assertGreater(kinematic_yaw_rate(self.CP, 10.0, 20.0), 0)
    self.assertAlmostEqual(kinematic_yaw_rate(self.CP, 10.0, 20.0) / 200.0, 0.0216, delta=0.002)


class TestRadarKeepAliveSetup(unittest.TestCase):
  def test_flag_only_on_hda2_alpha_long_with_param(self):
    for alpha_long, keepalive, expected in ((True, True, True), (True, False, False), (False, True, False)):
      with self.subTest(alpha_long=alpha_long, keepalive=keepalive):
        CI = hda2_interface(alpha_long, keepalive)
        self.assertTrue(CI.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
        self.assertEqual(bool(CI.CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE), expected)

  def test_setup_interfaces_plain_int_flags(self):
    # through setup_interfaces as card runs it: the flag set, and CP_SP.flags still a plain int (pycapnp rejects an IntFlag)
    for value, expected in (("1", True), ("0", False)):
      with self.subTest(value=value):
        CP, CP_SP = hda2_params()
        setup_interfaces(CarInterface, CP, CP_SP, [{PARAM: value}])
        self.assertEqual(bool(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE), expected)
        self.assertIs(type(CP_SP.flags), int)

  def test_not_on_lfa_steering(self):
    CP = CarInterface.get_params(CAR.KIA_EV6, gen_empty_fingerprint(), [], True, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.KIA_EV6, gen_empty_fingerprint(), [], True, False, False)
    self.assertFalse(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    _initialize_hyundai_radar_keepalive(CP, CP_SP, {PARAM: "1"})
    self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE)

  def test_sent_filled_or_empty(self):
    for keepalive in (True, False):
      with self.subTest(keepalive=keepalive):
        CI = hda2_interface(True, keepalive)
        self.assertEqual(IMU_MSG in CI.can_parsers[Bus.pt].vl, keepalive)
        CI.update([])
        _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
        msgs = [m for m in sends if m[0] == ADRV_0x51]
        self.assertEqual(len(msgs), 1)
        vl = decode(bytes(msgs[0][1]), msgs[0][2])
        self.assertEqual(vl["GEAR_STATE"], 0x08 if keepalive else 0)  # no gear heard: not Drive
        self.assertEqual(vl["SET_ME_10"], 0x10 if keepalive else 0)

  def test_sent_gear(self):
    CI = hda2_interface(True, True)
    CI.update([])
    for gear, expected in ((GearShifter.drive, 0x09), (GearShifter.reverse, 0x08), (GearShifter.park, 0x08)):
      with self.subTest(gear=gear):
        CI.CS.out.gearShifter = gear
        _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
        msg = next(m for m in sends if m[0] == ADRV_0x51)
        self.assertEqual(decode(bytes(msg[1]), msg[2])["GEAR_STATE"], expected)


if __name__ == "__main__":
  unittest.main()
