#!/usr/bin/env python3
import json
import unittest
from pathlib import Path

import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

# the stock camera's ES_Brake during ten AEB events, and during its normal ACC braking
AEB_EVENTS = json.loads((Path(__file__).parent / "subaru_preglobal_aeb_events.json").read_text())


class TestSubaruPreglobalSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  SAFETY_MODEL = CarParams.SafetyModel.subaruPreglobal

  DBC = "subaru_outback_2015_generated"
  TX_MSGS = [[0x161, 0], [0x164, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161)}
  FWD_BLACKLISTED_ADDRS = {2: [0x161, 0x164]}

  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 75
  DRIVER_TORQUE_FACTOR = 10

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", 0, values)

  def _user_brake_msg(self, brake):
    values = {"Brake_Pedal": brake}
    return self.packer.make_can_msg_safety("Brake_Pedal", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Command": torque, "LKAS_Active": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", 0, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", 0, values)
class TestSubaruPreglobalReversedDriverTorqueSafety(TestSubaruPreglobalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE

  DBC = "subaru_outback_2019_generated"


class TestSubaruPreglobalStopAndGoSafety(TestSubaruPreglobalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = TestSubaruPreglobalSafety.TX_MSGS + [[0x140, 2], [0xD1, 2]]


class TestSubaruPreglobalLongitudinalSafety(TestSubaruPreglobalReversedDriverTorqueSafety, common.LongitudinalGasBrakeSafetyTest):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE | SubaruSafetyFlags.LONG

  TX_MSGS = TestSubaruPreglobalSafety.TX_MSGS + [[0x160, 0], [0x162, 0], [0xD3, 2], [0x140, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161, 0x160, 0x162), 2: (0xD3, 0x140)}
  FWD_BLACKLISTED_ADDRS = {2: [0x160, 0x161, 0x162, 0x164], 0: [0xD3, 0x140]}

  MIN_GAS = 808
  INACTIVE_GAS = 1818
  MAX_POSSIBLE_GAS = 2**13
  MIN_BRAKE = 0
  MAX_BRAKE = 600
  MAX_POSSIBLE_BRAKE = 2**16
  MAX_RPM = 3600

  def _max_gas(self, speed):
    return min(int(np.interp(speed + 1., [2., 5., 29.], [2550., 2916., 4250.])), 4100)

  def setUp(self):
    super().setUp()
    self.MAX_GAS = self._max_gas(0.)

  def _send_brake_msg(self, brake, bus=0, **bits):
    return self.packer.make_can_msg_safety("ES_Brake", bus, {"Brake_Pressure": brake, **bits})

  def _send_gas_msg(self, gas, top_bits=1):
    return self.packer.make_can_msg_safety("ES_Distance", 0, {"Cruise_Throttle": gas, "Signal1": top_bits})

  def _send_rpm_msg(self, rpm):
    return self.packer.make_can_msg_safety("ES_Status", 0, {"Cruise_RPM": rpm})

  def _brake_type_msg(self, bus, pedal, cruise_braking=0):
    return self.packer.make_can_msg_safety("Brake_Type", bus, {"Brake_Cruise_On": cruise_braking, "Brake_Pedal_On": pedal})

  def _throttle_msg(self, bus, raw_pedal):
    msg = self.packer.make_can_msg_safety("Throttle", bus, {})
    msg[0].data[0] = raw_pedal
    return msg

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, 0, self.MAX_RPM, 0, 2**16, 1)

  def test_max_gas_follows_speed(self):
    self.safety.set_controls_allowed(True)
    for speed in (0., 1., 2., 5., 10., 20., 35.):
      self._reset_speed_measurement(speed * CV.MS_TO_KPH)
      self.assertAlmostEqual(speed, self.safety.get_vehicle_speed_max(), delta=0.02)
      limit = self._max_gas(self.safety.get_vehicle_speed_max())
      self.assertTrue(self._tx(self._send_gas_msg(limit)), speed)
      self.assertFalse(self._tx(self._send_gas_msg(limit + 1)), speed)

  def test_gas_top_bits(self):
    self.safety.set_controls_allowed(True)
    for gas in (self.INACTIVE_GAS, self.MAX_GAS):
      for top_bits in range(8):
        self.assertEqual(top_bits == 1, self._tx(self._send_gas_msg(gas, top_bits)))

  def test_brake_type_copy(self):
    for pedal in (0, 1):
      for _ in range(10):
        self._rx(self._brake_type_msg(0, pedal))
      for cruise_braking in (0, 1):
        self.assertTrue(self._tx(self._brake_type_msg(2, pedal, cruise_braking)))
        self.assertFalse(self._tx(self._brake_type_msg(2, 1 - pedal, cruise_braking)))
    # a copy sent just after the pedal changes may still carry the old state
    self._rx(self._brake_type_msg(0, 0))
    for pedal in (0, 1):
      self.assertTrue(self._tx(self._brake_type_msg(2, pedal)))

  def test_throttle_copy(self):
    # any of the driver's last ten pedal frames is fine, nothing else is
    for pedals in (range(10, 20), range(40, 60, 2)):
      for pedal in pedals:
        self._rx(self._throttle_msg(0, pedal))
      for pedal in range(256):
        self.assertEqual(pedal in pedals, self._tx(self._throttle_msg(2, pedal)), pedal)

  def test_hold_release_gas_tap(self):
    for _ in range(10):
      self._rx(self._throttle_msg(0, 0))
    for controls_allowed in (False, True):
      for speed in (0., 1., 3.):
        self._reset_speed_measurement(speed * CV.MS_TO_KPH)
        self.safety.set_controls_allowed(controls_allowed)
        self.assertEqual(controls_allowed and speed < 2., self._tx(self._throttle_msg(2, 5)))
        self.assertFalse(self._tx(self._throttle_msg(2, 6)))

  def test_openpilot_cannot_claim_aeb(self):
    self.safety.set_controls_allowed(True)
    for bit in ("PCB_Warning", "PCB_Full", "PCB_Braking", "PCB_Full_2", "PCB_Warning_2"):
      self.assertFalse(self._tx(self._send_brake_msg(100, **{bit: 1})), bit)

  def test_openpilot_relays_camera_warning(self):
    # while openpilot brakes harder than the camera, its message may carry the warning the camera is giving, and only that one
    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(True))
    warnings = ("PCB_Warning", "PCB_Warning_2")
    for bit in warnings:
      for camera_brake in (0, 99):
        self.assertTrue(self._tx(self._send_brake_msg(100)))
        self._rx(self._send_brake_msg(camera_brake, 2, **{bit: 1}))
        self.assertFalse(self._stock_aeb())
        for other in ("PCB_Warning", "PCB_Full", "PCB_Braking", "PCB_Full_2", "PCB_Warning_2"):
          self.assertEqual(other == bit, self._tx(self._send_brake_msg(100, **{other: 1})), (bit, other))
        # openpilot's copy can be one camera frame old
        self.assertTrue(self._tx(self._send_brake_msg(100)))
        self._rx(self._send_brake_msg(0, 2))
        self.assertTrue(self._tx(self._send_brake_msg(100, **{bit: 1})))
        self._rx(self._send_brake_msg(0, 2))
        self.assertFalse(self._tx(self._send_brake_msg(100, **{bit: 1})))

  def _stock_aeb(self):
    """Who has the brake: all three of the camera's messages are forwarded and openpilot's blocked, or the reverse"""
    camera = {self.safety.safety_fwd_hook(2, addr) == 0 for addr in (0x160, 0x161, 0x162)}
    openpilot = {self._tx(self._send_gas_msg(self.INACTIVE_GAS)), self._tx(self._send_rpm_msg(0))}
    self.assertEqual(1, len(camera))
    self.assertEqual({not c for c in camera}, openpilot)
    return camera.pop()

  def test_stock_aeb(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(True))

    # the camera's ACC braking never takes over
    self._rx(self._send_brake_msg(600, 2, Cruise_Brake_Active=1))
    self.assertFalse(self._stock_aeb())

    for bit in ("PCB_Braking", "PCB_Full", "PCB_Full_2", "PCB_Warning", "PCB_Warning_2"):
      self.assertTrue(self._tx(self._send_brake_msg(100)))
      for pressure, event, stock_aeb in ((0, 1, False), (99, 1, False), (100, 1, True),
                                         (1, 1, True),       # keeps it while the event asks for any pressure
                                         (0, 1, False),      # only the warning is left, and openpilot is braking
                                         (1111, 1, True),
                                         (101, 0, True),     # event over, but still braking harder than openpilot
                                         (100, 0, False)):
        self._rx(self._send_brake_msg(pressure, 2, **{bit: event}))
        self.assertEqual(stock_aeb, self._stock_aeb(), (bit, pressure, event))
        self.assertEqual(not stock_aeb, self._tx(self._send_brake_msg(100)))

  def test_stock_aeb_any_pressure(self):
    # with openpilot not braking, the camera has the whole event, also before and after its braking
    for bit in ("PCB_Braking", "PCB_Full", "PCB_Full_2", "PCB_Warning", "PCB_Warning_2"):
      for pressure, event, stock_aeb in ((0, 0, False), (1, 0, False), (0, 1, True), (1, 1, True), (0, 1, True), (0, 0, False)):
        self._rx(self._send_brake_msg(pressure, 2, **{bit: event}))
        self.assertEqual(stock_aeb, self._stock_aeb(), (bit, pressure, event))

  def test_openpilot_brakes_during_warning(self):
    # a warning without pressure doesn't keep openpilot from braking
    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._send_brake_msg(0, 2, PCB_Warning=1))
    self.assertTrue(self._stock_aeb())
    self.assertFalse(self._tx(self._send_brake_msg(1)))
    self._rx(self._send_brake_msg(0, 2, PCB_Warning=1))
    self.assertFalse(self._stock_aeb())
    self.assertTrue(self._tx(self._send_brake_msg(1)))

  def test_refused_brake_does_not_hold_off_stock_aeb(self):
    for controls_allowed, brake, bits in ((True, self.MAX_BRAKE + 1, {}), (True, 100, {"PCB_Braking": 1}), (False, 100, {})):
      self._rx(self._send_brake_msg(0, 2))
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(self._send_brake_msg(brake, **bits)))
      self._rx(self._send_brake_msg(50, 2, PCB_Braking=1))
      self.assertTrue(self._stock_aeb())

  def test_stock_aeb_reset_on_init(self):
    self._rx(self._send_brake_msg(1111, 2, PCB_Braking=1))
    self.assertTrue(self._stock_aeb())
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.assertFalse(self._stock_aeb())

  def test_stock_aeb_precharge(self):
    for cruise_engaged in (False, True):
      self._rx(self._send_brake_msg(0, 2))
      self._rx(self._pcm_status_msg(cruise_engaged))
      self._rx(self._send_brake_msg(5, 2, Cruise_Brake_Active=1))
      self.assertEqual(not cruise_engaged, self._stock_aeb())

  def _replay(self, frames, cruise_engaged, brake):
    self._rx(self._pcm_status_msg(cruise_engaged))
    self.safety.set_controls_allowed(cruise_engaged)
    for dat in map(bytes.fromhex, frames.split()):
      self._rx(libsafety_py.make_CANPacket(0x160, 2, dat))
      stock_aeb = self._stock_aeb()
      # the camera faults if its warning doesn't reach the car, from either sender
      warning = {"PCB_Warning": dat[2] & 0x01, "PCB_Warning_2": (dat[3] >> 3) & 0x01}
      self.assertEqual(not stock_aeb, self._tx(self._send_brake_msg(brake, **warning)))
      pressure = int.from_bytes(dat[:2], "little")
      yield pressure, any(warning.values()) or bool(dat[2] & 0x08), pressure if stock_aeb else brake

  def test_logged_aeb_events(self):
    for name, frames in AEB_EVENTS["events"].items():
      # not engaged, the whole event reaches the car
      for dat, (pressure, _, car_brake) in zip(map(bytes.fromhex, frames.split()), self._replay(frames, False, 0), strict=True):
        self.assertEqual(pressure, car_brake, name)
        if dat[2] & 0x01 or dat[3] & 0x08:
          self.assertTrue(self._stock_aeb(), (name, dat.hex()))
      self._rx(self._send_brake_msg(0, 2))
      self.assertFalse(self._stock_aeb())

      # engaged and braking, the car gets the camera's stronger braking and is never left without a brake
      for pressure, aeb_event, car_brake in self._replay(frames, True, 100):
        self.assertGreater(car_brake, 0, name)
        if aeb_event and pressure >= 100:
          self.assertEqual(pressure, car_brake, name)
      self.assertFalse(self._stock_aeb())

  def test_logged_driver_braking(self):
    # only bits 18 and 25, without a warning or any pressure
    for n, dat in enumerate(map(bytes.fromhex, AEB_EVENTS["driver_braking_frames"].split())):
      self._rx(libsafety_py.make_CANPacket(0x160, 2, dat))
      self.assertEqual(n > 0, self._stock_aeb())

  def test_logged_acc_braking(self):
    for _, _, car_brake in self._replay(AEB_EVENTS["acc_braking_frames"], True, 0):
      self.assertEqual(0, car_brake)


if __name__ == "__main__":
  unittest.main()
