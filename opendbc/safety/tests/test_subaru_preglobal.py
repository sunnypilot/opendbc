#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
from opendbc.testing import parameterized
import opendbc.safety.tests.common as common
class TestSubaruPreglobalSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  SAFETY_MODEL = CarParams.SafetyModel.subaruPreglobal

  DBC = "subaru_outback_2015_generated"
  TX_MSGS = [[0x161, 0], [0x164, 0], [0x163, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161, 0x163)}
  FWD_BLACKLISTED_ADDRS = {2: [0x161, 0x164, 0x163]}

  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    # subaru safety doesn't use the scaled value, so undo the scaling
    values = {s: speed*0.0592 for s in ["FR", "FL", "RR", "RL"]}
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


class TestSubaruPreglobalForesterLkasButtonSafety(TestSubaruPreglobalSafety):
  """Forester: cam ES_DashStatus is rx-whitelisted so LKAS_Button can engage MADS lateral."""
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE | SubaruSafetyFlags.PREGLOBAL_LKAS_BUTTON
  DBC = "subaru_forester_2017_generated"

  def _lkas_button_msg(self, enabled):
    values = {"LKAS_Button": enabled}
    return self.packer.make_can_msg_safety("ES_DashStatus", 2, values)

  def _rx(self, msg):
    # The shared engage test sends one latched-on frame. A released sample first
    # makes that frame an edge. The first sample itself must not engage.
    if getattr(self, "_seed_lkas_latch", False) and msg.addr == 0x163 and (msg.data[4] & 0x40):
      super()._rx(self._lkas_button_msg(False))
    return super()._rx(msg)

  @parameterized("engage_method", ["mads_button", "acc_main_on"])
  def test_engage_with_brake_pressed(self, engage_method):
    self._seed_lkas_latch = engage_method == "mads_button"
    try:
      super().test_engage_with_brake_pressed.__wrapped__(self, engage_method)
    finally:
      self._seed_lkas_latch = False

  def test_lkas_button_with_stop_and_go(self):
    # Forester does not use stop-and-go. Init still has to build that config so the branch is tested.
    self.safety.set_current_safety_param_sp(SubaruSafetyFlagsSP.STOP_AND_GO)
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaruPreglobal, self.SAFETY_PARAM)
    self.safety.set_mads_params(True, False, False)
    self.assertTrue(self._tx(common.make_msg(2, 0x140, 8)))
    self.assertTrue(self._tx(common.make_msg(2, 0xD1, 4)))
    self._rx(self._lkas_button_msg(False))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._lkas_button_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_lkas_button_either_edge_engages_lateral(self):
    # Stock button toggles a latch. Both 0→1 and 1→0 must request lateral,
    # after a seed frame that must not itself engage.
    for start, end in ((0, 1), (1, 0)):
      with self.subTest(start=start, end=end):
        self.safety.set_safety_hooks(CarParams.SafetyModel.subaruPreglobal, self.SAFETY_PARAM)
        self.safety.init_tests()
        self.safety.set_mads_params(True, False, False)
        self.safety.set_controls_allowed_lateral(False)
        self._rx(self._lkas_button_msg(start))
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._rx(self._lkas_button_msg(end))
        self.assertTrue(self.safety.get_controls_allowed_lateral())


if __name__ == "__main__":
  unittest.main()
