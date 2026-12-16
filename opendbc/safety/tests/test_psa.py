#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.sunnypilot.car.psa.values_ext import PSASafetyFlagsSP

LANE_KEEP_ASSIST = 0x3F2
class TestPsaSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "psa_aee2010_r3"
  SAFETY_MODEL = CarParams.SafetyModel.psa

  RELAY_MALFUNCTION_ADDRS = {0: (LANE_KEEP_ASSIST,)}
  FWD_BLACKLISTED_ADDRS = {2: [LANE_KEEP_ASSIST]}
  TX_MSGS = [[1010, 0]]

  MAIN_BUS = 0
  ADAS_BUS = 1
  CAM_BUS = 2

  STEER_ANGLE_MAX = 390
  DEG_TO_CAN = 10

  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, .2]
  ANGLE_RATE_DOWN = [5., 2., .3]

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"SET_ANGLE": angle, "TORQUE_FACTOR": 100 if enabled else 0}
    return self.packer.make_can_msg_safety("LANE_KEEP_ASSIST", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    values = {"ANGLE": angle}
    return self.packer.make_can_msg_safety("STEERING_ALT", self.MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"RVV_ACC_ACTIVATION_REQ": enable}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _cruise_mode_msg(self, mode):
    # LONGITUDINAL_REGULATION_TYPE: 0 none, 1 CC, 2 limiter, 3 ACC
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, {"LONGITUDINAL_REGULATION_TYPE": mode})

  def _speed_msg(self, speed):
    values = {"VITESSE_VEHICULE_ROUES": speed * 3.6}
    return self.packer.make_can_msg_safety("HS2_DYN_ABR_38D", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"P013_MainBrake": brake}
    return self.packer.make_can_msg_safety("Dat_BSI", self.CAM_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"P002_Com_rAPP": int(gas * 100)}
    return self.packer.make_can_msg_safety("Dyn_CMM", self.MAIN_BUS, values)


class TestPsaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1, 2, 3}  # IS_DAT_BSI_432->ETAT_PRINCIP_SEV 0=stop, 1=ignition on, 2=cranking
  IGNITION_COUNTER_MOD = 16
  IGNITION_BUSES = (0, 2)  # the BSI is on bus 2 and only reaches bus 0 while the relay is open

  def _ignition_msg(self, value, counter=None, bus=0):
    assert counter is not None  # IGNITION_COUNTER_MOD is set
    return common.make_msg(bus, 0x432, dat=bytes([0, counter, 0, 0, 0, 0, value, 0]))


class TestPsaStockSafety(TestPsaSafetyBase):
  def test_acc_main_not_from_cruise_mode(self):
    for mode in (0, 1, 2, 3):
      self._rx(self._cruise_mode_msg(mode))
      self.assertFalse(self.safety.get_acc_main_on(), mode)

  def test_non_acc_flag_cleared_on_init(self):
    self.safety.set_current_safety_param_sp(PSASafetyFlagsSP.NON_ACC)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self._rx(self._cruise_mode_msg(1))
    self.assertFalse(self.safety.get_acc_main_on())


class TestPsaNonACCSafety(TestPsaSafetyBase):
  def setUp(self):
    self._safety_param_sp = PSASafetyFlagsSP.NON_ACC
    super().setUp()

  def _pcm_status_msg(self, enable):
    # CC can only be engaged with cruise mode CC selected
    values = {"RVV_ACC_ACTIVATION_REQ": enable, "LONGITUDINAL_REGULATION_TYPE": 1}
    return self.packer.make_can_msg_safety("HS2_DAT_MDD_CMD_452", self.ADAS_BUS, values)

  def _acc_state_msg(self, enabled):
    # mode only, the activation bit stays 0: in the car both are in the same frame
    return self._cruise_mode_msg(1 if enabled else 0)

  def test_acc_main_from_cruise_mode(self):
    for mode in (0, 1, 2, 3, 1, 0):
      self._rx(self._cruise_mode_msg(mode))
      self.assertEqual(mode == 1, self.safety.get_acc_main_on(), mode)

  def test_mads_lateral_follows_cruise_mode(self):
    self.safety.set_mads_params(True, False, False)
    self._rx(self._cruise_mode_msg(0))
    self._rx(self._cruise_mode_msg(1))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    for off_mode in (2, 0):
      self._rx(self._cruise_mode_msg(1))
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self._rx(self._cruise_mode_msg(off_mode))
      self.assertFalse(self.safety.get_controls_allowed_lateral(), off_mode)
      self._rx(self._cruise_mode_msg(0))


if __name__ == "__main__":
    unittest.main()
