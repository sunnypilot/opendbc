import unittest

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import CarController
from opendbc.car.toyota.values import CAR, DBC
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.auto_brake_hold import (AUTO_HOLD_ACCEL, AutoBrakeHoldCarController, HoldPhase,
                                                            SETTLE_FRAMES)
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

GearShifter = structs.CarState.GearShifter


def make_car_params_sp(enabled: bool = True) -> structs.CarParamsSP:
  cp_sp = structs.CarParamsSP()
  cp_sp.flags = ToyotaFlagsSP.AUTO_BRAKE_HOLD if enabled else 0
  return cp_sp


class FakeCarState:
  def __init__(self, stopped=True, cruise_enabled=False, cruise_available=True, gas_pressed=False,
               gear=GearShifter.drive, brake_pressed=False):
    self.out = structs.CarState()
    speed = 0.0 if stopped else 2.0
    self.out.wheelSpeeds.fl = self.out.wheelSpeeds.fr = self.out.wheelSpeeds.rl = self.out.wheelSpeeds.rr = speed
    self.out.cruiseState.enabled = cruise_enabled
    self.out.cruiseState.available = cruise_available
    self.out.gasPressed = gas_pressed
    self.out.gearShifter = gear
    self.out.brakePressed = brake_pressed


class TestAutoBrakeHoldController(unittest.TestCase):
  def _make(self):
    return AutoBrakeHoldCarController(structs.CarParams(), make_car_params_sp())

  def _settle(self, ctrl, start_frame=0, **kwargs):
    cs = FakeCarState(brake_pressed=False, **kwargs)
    for _ in range(start_frame, start_frame + SETTLE_FRAMES):
      ctrl.update(cs)
    return cs

  def test_enabled_reflects_flag(self):
    for value in range(256):
      with self.subTest(flags=value):
        cp_sp = structs.CarParamsSP()
        cp_sp.flags = value
        ctrl = AutoBrakeHoldCarController(structs.CarParams(), cp_sp)
        self.assertEqual(ctrl.enabled, bool(value & ToyotaFlagsSP.AUTO_BRAKE_HOLD))

  def test_no_hold_outside_owned_channel(self):
    cases = [
      ("gas", dict(gas_pressed=True), {}),
      ("main off", dict(cruise_available=False), {}),
      ("moving", dict(stopped=False), {}),
      ("park", dict(gear=GearShifter.park), {}),
      ("reverse", dict(gear=GearShifter.reverse), {}),
      ("neutral", dict(gear=GearShifter.neutral), {}),
      ("long active", {}, {"long_active": True}),
      ("cruise on long active", dict(cruise_enabled=True), {"long_active": True}),
      ("cancel", {}, {"cancel_requested": True}),
    ]
    for name, state_kwargs, update_kwargs in cases:
      with self.subTest(case=name):
        ctrl = self._make()
        cs = FakeCarState(brake_pressed=False, **state_kwargs)
        for _ in range(SETTLE_FRAMES + 10):
          ctrl.update(cs, **update_kwargs)
        self.assertFalse(ctrl.active)

  def test_hold_allowed_with_cruise_on_and_long_off(self):
    ctrl = self._make()
    cs = self._settle(ctrl, cruise_enabled=True)
    self.assertTrue(ctrl.update(cs))
    for _ in range(10):
      self.assertTrue(ctrl.update(cs))
    self.assertFalse(ctrl.update(cs, long_active=True))
    self.assertFalse(ctrl.active)

  def test_uses_local_wheel_stop_not_global_standstill(self):
    ctrl = self._make()
    moving = FakeCarState(stopped=False, brake_pressed=False)
    moving.out.standstill = True
    for _ in range(SETTLE_FRAMES + 10):
      ctrl.update(moving)
    self.assertFalse(ctrl.active)

    stopped = FakeCarState(stopped=True, brake_pressed=False)
    stopped.out.standstill = False
    for _ in range(SETTLE_FRAMES):
      ctrl.update(stopped)
    self.assertTrue(ctrl.active)

  def test_settles_after_wheels_stop_before_holding(self):
    ctrl = self._make()
    cs = FakeCarState(brake_pressed=False)
    for _ in range(SETTLE_FRAMES - 1):
      ctrl.update(cs)
      self.assertFalse(ctrl.active)
    self.assertTrue(ctrl.update(cs))

  def test_hold_engages_with_brake_pressed_and_survives_release(self):
    ctrl = self._make()
    cs = FakeCarState(brake_pressed=True)
    for _ in range(SETTLE_FRAMES):
      ctrl.update(cs)
    self.assertTrue(ctrl.active)

    for _ in range(10):
      ctrl.update(cs)
      self.assertTrue(ctrl.active)

    cs.out.brakePressed = False
    for _ in range(10):
      ctrl.update(cs)
      self.assertTrue(ctrl.active)

  def test_fresh_brake_press_releases_for_rest_of_stop(self):
    ctrl = self._make()
    cs = self._settle(ctrl)
    self.assertTrue(ctrl.update(cs))

    cs.out.brakePressed = True
    self.assertFalse(ctrl.update(cs))
    self.assertEqual(ctrl.phase, HoldPhase.RELEASED)
    for _ in range(30):
      ctrl.update(cs)
      self.assertFalse(ctrl.active)

    cs.out.brakePressed = False
    for _ in range(30):
      ctrl.update(cs)
      self.assertFalse(ctrl.active)

    moving = FakeCarState(stopped=False, brake_pressed=False)
    ctrl.update(moving)
    self.assertEqual(ctrl.phase, HoldPhase.IDLE)

    cs = self._settle(ctrl)
    self.assertTrue(ctrl.update(cs))

  def test_gas_cruise_main_gear_change_movement_and_cancel_release_hold(self):
    cases = [
      ("gas", dict(gas_pressed=True), {}),
      ("cruise on long active", dict(cruise_enabled=True), {"long_active": True}),
      ("main off", dict(cruise_available=False), {}),
      ("moving", dict(stopped=False), {}),
      ("park", dict(gear=GearShifter.park), {}),
      ("reverse", dict(gear=GearShifter.reverse), {}),
      ("neutral", dict(gear=GearShifter.neutral), {}),
      ("gear change", dict(gear=GearShifter.sport), {}),
      ("long active", {}, {"long_active": True}),
      ("cancel", {}, {"cancel_requested": True}),
    ]
    for name, state_kwargs, update_kwargs in cases:
      with self.subTest(case=name):
        ctrl = self._make()
        cs = self._settle(ctrl)
        self.assertTrue(ctrl.update(cs))

        cs = FakeCarState(brake_pressed=False, **state_kwargs)
        self.assertFalse(ctrl.update(cs, **update_kwargs))
        self.assertFalse(ctrl.active)

  def test_hold_target_is_fixed_pcm_request(self):
    self.assertEqual(AUTO_HOLD_ACCEL, -1.0)


class FakeIntegrationCarState:
  def __init__(self):
    self.out = structs.CarState()
    self.out.vEgo = 0.0
    self.out.vEgoRaw = 0.0
    self.out.aEgo = 0.0
    self.out.standstill = True
    self.out.steeringTorque = 0.0
    self.out.steeringTorqueEps = 0.0
    self.out.steeringRateDeg = 0.0
    self.out.steeringAngleDeg = 0.0
    self.out.steeringAngleOffsetDeg = 0.0
    self.out.gasPressed = False
    self.out.brakePressed = False
    self.out.gearShifter = GearShifter.drive
    self.out.cruiseState.available = True
    self.out.cruiseState.enabled = False
    self.out.cruiseState.standstill = False
    self.out.cruiseState.speed = 0.0
    self.out.wheelSpeeds.fl = self.out.wheelSpeeds.fr = self.out.wheelSpeeds.rl = self.out.wheelSpeeds.rr = 0.0
    self.pcm_accel_net = 0.0
    self.pcm_neutral_force = 0.0
    self.pcm_acc_braking = False
    self.pcm_cruise_active = False
    self.pcm_acc_status = 0
    self.pcm_follow_distance = 0
    self.acc_type = 1
    self.lkas_hud = {}
    self.gvc = 0.0
    self.secoc_synchronization = None


def make_car_control():
  cc = structs.CarControl()
  cc.orientationNED = [0.0, 0.0, 0.0]
  cc.latActive = False
  cc.longActive = False
  cc.cruiseControl.cancel = False
  cc.actuators.accel = 0.0
  cc.actuators.torque = 0.0
  cc.hudControl.leadVisible = False
  cc.hudControl.leadDistanceBars = 0
  return cc


class TestToyotaAutoHoldCarControllerOutput(unittest.TestCase):
  def setUp(self):
    car_name = "TOYOTA_PRIUS_TSS2"
    fingerprint = gen_empty_fingerprint()
    CI = interfaces[car_name]
    self.CP = CI.get_params(car_name, fingerprint, [], True, False, False)
    self.CP_SP = CI.get_params_sp(self.CP, car_name, fingerprint, [], True, False, False)
    setup_interfaces(CI, self.CP, self.CP_SP, [{"ToyotaAutoHold": "1"}])

    self.dbc = DBC[CAR.TOYOTA_PRIUS_TSS2][Bus.pt]
    self.ctrl = CarController({Bus.pt: self.dbc}, self.CP, self.CP_SP)
    self.parser = CANParser(self.dbc, [("ACC_CONTROL", 0)], 0)
    self.cc = make_car_control().as_reader()
    self.cc_sp = structs.CarControlSP()

  def _update(self, cs):
    _, can_sends = self.ctrl.update(self.cc, self.cc_sp, cs, 0)
    if not any(addr == 0x343 for addr, _, _ in can_sends):
      return None
    self.parser.update([(0, can_sends)])
    return dict(self.parser.vl["ACC_CONTROL"])

  def test_hold_uses_normal_acc_control_message(self):
    cs = FakeIntegrationCarState()
    last = None
    for _ in range(SETTLE_FRAMES + 20):
      decoded = self._update(cs)
      if decoded is not None:
        last = decoded

    self.assertIsNotNone(last)
    self.assertAlmostEqual(last["ACCEL_CMD"], AUTO_HOLD_ACCEL, places=3)
    self.assertEqual(last["PERMIT_BRAKING"], 1)
    self.assertEqual(last["RELEASE_STANDSTILL"], 0)
    self.assertEqual(last["CANCEL_REQ"], 0)

    cs.out.gasPressed = True
    released = None
    for _ in range(3):
      decoded = self._update(cs)
      if decoded is not None:
        released = decoded

    self.assertIsNotNone(released)
    self.assertAlmostEqual(released["ACCEL_CMD"], 0.0, places=3)

  def test_hold_with_cruise_on_and_long_off(self):
    cs = FakeIntegrationCarState()
    cs.out.cruiseState.enabled = True
    last = None
    for _ in range(SETTLE_FRAMES + 20):
      decoded = self._update(cs)
      if decoded is not None:
        last = decoded

    self.assertIsNotNone(last)
    self.assertAlmostEqual(last["ACCEL_CMD"], AUTO_HOLD_ACCEL, places=3)
    self.assertEqual(last["PERMIT_BRAKING"], 1)
    self.assertEqual(last["RELEASE_STANDSTILL"], 0)
    self.assertEqual(last["CANCEL_REQ"], 0)


if __name__ == "__main__":
  unittest.main()
