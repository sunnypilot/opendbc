"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import unittest
from collections import deque
from dataclasses import dataclass, field

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController, get_safety_CP
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, DBC, CAR
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.tesla.coop_steering import (
  DT_LAT_CTRL,
  STEER_OVERRIDE_MAX_TORQUE,
  STEER_OVERRIDE_MIN_TORQUE,
  STEER_RESUME_RATE_LIMIT_RAMP_RATE,
  CoopSteeringCarController,
)
from opendbc.sunnypilot.car.tesla.values import STEER_DISENGAGE_THRESHOLD, TeslaFlagsSP


@dataclass
class FakeCarStateWrapper:
  out: structs.CarState = field(default_factory=structs.CarState)
  hands_on_level: int = 0
  das_control: dict[str, int] = field(default_factory=lambda: {"DAS_controlCounter": 0})


def make_cs(v_ego: float = 15.0, steering_angle: float = 0.0, steering_rate: float = 0.0,
            steering_torque: float = 0.0, steering_disengage: bool = False) -> structs.CarState:
  return structs.CarState(
    vEgo=v_ego,
    vEgoRaw=v_ego,
    steeringAngleDeg=steering_angle,
    steeringRateDeg=steering_rate,
    steeringTorque=steering_torque,
    steeringDisengage=steering_disengage,
  )


class TestTeslaCoopSteering(unittest.TestCase):
  def setUp(self):
    self.VM = VehicleModel(get_safety_CP())
    self.CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    self.CP_SP_ON = structs.CarParamsSP(flags=TeslaFlagsSP.COOP_STEERING.value)
    self.CP_SP_OFF = structs.CarParamsSP(flags=0)

  def _warm_up(self, ctrl: CoopSteeringCarController, cp_sp: structs.CarParamsSP, v_ego: float = 15.0, frames: int = 50):
    cs = make_cs(v_ego=v_ego)
    for _ in range(frames):
      ctrl.update_coop_steering(0.0, True, cp_sp, cs, self.VM)

  def test_disabled_bypasses_all_coop_behavior(self):
    ctrl = CoopSteeringCarController()
    cs = make_cs(v_ego=15.0, steering_torque=2.0, steering_rate=80.0, steering_disengage=True)

    # Disabled coop steering must not ramp-limit engagement or apply driver torque override
    self.assertEqual(ctrl.update_coop_steering(30.0, True, self.CP_SP_OFF, cs, self.VM), 30.0)
    self.assertEqual(ctrl.coop_angle_override, 0.0)

    # Disabled coop steering uses stock hands_on_level < 3 logic and ignores steeringRateDeg / steeringDisengage
    self.assertTrue(ctrl.get_lat_active(True, FakeCarStateWrapper(out=cs, hands_on_level=2), self.CP_SP_OFF))
    self.assertFalse(ctrl.get_lat_active(True, FakeCarStateWrapper(out=cs, hands_on_level=3), self.CP_SP_OFF))

  def test_carstate_ext_torque_disengage_gated_and_sna_guarded(self):
    dbc_names = DBC[CAR.TESLA_MODEL_Y]
    packer = CANPackerSafety(dbc_names[Bus.party])

    for cp_sp, expected_over_thresh in ((self.CP_SP_OFF, False), (self.CP_SP_ON, True)):
      cs_inst = CarState(self.CP, cp_sp)
      parsers = CarState.get_can_parsers(self.CP, cp_sp)
      cs_inst.update(parsers)  # register EPAS before feeding the first sample
      for samples, should_disengage in (
        ([STEER_DISENGAGE_THRESHOLD], False),
        ([-STEER_DISENGAGE_THRESHOLD], False),
        ([5.01, 4.9], expected_over_thresh),
        ([-5.01, -4.9], expected_over_thresh),
        ([20.43], expected_over_thresh),  # last valid code
        ([-20.50], expected_over_thresh),  # raw 0
        ([20.44], False),  # raw 4094: UNDEFINABLE_DATA
        ([20.45], False),  # raw 4095: SNA
      ):
        frames = [packer.make_can_msg("EPAS3S_sysStatus", 0, {"EPAS3S_torsionBarTorque": torque}) for torque in samples]
        parsers[Bus.party].update([(0, frames)])
        ret, _ = cs_inst.update(parsers)
        self.assertAlmostEqual(ret.steeringTorque, -samples[-1], places=4)
        self.assertEqual(ret.steeringDisengage, should_disengage, f"{cp_sp.flags=}, {samples=}")

  def test_sna_does_not_trigger_driver_override(self):
    cs = CarState(self.CP, self.CP_SP_ON)
    parsers = CarState.get_can_parsers(self.CP, self.CP_SP_ON)
    packer = CANPackerSafety(DBC[CAR.TESLA_MODEL_Y][Bus.party])
    cs.update(parsers)
    for hands in (0,) * 10 + (3,):
      frame = packer.make_can_msg("EPAS3S_sysStatus", 0, {"EPAS3S_torsionBarTorque": 20.45, "EPAS3S_handsOnLevel": hands})
      parsers[Bus.party].update([(0, [frame])])
      ret, _ = cs.update(parsers)
      self.assertFalse(ret.steeringPressed)
      self.assertEqual(ret.steeringDisengage, hands == 3)

  def test_override_target_saturates_before_disengage(self):
    for sign in (-1, 1):
      capped, strong = CoopSteeringCarController(), CoopSteeringCarController()
      for _ in range(100):
        reference = capped.update_override_angle(0.0, sign * STEER_OVERRIDE_MAX_TORQUE, 15.0, self.VM)
        angle = strong.update_override_angle(0.0, sign * 4.5, 15.0, self.VM)
      self.assertAlmostEqual(angle, reference, places=4)

  def test_deadzone(self):
    for v_ego in (0.0, 5.0, 15.0, 30.0):
      ctrl = CoopSteeringCarController()
      self._warm_up(ctrl, self.CP_SP_ON, v_ego=v_ego)
      for torque in (-STEER_OVERRIDE_MIN_TORQUE, -0.2, 0.0, 0.2, STEER_OVERRIDE_MIN_TORQUE):
        cs = make_cs(v_ego=v_ego, steering_torque=torque)
        angle = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs, self.VM)
        self.assertEqual(ctrl.coop_angle_override, 0.0, f"{v_ego=}, {torque=}")
        self.assertEqual(angle, 0.0, f"{v_ego=}, {torque=}")

  def test_works_across_low_and_high_speeds(self):
    # Verify cooperative steering responds cleanly below old 14-24 mph cutoff and gets stiffer at highway speed
    steady_angles = {}
    for v_ego in (0.0, 3.0, 6.0, 10.0, 20.0, 30.0):
      ctrl = CoopSteeringCarController()
      self._warm_up(ctrl, self.CP_SP_ON, v_ego=v_ego)
      cs = make_cs(v_ego=v_ego, steering_torque=1.5)
      angle = 0.0
      for _ in range(150):
        angle = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs, self.VM)
      self.assertGreater(angle, 1.0, f"expected positive coop deflection at {v_ego=} m/s")
      steady_angles[v_ego] = angle

    # Higher speeds should be progressively stiffer (smaller steady-state angle for same torque)
    self.assertGreater(steady_angles[3.0], steady_angles[10.0])
    self.assertGreater(steady_angles[10.0], steady_angles[20.0])
    self.assertGreater(steady_angles[20.0], steady_angles[30.0])

  def test_centering_return_is_monotonic_without_overshoot(self):
    for v_ego in (0.0, 5.0, 15.0, 30.0):
      ctrl = CoopSteeringCarController()
      self._warm_up(ctrl, self.CP_SP_ON, v_ego=v_ego)

      # Push left
      cs_push = make_cs(v_ego=v_ego, steering_torque=1.5)
      peak_angle = 0.0
      for _ in range(50):
        peak_angle = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs_push, self.VM)
      self.assertGreater(peak_angle, 1.0)

      # Release and ensure smooth monotonic exponential return to 0 without sign reversal
      cs_rel = make_cs(v_ego=v_ego, steering_torque=0.0)
      prev = peak_angle
      for _ in range(700):
        angle = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs_rel, self.VM)
        self.assertLessEqual(angle, prev + 1e-9)
        self.assertGreaterEqual(angle, 0.0)
        prev = angle
      self.assertLess(prev, 0.01)

  def test_same_direction_upstream_delta_not_double_counted(self):
    ctrl_static = CoopSteeringCarController()
    ctrl_moving = CoopSteeringCarController()
    self._warm_up(ctrl_static, self.CP_SP_ON, v_ego=10.0)
    self._warm_up(ctrl_moving, self.CP_SP_ON, v_ego=10.0)

    cs = make_cs(v_ego=10.0, steering_torque=1.5)
    ctrl_static.update_coop_steering(0.0, True, self.CP_SP_ON, cs, self.VM)
    ctrl_moving.update_coop_steering(0.5, True, self.CP_SP_ON, cs, self.VM)

    self.assertLess(ctrl_moving.coop_angle_override, ctrl_static.coop_angle_override)

  def test_progressive_anti_windup_at_saturation(self):
    ctrl = CoopSteeringCarController()
    self._warm_up(ctrl, self.CP_SP_ON, v_ego=30.0)
    cs = make_cs(v_ego=30.0, steering_torque=2.4)
    angle = 0.0
    for _ in range(100):
      angle = ctrl.update_coop_steering(8.0, True, self.CP_SP_ON, cs, self.VM)
    # coop_angle_override must stay bounded to saturated command minus upstream angle
    self.assertLessEqual(ctrl.coop_angle_override, angle - 8.0 + 1e-6)

  def test_engage_ramp_rate_limit(self):
    ctrl = CoopSteeringCarController()
    cs = make_cs(v_ego=10.0, steering_angle=0.0)
    ctrl.update_coop_steering(0.0, False, self.CP_SP_ON, cs, self.VM)

    angle1 = ctrl.update_coop_steering(30.0, True, self.CP_SP_ON, cs, self.VM)
    expected_first_step = STEER_RESUME_RATE_LIMIT_RAMP_RATE * DT_LAT_CTRL**2
    self.assertAlmostEqual(angle1, expected_first_step, places=5)

    angle2 = ctrl.update_coop_steering(30.0, True, self.CP_SP_ON, cs, self.VM)
    self.assertAlmostEqual(angle2, 3 * expected_first_step, places=5)

  def test_engage_ramp_limits_nonzero_driver_torque(self):
    ctrl = CoopSteeringCarController()
    cs_idle = make_cs(v_ego=5.0, steering_angle=0.0, steering_torque=0.0)
    ctrl.update_coop_steering(0.0, False, self.CP_SP_ON, cs_idle, self.VM)

    cs_torque = make_cs(v_ego=5.0, steering_angle=0.0, steering_torque=1.5)
    expected_first_step = STEER_RESUME_RATE_LIMIT_RAMP_RATE * DT_LAT_CTRL**2
    angle1 = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs_torque, self.VM)
    self.assertAlmostEqual(angle1, expected_first_step, places=5)
    # Anti-windup must unwind coop_angle_override to match the ramped output
    self.assertAlmostEqual(ctrl.coop_angle_override, angle1, places=5)

    angle2 = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs_torque, self.VM)
    self.assertAlmostEqual(angle2, 3 * expected_first_step, places=5)
    self.assertAlmostEqual(ctrl.coop_angle_override, angle2, places=5)

  def test_opposing_input_during_entry_ramp(self):
    # A large, already rate-limited upstream request can run ahead of the ramp.
    # Opposing torque should still influence the combined command before disengagement.
    for sign in (-1, 1):
      neutral, opposing = CoopSteeringCarController(), CoopSteeringCarController()
      last = 0.0
      for step in range(1, 21):
        request = sign * 5.0 * step
        base = neutral.update_coop_steering(request, True, self.CP_SP_ON, make_cs(v_ego=1.6), self.VM)
        torque = -sign * 1.5 if step > 10 else 0.0
        cs = make_cs(v_ego=1.6, steering_torque=torque)
        angle = opposing.update_coop_steering(request, True, self.CP_SP_ON, cs, self.VM)
        self.assertLessEqual(abs(angle - last), step * STEER_RESUME_RATE_LIMIT_RAMP_RATE * DT_LAT_CTRL**2 + 1e-6)
        if step > 10:
          self.assertLess(sign * angle, sign * base)
        last = angle

  def test_invalid_and_sna_torque_ignored(self):
    ctrl = CoopSteeringCarController()
    self._warm_up(ctrl, self.CP_SP_ON, v_ego=15.0)
    for bad_torque in (-20.45, -20.44, 20.44, 20.45, math.nan, math.inf, -math.inf):
      cs = make_cs(v_ego=15.0, steering_torque=bad_torque)
      angle = ctrl.update_coop_steering(0.0, True, self.CP_SP_ON, cs, self.VM)
      self.assertEqual(ctrl.coop_angle_override, 0.0)
      self.assertEqual(angle, 0.0)

  def test_carcontroller_always_sends_angle_control_and_high_rate_entry_guard(self):
    dbc_names = DBC[CAR.TESLA_MODEL_Y]
    cc_inst = CarController(dbc_names, self.CP, self.CP_SP_ON)
    self.assertIsInstance(cc_inst, CoopSteeringCarController)
    parser = CANParser(dbc_names[Bus.party], [("DAS_steeringControl", 50)], CANBUS.party)

    CC_builder = structs.CarControl(latActive=True)
    CC_builder.actuators.steeringAngleDeg = 10.0
    CC = CC_builder.as_reader()
    CC_SP = structs.CarControlSP()

    # Odd (non-transmit) frame below 40 deg/s must NOT latch coop_lat_active before an even frame above 40 deg/s
    cc_inst.frame = 1
    cs_low_rate = FakeCarStateWrapper(out=make_cs(v_ego=10.0, steering_rate=10.0))
    cc_inst.update(CC, CC_SP, cs_low_rate, 0)
    self.assertFalse(cc_inst.coop_lat_active)

    # High steering rate on entry must block initial engagement
    cc_inst.frame = 2
    cs_high_rate = FakeCarStateWrapper(out=make_cs(v_ego=10.0, steering_rate=40.0))
    _, can_sends = cc_inst.update(CC, CC_SP, cs_high_rate, 0)
    parser.update([(0, [(addr, dat, bus) for addr, dat, bus in can_sends])])
    self.assertFalse(cc_inst.coop_lat_active)
    self.assertEqual(parser.vl["DAS_steeringControl"]["DAS_steeringControlType"], 0)

    # Once rate drops below 40 deg/s, engages with ANGLE_CONTROL (1), never LANE_KEEP_ASSIST (2)
    for speed in (2.0, 10.0, 30.0):
      cc_inst.frame = 0
      cs_ok = FakeCarStateWrapper(out=make_cs(v_ego=speed, steering_rate=10.0, steering_torque=1.2))
      new_actuators, can_sends = cc_inst.update(CC, CC_SP, cs_ok, 0)
      parser.update([(0, [(addr, dat, bus) for addr, dat, bus in can_sends])])
      self.assertTrue(cc_inst.coop_lat_active)
      self.assertEqual(parser.vl["DAS_steeringControl"]["DAS_steeringControlType"], 1)
      self.assertAlmostEqual(new_actuators.steeringAngleDeg, cc_inst.apply_angle_last, places=5)

    # Once already active, steeringRateDeg >= 40 must NOT drop lateral control
    cs_fast_turn = FakeCarStateWrapper(out=make_cs(v_ego=5.0, steering_rate=80.0, steering_torque=1.5))
    cc_inst.frame = 2
    cc_inst.update(CC, CC_SP, cs_fast_turn, 0)
    self.assertTrue(cc_inst.coop_lat_active)

  def test_disengage_between_steering_frames(self):
    dbc_names = DBC[CAR.TESLA_MODEL_Y]
    cc = CarController(dbc_names, self.CP, self.CP_SP_ON)
    parser = CANParser(dbc_names[Bus.party], [("DAS_steeringControl", 50)], CANBUS.party)
    # A single-cycle crossing can clear before the next TX and before CC updates.
    request = structs.CarControl(latActive=True).as_reader()
    for frame in range(3):
      cs = FakeCarStateWrapper(out=make_cs(steering_disengage=frame == 1))
      _, sends = cc.update(request, structs.CarControlSP(), cs, 0)
      parser.update([(0, sends)])
      if frame != 1:
        self.assertEqual(parser.vl["DAS_steeringControl"]["DAS_steeringControlType"], 1 if frame == 0 else 0)

  def test_closed_loop_no_oscillation_and_panda_safety_compliant(self):
    """Simulate Tesla EPAS (100ms delay) + human arm stiffness + real compiled libsafety across speeds."""
    dbc_names = DBC[CAR.TESLA_MODEL_Y]
    packer_safety = CANPackerSafety(dbc_names[Bus.party])
    safety = libsafety_py.libsafety

    for v_ego in (2.0, 5.0, 10.0, 15.0, 30.0):
      with self.subTest(v_ego=v_ego):
        safety.set_current_safety_param_sp(0)
        safety.set_safety_hooks(structs.CarParams.SafetyModel.tesla, 0)
        safety.init_tests()

        # Feed matching speed and exit autopark/engage cruise so controls_allowed = True
        safety.safety_rx_hook(packer_safety.make_can_msg_safety("DI_speed", 0, {"DI_vehicleSpeed": v_ego * 3.6}))
        safety.safety_rx_hook(packer_safety.make_can_msg_safety("ESP_B", 0, {"ESP_vehicleSpeed": v_ego * 3.6, "ESP_wheelSpeedsQF": 1}))
        safety.safety_rx_hook(packer_safety.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": 0, "DI_autoparkState": 0}))
        safety.safety_rx_hook(packer_safety.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": 2, "DI_autoparkState": 0}))
        self.assertTrue(safety.get_controls_allowed())

        cc_inst = CarController(dbc_names, self.CP, self.CP_SP_ON)
        CC_builder = structs.CarControl(latActive=True)
        CC_builder.actuators.steeringAngleDeg = 0.0
        CC = CC_builder.as_reader()
        CC_SP = structs.CarControlSP()

        # Simple EPAS plant with 100ms delay (5 x 20ms steps) and human spring-arm nudge
        delay_q: deque[float] = deque([0.0] * 5, maxlen=5)
        meas_angle = 0.0
        prev_meas = 0.0
        post_release_angles: list[float] = []

        # 600 control steps @ 50Hz = 12s (0..1s warm-up, 1..2.2s human nudge, 2.2..12s release & settle)
        for step in range(600):
          safety.set_timer(step * 20_000)

          # Human nudges toward a target angle with realistic arm stiffness (~0.08 Nm/deg, capped below 2.0 Nm)
          if 50 <= step < 110:
            human_goal = 25.0 if v_ego <= 10.0 else 4.0
            driver_torque = max(-2.0, min(2.0, (human_goal - meas_angle) * 0.08 + 0.8))
          else:
            driver_torque = 0.0

          # Feed measured steering angle + torsion bar torque to panda safety
          meas_pkt = packer_safety.make_can_msg_safety(
            "EPAS3S_sysStatus", 0,
            {"EPAS3S_internalSAS": -meas_angle, "EPAS3S_torsionBarTorque": -driver_torque, "EPAS3S_eacStatus": 2},
          )
          self.assertTrue(safety.safety_rx_hook(meas_pkt))
          self.assertTrue(safety.get_controls_allowed(), f"unexpected disengage at {v_ego=}, {step=}")

          cs_wrap = FakeCarStateWrapper(
            out=make_cs(
              v_ego=v_ego,
              steering_angle=meas_angle,
              steering_rate=(meas_angle - prev_meas) / DT_LAT_CTRL,
              steering_torque=driver_torque,
            ),
          )
          cc_inst.frame = step * 2
          _, can_sends = cc_inst.update(CC, CC_SP, cs_wrap, step * 20_000_000)

          # Every 0x488 steering message MUST pass panda safety TX hook
          steer_msgs = [(addr, dat, bus) for addr, dat, bus in can_sends if addr == 0x488]
          self.assertEqual(len(steer_msgs), 1)
          addr, dat, bus = steer_msgs[0]
          tx_pkt = libsafety_py.make_CANPacket(addr, bus, dat)
          self.assertTrue(safety.safety_tx_hook(tx_pkt), f"safety_tx_hook rejected frame at {v_ego=}, {step=}")

          # Advance EPAS plant (5-frame delay + first-order servo tracking)
          cmd_angle = cc_inst.coop_apply_angle_sat_last
          delayed_cmd = delay_q[0]
          delay_q.append(cmd_angle)
          prev_meas = meas_angle
          meas_angle += 0.5 * (delayed_cmd - meas_angle)

          if step >= 110:
            post_release_angles.append(meas_angle)

        # Verify smooth settling back to 0 without oscillation after release
        self.assertGreater(max(post_release_angles[:10]), 0.5)
        self.assertLess(abs(post_release_angles[-1]), 0.15)
        self.assertGreaterEqual(min(post_release_angles), -0.15)


if __name__ == "__main__":
  unittest.main()
