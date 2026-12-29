import math
import unittest
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, DT_CTRL
from opendbc.car.volvo.interface import CarInterface
from opendbc.car.volvo.values import CAR
from opendbc.car.volvo.carcontroller import CarController
from opendbc.car.volvo.values import CarControllerParams, LongMode
from opendbc.car.volvo import volvocan
from opendbc.car.volvo.volvocan import next_long_mode

CCP = CarControllerParams


def offset(pitch_deg):
  return CarController._slope_brake_offset(SimpleNamespace(orientationNED=[0., math.radians(pitch_deg), 0.]))


def limited(accel, last):
  cc = CarController.__new__(CarController)
  return cc._jerk_limit(accel, last)


def owner():
  cp = CarInterface.get_non_essential_params(CAR.VOLVO_V60)
  cc = CarController({Bus.pt: "volvo_v60_2015_pt"}, cp, CarInterface.get_non_essential_params_sp(cp, CAR.VOLVO_V60))
  return cc


def car(engaged=True, cam_enabled=1, v=0., standstill=True, hold=False, gas=False):
  return SimpleNamespace(ecm_acc_engaged=engaged, car_hold=hold, ecm_standstill_ready=False,
                         stock_FSM3={"ACC_NoTargetCancel": 0, "Byte_6": 0, "FrameKind": 0x81, "ACC_Check": 0},
                         stock_FSM0_frames=[{"Byte_0": 0, "ACC_AbortCode": 0, "ACC_Enabled": cam_enabled}],
                         stock_FSM4_frames=[{"Byte_2": 0, "Byte_0": 0x55, "ACC_BrakeRequest": 0, "ACC_LeadSpeed": 0}],
                         out=SimpleNamespace(vEgo=v, standstill=standstill, gasPressed=gas))


def control(long_active=True, accel=-1.):
  return SimpleNamespace(enabled=long_active, longActive=long_active, actuators=SimpleNamespace(accel=accel))


def owning(cc, CS, CC):
  """Templates seen (data and type frames), then OP owns the ECM."""
  for kind in (0x81, 0):
    CS.stock_FSM3 = {**CS.stock_FSM3, "FrameKind": kind}
    cc._ownership(CC, CS)
  CS.stock_FSM3 = {**CS.stock_FSM3, "FrameKind": 0x81}
  assert cc.own


def stopped(seconds=3.):
  """OP's stop at standstill, the car holding."""
  cc, CS, CC = owner(), car(hold=True, v=5., standstill=False), control()
  owning(cc, CS, CC)
  CS.out.vEgo, CS.out.standstill = 0., True
  CS.stock_FSM0_frames = [{"Byte_0": 0, "ACC_AbortCode": 0, "ACC_Enabled": 0}]
  for _ in range(int(seconds / DT_CTRL)):
    cc._ownership(CC, CS)
  assert cc.holding and cc.standstill == (seconds >= CCP.STANDSTILL_DELAY)
  return cc, CC, CS


def fsm4_brake_requested(cc, CS):
  dat = cc._relay_fsm4(CS)[0][1]
  return bool((dat[5] >> 6) & 1)


def resume_buttons_after(driver_resume, own, ecm_ready=True):
  """One frame stopped in standstill: the Resume hold frames left and the drive-off request."""
  cc = owner()
  cc.frame = 1000
  cc.own = own
  CS = SimpleNamespace(out=SimpleNamespace(cruiseState=SimpleNamespace(enabled=True, standstill=True), vEgo=0.),
                       acc_distance=0, stock_CCButtons_frames=[], driver_resume=driver_resume,
                       ecm_standstill_ready=ecm_ready)
  cc._resume_buttons(SimpleNamespace(cruiseControl=SimpleNamespace(resume=False)), CS, [])
  return cc.resume_hold_frames, cc.drive_off_request


class TestVolvoCameraRules(unittest.TestCase):
  def test_traction_continuous_at_drive_switch(self):
    # Coast and drive traction meet at the DRIVE threshold, like the camera
    a = CCP.DRIVE_ENTER
    coast = volvocan.fsm3_traction(a, LongMode.COAST) - 256
    drive = volvocan.fsm3_traction(a, LongMode.DRIVE)
    assert drive - coast <= 6

  def test_uphill_coast_is_not_braking(self):
    # Coast on a 5.4 deg climb is not braking
    assert next_long_mode(LongMode.COAST, -0.84) == LongMode.BRAKE
    assert next_long_mode(LongMode.COAST, -0.84, offset(5.4)) == LongMode.COAST
    assert next_long_mode(LongMode.COAST, -1.5, offset(5.4)) == LongMode.BRAKE

  def test_uphill_coast_overshoot_is_not_braking(self):
    # Coast-cap overshoot on a 5 deg climb
    assert next_long_mode(LongMode.COAST, -1.15, offset(5.0)) == LongMode.COAST
    assert next_long_mode(LongMode.COAST, -1.6, offset(5.0)) == LongMode.BRAKE
    # Holds down to the usual exit
    assert next_long_mode(LongMode.BRAKE, -0.8, offset(5.0)) == LongMode.BRAKE

  def test_downhill_brakes_earlier(self):
    # Downhill brakes earlier
    assert next_long_mode(LongMode.COAST, -0.4) == LongMode.COAST
    assert next_long_mode(LongMode.COAST, -0.4, offset(-1.5)) == LongMode.BRAKE
    assert offset(-10.) == CCP.DOWNHILL_BRAKE_OFFSET_MAX
    # BRAKE exit stays at or below 0
    assert next_long_mode(LongMode.BRAKE, 0.01, offset(-10.)) == LongMode.COAST

  def test_slope_offset_fades_out_slow(self):
    cc = SimpleNamespace(orientationNED=[0., math.radians(3.), 0.])  # 3 deg uphill
    lo, hi = CCP.BRAKE_ENTER_BP
    assert CarController._slope_brake_offset(cc, lo) == 0.
    assert CarController._slope_brake_offset(cc, hi) == CarController._slope_brake_offset(cc)
    assert math.isclose(CarController._slope_brake_offset(cc, (lo + hi) / 2), CarController._slope_brake_offset(cc) / 2)

  def test_flat_unchanged(self):
    assert offset(0.) == 0.
    assert CarController._slope_brake_offset(SimpleNamespace(orientationNED=[])) == 0.

  def test_jerk_limit_only_cuts_jumps(self):
    assert abs(limited(1.3, 0.0) - CCP.JERK_UP * 0.02) < 1e-9               # rising moderate
    assert abs(limited(-3.5, -1.0) - (-1.0 - CCP.JERK_DOWN * 0.02)) < 1e-9  # braking only cut on jumps
    assert limited(-0.4, -0.2) == -0.4                   # the planner's own steps pass
    # 0 to -3 m/s^2 in 0.25 s, not 0.75 s as before
    a, frames = 0., 0
    while a > -3.:
      a, frames = limited(-3., a), frames + 1
    assert frames * 0.02 <= 0.26

  def test_jerk_limit_reaches_target(self):
    a = 1.3
    for _ in range(100):
      a = limited(-0.4, a)
    assert a == -0.4

  def test_template_never_keeps_the_camera_ack(self):
    """The camera's ACC_Check (engaging at standstill) left in the template made the ECM brake in the drive-off (8a3)."""
    cc, CS = owner(), car()
    CS.stock_FSM3["ACC_Check"] = 1
    cc._ownership(control(long_active=False), CS)
    assert cc.tpl_fsm3["data"]["ACC_Check"] == 0
    assert CS.stock_FSM3["ACC_Check"] == 1  # the camera's frame untouched

  def test_op_owns_the_ecm_at_highway_speed(self):
    # The camera's ACC shown standby whenever OP's long is on, so it never disagrees with OP
    cc, CS, CC = owner(), car(v=30., standstill=False), control(accel=0.5)
    owning(cc, CS, CC)
    CS.stock_FSM0_frames = [{"Byte_0": 0, "ACC_AbortCode": 0, "ACC_Enabled": 0}]  # the camera in standby
    for _ in range(int(5. / DT_CTRL)):
      cc._ownership(CC, CS)
    assert cc.own and not cc.stopping
    CC.longActive = CC.enabled = False
    cc._ownership(CC, CS)
    assert not cc.own and cc.exit_standby_frames == 1  # standby until the ECM drops

  def test_no_ownership_before_the_templates(self):
    cc, CS = owner(), car(cam_enabled=0)  # the camera not engaged yet: nothing clean to replay
    cc._ownership(control(), CS)
    assert not cc.own

  def test_templates_only_from_this_engagement(self):
    # A data template from an earlier engagement (b0 bit6 off) made the ECM drop the drive-off
    cc, CS, CC = owner(), car(v=20., standstill=False), control()
    CS.stock_FSM3["Byte_01"] = 0x15
    owning(cc, CS, CC)
    CC.longActive = CC.enabled = CS.ecm_acc_engaged = False
    for _ in range(2):
      cc._ownership(CC, CS)
    assert not cc.own and cc.tpl_fsm3 == {}
    CC.longActive = CC.enabled = CS.ecm_acc_engaged = True
    CS.stock_FSM3 = {**CS.stock_FSM3, "Byte_01": 0x1D, "FrameKind": 0}
    cc._ownership(CC, CS)
    assert not cc.own  # only the type frame seen so far
    CS.stock_FSM3 = {**CS.stock_FSM3, "FrameKind": 0x81}
    cc._ownership(CC, CS)
    assert cc.own and cc.tpl_fsm3["data"]["Byte_01"] == 0x1D

  def test_lead_speed_live_while_owning(self):
    # The dashboard's lead speed (FSM4 b3) from the camera's live frame, not the frozen template
    cc, CS, CC = owner(), car(v=14., standstill=False), control(accel=0.)
    CS.stock_FSM4_frames = [{**CS.stock_FSM4_frames[0], "ACC_LeadSpeed": 50}]
    owning(cc, CS, CC)
    assert cc.tpl_fsm4["ACC_LeadSpeed"] == 50
    for speed in (48, 31, 0):
      CS.stock_FSM4_frames = [{**CS.stock_FSM4_frames[0], "ACC_LeadSpeed": speed}]
      assert cc._relay_fsm4(CS)[0][1][3] == speed

  def test_driver_gas_in_the_stop_drives_off_engaged(self):
    cc, CC, CS = stopped()
    CS.out.gasPressed, CC.longActive = True, False
    cc._ownership(CC, CS)
    assert cc.own and cc.driver_gas and cc.driving_off
    assert not cc.standstill and not cc.holding
    assert not fsm4_brake_requested(cc, CS)  # no brake from OP on the gas

  def test_disengaged_on_the_gas_ends_the_stop(self):
    cc, CC, CS = stopped()
    CS.out.gasPressed, CC.longActive, CC.enabled = True, False, False
    cc._ownership(CC, CS)
    assert not cc.own and not cc.driver_gas

  def test_gas_release_keeps_owning_until_op_long_is_back(self):
    cc, CC, CS = stopped()
    CS.out.gasPressed, CC.longActive = True, False
    cc._ownership(CC, CS)
    CS.out.gasPressed = False  # pedal released, OP's long back a frame later
    cc._ownership(CC, CS)
    assert cc.own and cc.driver_gas
    CC.longActive = True
    cc._ownership(CC, CS)
    assert cc.own and not cc.driver_gas

  def test_short_stop_drives_off_on_traction(self):
    cc, CC, CS = stopped(seconds=1.)
    CC.actuators.accel = 0.5
    cc._ownership(CC, CS)
    assert cc.own and not cc.stopping and not cc.holding and not cc.standstill

  def test_long_stop_waits_for_the_resume(self):
    cc, CC, CS = stopped()
    CC.actuators.accel = 0.5
    cc._ownership(CC, CS)
    assert cc.stopping and cc.holding and cc.standstill

  def test_ecm_in_standstill_waits_for_the_resume(self):
    cc, CC, CS = stopped(seconds=1.)
    CS.ecm_standstill_ready, CC.actuators.accel = True, 0.5
    cc._ownership(CC, CS)
    assert cc.stopping and cc.holding

  def test_driver_resume_drives_off_ops_stop(self):
    assert resume_buttons_after(True, True) == (CCP.RESUME_HOLD_FRAMES - 1, True)
    assert resume_buttons_after(False, True) == (0, False)
    assert resume_buttons_after(True, False) == (0, False)  # the camera's own stop takes it by itself

  def test_driver_resume_does_not_wait_for_the_ecm_ready(self):
    # The ECM releases its hold on the driver's Resume at once
    assert resume_buttons_after(True, True, ecm_ready=False) == (CCP.RESUME_HOLD_FRAMES - 1, True)

  def test_engaged_at_a_stop_starts_in_standstill(self):
    # Engaged behind a stopped lead that soon left: OP must hold and resume, not ask traction of a holding car
    cc, CS, CC = owner(), car(hold=True), control(accel=0.6)
    owning(cc, CS, CC)
    assert cc.stopping and cc.standstill
    for _ in range(10):
      cc._ownership(CC, CS)
    assert cc.stopping and cc.holding and cc.standstill

  def test_fsm0_is_the_live_frame_with_the_acc_engaged(self):
    # Recorded standby frames, before and after the camera changes mode (Byte_0 00/10 -> 05/15) with OP owning the ECM:
    # the car must keep getting both alternating frames, or it flags the camera 1 s later
    cc = owner()
    cc.own = True
    parser = CANParser("volvo_v60_2015_pt", [("FSM0", 100)], 2)
    for i, h in enumerate(("0063820091955f80", "1063820091955ffa", "05e3820091955f00", "15e3820091955f7a", "15e3820491955f7a")):
      stock = bytes.fromhex(h)
      parser.update([(i * 10_000_000, [(0x51, stock, 2)])])
      for lead in (True, False):
        out = volvocan.create_fsm0(cc.packer, cc._fsm0(dict(parser.vl["FSM0"]), lead), True)[1]
        assert out[2] == 0x86 | lead and out[3] == 0  # ACC engaged, OP's lead, no abort code
        assert out[:2] == stock[:2] and out[4:] == stock[4:]


if __name__ == "__main__":
  unittest.main()
