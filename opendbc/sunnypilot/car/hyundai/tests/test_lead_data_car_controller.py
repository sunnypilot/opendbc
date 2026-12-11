import unittest
from enum import IntFlag

from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadDataCarController, CanLeadData, CanFdLeadData
from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags


def make_carparams(flags: IntFlag = HyundaiFlags.LEGACY):
  cp = structs.CarParams()
  cp.carFingerprint = "HYUNDAI_SONATA"
  cp.flags = flags.value
  return cp


def make_carcontrolsp(leadDistance=10.0, leadRelSpeed=0.0, leadVisible=True):
  c = structs.CarControlSP()
  c.leadOne.dRel = leadDistance
  c.leadOne.vRel = leadRelSpeed
  c.leadOne.status = leadVisible
  return c


class TestLeadDataCarController(unittest.TestCase):
  def test_update_object_gap(self):
    ctrl = LeadDataCarController(make_carparams())
    # Initial value should be 0
    self.assertEqual(ctrl.object_gap, 0)

    # Set to 15 (should become 2 after hysteresis)
    for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES):
      ctrl._update_object_gap(15)
    self.assertEqual(ctrl.object_gap, 2)

    # Set to 22 (should become 3 after hysteresis)
    for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES):
      ctrl._update_object_gap(22)
    self.assertEqual(ctrl.object_gap, 3)

    # Set to 0 (should become 0 after hysteresis)
    for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES):
      ctrl._update_object_gap(0)
    self.assertEqual(ctrl.object_gap, 0)

  def test_update_lead_visible_hysteresis(self):
    ctrl = LeadDataCarController(make_carparams())
    ctrl._update_lead_visible_hysteresis(True)
    self.assertIsInstance(ctrl.lead_visible, bool)
    ctrl._update_lead_visible_hysteresis(False)
    self.assertIsInstance(ctrl.lead_visible, bool)

  def test_update(self):
    ctrl = LeadDataCarController(make_carparams())
    sp = make_carcontrolsp(leadDistance=25, leadRelSpeed=-0.5, leadVisible=True)
    ctrl.update_lead_data(sp)
    self.assertEqual(ctrl.lead_distance, 25)
    self.assertEqual(ctrl.lead_rel_speed, -0.5)
    self.assertIsInstance(ctrl.lead_visible, bool)

  def test_lead_data_can(self):
    ctrl = LeadDataCarController(make_carparams())
    ctrl.object_gap = 1
    ctrl.lead_distance = 10
    ctrl.lead_rel_speed = -0.3
    ctrl.lead_visible = True
    ld = ctrl.lead_data
    self.assertIsInstance(ld, CanLeadData)
    self.assertEqual(ld.object_rel_gap, 2)

  def test_lead_data_canfd(self):
    ctrl = LeadDataCarController(make_carparams(HyundaiFlags.CANFD))
    ctrl.object_gap = 1
    ctrl.lead_distance = 10
    ctrl.lead_rel_speed = 1.0
    ctrl.lead_visible = True
    ld = ctrl.lead_data
    self.assertIsInstance(ld, CanFdLeadData)
    self.assertEqual(ld.object_rel_gap, 1)


class TestCameraSccLeadHud(unittest.TestCase):
  def test_desired_follow_distance_matches_long_mpc(self):
    from opendbc.sunnypilot.car.hyundai.lead_data_ext import desired_follow_distance
    self.assertAlmostEqual(desired_follow_distance(20.0, 2), 1.45 * 20 + 6.0)
    self.assertAlmostEqual(desired_follow_distance(20.0, 1), 1.25 * 20 + 6.0)
    self.assertAlmostEqual(desired_follow_distance(20.0, 3), 1.45 * 20 + 6.0)
    self.assertAlmostEqual(desired_follow_distance(0.0, 2), 6.0)
    self.assertEqual(desired_follow_distance(200.0, 2), 204.6)

  def test_smoothing_camera_scc_only(self):
    CP = structs.CarParams()
    CP.flags = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC)
    lead = LeadDataCarController(CP)
    self.assertTrue(lead.lead_distance_smooth)
    self.assertEqual(lead.lead_data.lead_distance, 204.6)

    CP = structs.CarParams()
    CP.flags = int(HyundaiFlags.CANFD)
    self.assertFalse(LeadDataCarController(CP).lead_distance_smooth)

  def test_camera_scc_acc_control(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car.hyundai.hyundaicanfd import CanBus, create_acc_control
    from types import SimpleNamespace
    packer = CANPacker("hyundai_canfd_generated")
    tuning = SimpleNamespace(stopping=False, actual_accel=0.0, jerk_lower=0, jerk_upper=0, comfort_band_upper=0, comfort_band_lower=0)
    hud = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0)
    CAN = CanBus(None, {0: {}, 1: {}, 2: {}})
    parser = CANParser("hyundai_canfd_generated", [("SCC_CONTROL", 50)], CAN.ECAN)

    def send(enabled, main_on, gas, lead):
      msg = create_acc_control(packer, CAN, enabled, 0, 0, False, gas, 100, hud, lead, main_on, tuning, camera_scc=True, v_ego=20.0)
      parser.update([(0, [msg])])
      return parser.vl["SCC_CONTROL"]

    # target 1.45 * 20 + 6 = 35 m; a closing lead inside it is being followed
    lead = CanFdLeadData(3, 30.3, -1.0, True, lead_following=True)
    for enabled, main_on, gas, obj_sta, target, gap, bars in ((True, True, False, 2, 35.0, 3, 2), (False, True, False, 1, 204.6, 0, 0),
                                                             (True, True, True, 1, 35.0, 3, 2), (False, False, False, 0, 204.6, 0, 0)):
      vl = send(enabled, main_on, gas, lead)
      self.assertEqual(vl["SCC_ObjSta"], obj_sta)
      self.assertAlmostEqual(vl["TARGET_DISTANCE"], target, places=1)
      self.assertAlmostEqual(vl["ACC_ObjDist"], 30.3, places=1)
      self.assertEqual(vl["ZEROS_6"], 0x100)
      self.assertEqual(vl["ObjGap"], gap)
      self.assertEqual(vl["DISTANCE_SETTING"], bars)

    # far, pulling away, at set speed, not braking: seen, not followed
    self.assertEqual(send(True, True, False, CanFdLeadData(5, 60.0, 1.0, True))["SCC_ObjSta"], 1)
    self.assertEqual(send(True, True, False, CanFdLeadData(0, 204.6, 0.0, False))["SCC_ObjSta"], 0)

  def test_camera_scc_following_held(self):
    from types import SimpleNamespace
    CP = structs.CarParams()
    CP.flags = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC)
    ctrl = LeadDataCarController(CP)

    def step(distance, rel_speed, accel):
      CC = SimpleNamespace(actuators=SimpleNamespace(accel=accel), hudControl=SimpleNamespace(setSpeed=20.0, leadDistanceBars=2))
      ctrl.update_lead_data(make_carcontrolsp(distance, rel_speed, True), 20.0, CC)
      return ctrl.lead_data.lead_following

    # target 35 m at 20 m/s: closing inside it is followed, far and pulling away at set speed is not
    # a change shows after LEAD_HYSTERESIS_FRAMES in a row; a shorter blip is held
    for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES - 1):
      self.assertFalse(step(30.0, -1.0, -0.5))
    self.assertTrue(step(30.0, -1.0, -0.5))
    for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES - 1):
      self.assertTrue(step(60.0, 1.0, 0.2))
    self.assertTrue(step(30.0, -1.0, -0.5))
    for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES - 1):
      self.assertTrue(step(60.0, 1.0, 0.2))
    self.assertFalse(step(60.0, 1.0, 0.2))

  def test_camera_scc_object_gap_by_headway(self):
    CP = structs.CarParams()
    CP.flags = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC)
    ctrl = LeadDataCarController(CP)
    # headway past 4 m at 20 m/s: 1.0 s, 1.2 s, 1.5 s, 2.5 s
    for distance, gap in ((24.0, 2), (28.0, 3), (34.0, 4), (54.0, 5), (0, 0)):
      for _ in range(ctrl.LEAD_HYSTERESIS_FRAMES):
        ctrl._update_object_gap(distance, 20.0)
      self.assertEqual(ctrl.object_gap, gap)
