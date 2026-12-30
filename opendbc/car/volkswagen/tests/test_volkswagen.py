import random
import re
import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car import DT_CTRL
from opendbc.car.structs import CarParams
from opendbc.car.volkswagen import mlbcan, mqbcan, pqcan
from opendbc.car.volkswagen.carcontroller import HCAMitigation
from opendbc.car.volkswagen.values import CAR, CarControllerParams as CCP, WMI, match_fw_to_car_fuzzy
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS

Ecu = CarParams.Ecu

CHASSIS_CODE_PATTERN = re.compile('[A-Z0-9]{2}')
# TODO: determine the unknown groups
SPARE_PART_FW_PATTERN = re.compile(b'\xf1\x87(?P<gateway>[0-9][0-9A-Z]{2})(?P<unknown>[0-9][0-9A-Z][0-9])(?P<unknown2>[0-9A-Z]{2}[0-9])([A-Z0-9]| )')


class TestVolkswagenHCAMitigation(unittest.TestCase):
  STUCK_TORQUE_FRAMES = round(CCP.STEER_TIME_STUCK_TORQUE / (DT_CTRL * CCP.STEER_STEP))

  def test_same_torque_mitigation(self):
    """Same-torque nudge fires at the threshold, in the correct direction, and resets cleanly."""
    hca_mitigation = HCAMitigation(CCP)

    for actuator_value in (-CCP.STEER_MAX, -1, 0, 1, CCP.STEER_MAX):
      hca_mitigation.update(0, 0)  # Reset mitigation state
      for frame in range(self.STUCK_TORQUE_FRAMES + 2):
        should_nudge = actuator_value != 0 and frame == self.STUCK_TORQUE_FRAMES
        expected_torque = actuator_value - (1, -1)[actuator_value < 0] if should_nudge else actuator_value
        assert hca_mitigation.update(actuator_value, actuator_value) == expected_torque, f"{frame=}"

class TestVolkswagenPlatformConfigs(unittest.TestCase):
  def test_spare_part_fw_pattern(self):
    # Relied on for determining if a FW is likely VW
    for platform, ecus in FW_VERSIONS.items():
      with self.subTest(platform=platform.value):
        for fws in ecus.values():
          for fw in fws:
            assert SPARE_PART_FW_PATTERN.match(fw) is not None, f"Bad FW: {fw}"

  def test_chassis_codes(self):
    for platform in CAR:
      with self.subTest(platform=platform.value):
        assert len(platform.config.wmis) > 0, "WMIs not set"
        assert len(platform.config.chassis_codes) > 0, "Chassis codes not set"
        assert all(CHASSIS_CODE_PATTERN.match(cc) for cc in
                   platform.config.chassis_codes), "Bad chassis codes"

        # No two platforms should share chassis codes
        for comp in CAR:
          if platform == comp:
            continue
          assert set() == platform.config.chassis_codes & comp.config.chassis_codes, \
                           f"Shared chassis codes: {comp}"

  def test_custom_fuzzy_fingerprinting(self):
    all_radar_fw = list({fw for ecus in FW_VERSIONS.values() for fw in ecus[Ecu.fwdRadar, 0x757, None]})

    for platform in CAR:
      with self.subTest(platform=platform.name):
        for wmi in WMI:
          for chassis_code in platform.config.chassis_codes | {"00"}:
            vin = ["0"] * 17
            vin[0:3] = wmi
            vin[6:8] = chassis_code
            vin = "".join(vin)

            # Check a few FW cases - expected, unexpected
            for radar_fw in random.sample(all_radar_fw, 5) + [b'\xf1\x875Q0907572G \xf1\x890571', b'\xf1\x877H9907572AA\xf1\x890396']:
              should_match = ((wmi in platform.config.wmis and chassis_code in platform.config.chassis_codes) and
                              radar_fw in all_radar_fw)

              live_fws = {(0x757, None): {radar_fw}}
              matches = match_fw_to_car_fuzzy(live_fws, vin, FW_VERSIONS)

              expected_matches = {platform} if should_match else set()
              assert expected_matches == matches, "Bad match"


class TestVolkswagenMQBAccOverride(unittest.TestCase):
  @staticmethod
  def _decode_msg(dbc, addr, data):
    msg = next(m for m in dbc.msgs.values() if m.address == addr)
    out = {}
    for sig in msg.sigs.values():
      raw = sig.get_raw_value(data)
      if sig.is_signed:
        raw -= ((raw >> (sig.size - 1)) & 1) << sig.size
      out[sig.name] = raw * sig.factor + sig.offset
    return out

  def test_acc_control_and_hud_status_values(self):
    cases = [
      ((False, False, False, False), 0),
      ((True, False, False, False), 2),
      ((True, False, True, False), 3),
      ((True, False, False, True), 4),
      ((True, True, False, True), 6),
      ((True, True, True, False), 6),
    ]
    for args, expected in cases:
      with self.subTest(args=args):
        assert mqbcan.acc_control_value(*args) == expected
        assert mqbcan.acc_hud_status_value(*args) == expected
        pqcan.acc_control_value(*args)
        pqcan.acc_hud_status_value(*args)
        mlbcan.acc_control_value(*args)
        mlbcan.acc_hud_status_value(*args)

  def test_acc_accel_control_and_hud_override_packing(self):
    packer = CANPacker("vw_mqb")
    dbc = DBC("vw_mqb")

    # Gas override: ACC_Status_ACC == 4, 0.0 m/s^2 accel, active StartStopp/jerk/Freilauf
    acc_06_msg, acc_07_msg = mqbcan.create_acc_accel_control(
      packer, 0, 2, acc_enabled=False, accel=0.0, acc_control=4,
      stopping=False, starting=False, esp_hold=False,
    )
    acc_06 = self._decode_msg(dbc, acc_06_msg[0], acc_06_msg[1])
    acc_07 = self._decode_msg(dbc, acc_07_msg[0], acc_07_msg[1])
    assert acc_06["ACC_Status_ACC"] == 4
    self.assertAlmostEqual(acc_06["ACC_Sollbeschleunigung_02"], 0.0, places=3)
    assert acc_06["ACC_StartStopp_Info"] == 1
    self.assertAlmostEqual(acc_06["ACC_neg_Sollbeschl_Grad_02"], 4.0, places=3)
    self.assertAlmostEqual(acc_06["ACC_pos_Sollbeschl_Grad_02"], 4.0, places=3)
    self.assertAlmostEqual(acc_07["ACC_Sollbeschleunigung_02"], 0.0, places=3)
    assert acc_07["ACC_Freilauf_Info"] == 2

    # Standby: ACC_Status_ACC == 2, neutral 3.01 accel, inactive StartStopp/jerk/Freilauf
    acc_06_sb, acc_07_sb = mqbcan.create_acc_accel_control(
      packer, 0, 2, acc_enabled=False, accel=0.0, acc_control=2,
      stopping=False, starting=False, esp_hold=False,
    )
    acc_06_sb_d = self._decode_msg(dbc, acc_06_sb[0], acc_06_sb[1])
    acc_07_sb_d = self._decode_msg(dbc, acc_07_sb[0], acc_07_sb[1])
    assert acc_06_sb_d["ACC_Status_ACC"] == 2
    self.assertAlmostEqual(acc_06_sb_d["ACC_Sollbeschleunigung_02"], 3.01, places=3)
    assert acc_06_sb_d["ACC_StartStopp_Info"] == 0
    self.assertAlmostEqual(acc_06_sb_d["ACC_neg_Sollbeschl_Grad_02"], 0.0, places=3)
    self.assertAlmostEqual(acc_06_sb_d["ACC_pos_Sollbeschl_Grad_02"], 0.0, places=3)
    assert acc_07_sb_d["ACC_Freilauf_Info"] == 0

    # Active: ACC_Status_ACC == 3, commanded accel, active StartStopp/jerk/Freilauf
    acc_06_act, acc_07_act = mqbcan.create_acc_accel_control(
      packer, 0, 2, acc_enabled=True, accel=-0.5, acc_control=3,
      stopping=False, starting=False, esp_hold=False,
    )
    acc_06_act_d = self._decode_msg(dbc, acc_06_act[0], acc_06_act[1])
    acc_07_act_d = self._decode_msg(dbc, acc_07_act[0], acc_07_act[1])
    assert acc_06_act_d["ACC_Status_ACC"] == 3
    self.assertAlmostEqual(acc_06_act_d["ACC_Sollbeschleunigung_02"], -0.5, places=3)
    assert acc_06_act_d["ACC_StartStopp_Info"] == 1
    self.assertAlmostEqual(acc_06_act_d["ACC_neg_Sollbeschl_Grad_02"], 4.0, places=3)
    self.assertAlmostEqual(acc_06_act_d["ACC_pos_Sollbeschl_Grad_02"], 4.0, places=3)
    self.assertAlmostEqual(acc_07_act_d["ACC_Sollbeschleunigung_02"], -0.5, places=3)
    assert acc_07_act_d["ACC_Freilauf_Info"] == 2

    # HUD ACC_02 during override: ACC_Status_Anzeige == 4
    acc_02_msg = mqbcan.create_acc_hud_control(packer, 0, 4, 100.0, 0, 2)
    acc_02 = self._decode_msg(dbc, acc_02_msg[0], acc_02_msg[1])
    assert acc_02["ACC_Status_Anzeige"] == 4
