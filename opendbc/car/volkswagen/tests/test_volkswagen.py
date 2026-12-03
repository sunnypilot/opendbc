import random
import re
import unittest

from opendbc.car import DT_CTRL, gen_empty_fingerprint
from opendbc.car.structs import CarParams
from opendbc.car.volkswagen.carcontroller import HCAMitigation
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, CarControllerParams as CCP, VolkswagenSafetyFlags, WMI, match_fw_to_car_fuzzy
from opendbc.sunnypilot.car.volkswagen.values import VolkswagenFlagsSP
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


class TestVolkswagenCarInterface(unittest.TestCase):
  @staticmethod
  def _get_params(messages_by_bus, alpha_long=False):
    fingerprint = gen_empty_fingerprint()
    for bus, messages in messages_by_bus.items():
      for message in messages:
        fingerprint[bus][message] = 8
    CP = CarInterface.get_params(CAR.AUDI_Q3_MK2, fingerprint, [], alpha_long, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.AUDI_Q3_MK2, fingerprint, [], alpha_long, False, False)
    return CP, CP_SP

  def test_mqb_cc_only_detection(self):
    gateway = {1: (0x40,)}  # Airbag_01 on the alt bus: gateway harness, ACC side is bus 2
    cases = (
      ("fwdCamera acc", {0: (0x122,)}, 0),
      ("fwdCamera cc_only", {0: (0x117,)}, VolkswagenFlagsSP.CC_ONLY),
      ("fwdCamera cc_only_no_radar", {}, VolkswagenFlagsSP.CC_ONLY_NO_RADAR),
      ("gateway acc", {**gateway, 2: (0x12E,)}, 0),
      ("gateway cc_only", {**gateway, 2: (0x117,)}, VolkswagenFlagsSP.CC_ONLY),
      ("gateway acc on pt only", {**gateway, 0: (0x122,)}, VolkswagenFlagsSP.CC_ONLY_NO_RADAR),
    )
    for name, messages_by_bus, expected in cases:
      for alpha_long in (False, True):
        with self.subTest(name=name, alpha_long=alpha_long):
          CP, CP_SP = self._get_params(messages_by_bus, alpha_long)
          assert CP_SP.flags & (VolkswagenFlagsSP.CC_ONLY | VolkswagenFlagsSP.CC_ONLY_NO_RADAR) == expected
          if expected:
            assert CP.pcmCruise and not CP.openpilotLongitudinalControl and not CP.alphaLongitudinalAvailable
            assert not CP.safetyConfigs[-1].safetyParam & VolkswagenSafetyFlags.LONG_CONTROL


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
