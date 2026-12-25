"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace

from opendbc.car.toyota.values import CAR
from opendbc.sunnypilot.car.toyota.enhanced_bsm import POLL_RESPONSE_SID, EnhancedBsmCarState


def blindspots(platform, *replies):
  sides, d1, d2 = zip(*replies, strict=True)
  debug = {"BLINDSPOTSIDE": sides, "SERVICE_ID": [POLL_RESPONSE_SID] * len(replies), "BLINDSPOTD1": d1, "BLINDSPOTD2": d2}
  return EnhancedBsmCarState(platform).update(SimpleNamespace(vl_all={"DEBUG": debug}))


class TestEnhancedBsm(unittest.TestCase):

  def test_camry(self):
    # (module, D1, D2) replies from a 2020 Camry SE
    left_idle, left_car = (0x42, 0, 141), (0x42, 49, 141)
    right_idle, right_car = (0x41, 0, 255), (0x41, 48, 5)

    self.assertEqual(blindspots(CAR.TOYOTA_CAMRY, left_idle, right_idle), (False, False))
    self.assertEqual(blindspots(CAR.TOYOTA_CAMRY, left_car, right_idle), (True, False))
    self.assertEqual(blindspots(CAR.TOYOTA_CAMRY, left_idle, right_car), (False, True))

  def test_default(self):
    self.assertEqual(blindspots(CAR.TOYOTA_RAV4H, (0x41, 0, 48), (0x42, 0, 0)), (True, False))
    self.assertEqual(blindspots(CAR.TOYOTA_RAV4H, (0x41, 0, 0), (0x42, 48, 0)), (False, True))
