"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.hyundai.values import CAR, DBC

DBC_NAME = DBC[CAR.KIA_EV6][Bus.pt]
LANELINE_CURVATURE_START_BIT, LANELINE_CURVATURE_SIZE = 100, 5


class TestLanelineCurvature(unittest.TestCase):
  def test_the_value_is_the_raw_sign_magnitude_field(self):
    # 5-bit sign-magnitude on the wire: 0 straight, 1..15 left, 16..30 right
    packer = CANPacker(DBC_NAME)
    parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], 0)
    for counter, value in enumerate((0, 1, 15, 16, 30)):
      with self.subTest(value=value):
        msg = packer.make_can_msg("CCNC_0x161", 0, {"COUNTER": counter, "LANELINE_CURVATURE": value})
        raw = int.from_bytes(msg[1], "little") >> LANELINE_CURVATURE_START_BIT & ((1 << LANELINE_CURVATURE_SIZE) - 1)
        self.assertEqual(raw, value)
        parser.update([(0, [msg])])
        self.assertEqual(parser.vl["CCNC_0x161"]["LANELINE_CURVATURE"], value)


if __name__ == "__main__":
  unittest.main()
