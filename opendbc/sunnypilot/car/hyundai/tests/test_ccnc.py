"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.sunnypilot.car.hyundai.ccnc import create_ccnc_0x161

DBC_NAME = 'hyundai_canfd_generated'


class TestCcnc0x161(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.CAN = CanBus(None, {0: {}, 1: {}, 2: {}})

  def _sent(self, alerts_2, sounds_2):
    msg_161 = {"ALERTS_2": alerts_2, "SOUNDS_2": sounds_2, "ALERTS_3": 0}
    addr, dat, bus = create_ccnc_0x161(self.packer, self.CAN, 0, msg_161, True, True, False, False, True, False,
                                       structs.CarControl.HUDControl(), 0, 0.0, False, False)
    parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], bus)
    parser.update([(0, [(addr, dat, bus)])])
    return parser.vl["CCNC_0x161"]["ALERTS_2"], parser.vl["CCNC_0x161"]["SOUNDS_2"]

  def test_break_alert_suppressed(self):
    self.assertEqual(self._sent(5, 3), (0, 0))

  def test_break_chime_after_alert_suppressed(self):
    self.assertEqual(self._sent(0, 3), (0, 0))

  def test_other_alert_keeps_sound(self):
    self.assertEqual(self._sent(1, 2), (1, 2))


if __name__ == "__main__":
  unittest.main()
