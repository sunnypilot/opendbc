import unittest

from opendbc.can import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.ford.carstate_ext import get_speed_limit


def parser():
  return CANParser("ford_lincoln_base_pt", [("Traffic_RecognitnData", float("nan"))], 2)


def frame(limit, unit=2, status=2, bus=2):
  return 973, bytes([0, status, 0, limit, 0, unit << 2, 0, 0]), bus


class TestTSR(unittest.TestCase):
  def test_units(self):
    for unit, factor in [(2, CV.MPH_TO_MS), (1, CV.KPH_TO_MS)]:
      for status in range(8):
        with self.subTest(unit=unit, status=status):
          cp = parser()
          for limit in range(15, 251):
            cp.update([(limit, [frame(limit, unit, status)])])
            self.assertEqual(get_speed_limit(cp), limit * factor if status in (2, 3, 4) else 0.)

  def test_invalid(self):
    cp = parser()
    for limit in (*range(15), *range(251, 256)):
      with self.subTest(limit=limit):
        cp.update([(1, [frame(limit)])])
        self.assertEqual(get_speed_limit(cp), 0.)
    for unit in (0, 3):
      with self.subTest(unit=unit):
        cp.update([(2, [frame(45, unit)])])
        self.assertEqual(get_speed_limit(cp), 0.)

  def test_optional(self):
    cp = parser()
    cp.update([(10_000_000_000, [frame(45, bus=0)])])
    self.assertEqual(get_speed_limit(cp), 0.)
    self.assertTrue(cp.can_valid)
    cp.update([(11_000_000_000, [frame(45)])])
    self.assertEqual(get_speed_limit(cp), 45 * CV.MPH_TO_MS)
    cp.update([(12_999_999_999, [])])
    self.assertEqual(get_speed_limit(cp), 45 * CV.MPH_TO_MS)
    cp.update([(13_000_000_000, [])])
    self.assertEqual(get_speed_limit(cp), 0.)
    self.assertTrue(cp.can_valid)
