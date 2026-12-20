import pytest

from opendbc.can import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.ford.carstate_ext import get_speed_limit


def parser():
  return CANParser("ford_lincoln_base_pt", [("Traffic_RecognitnData", float("nan"))], 2)


def frame(limit, unit=2, status=2, bus=2):
  return 973, bytes([0, status, 0, limit, 0, unit << 2, 0, 0]), bus


@pytest.mark.parametrize("status", range(8))
@pytest.mark.parametrize("unit,limits,factor", [(2, (35, 40, 45, 55, 70), CV.MPH_TO_MS), (1, (50, 80, 100), CV.KPH_TO_MS)])
def test_units(status, unit, limits, factor):
  cp = parser()
  for i, limit in enumerate(limits):
    cp.update([(i + 1, [frame(limit, unit, status)])])
    assert get_speed_limit(cp) == (limit * factor if status in (2, 3, 4) else 0.)


def test_invalid():
  cp = parser()
  for limit in (*range(32), *range(251, 256)):
    cp.update([(1, [frame(limit)])])
    assert get_speed_limit(cp) == 0.
  for unit in (0, 3):
    cp.update([(2, [frame(45, unit)])])
    assert get_speed_limit(cp) == 0.


def test_optional():
  cp = parser()
  cp.update([(10_000_000_000, [frame(45, bus=0)])])
  assert get_speed_limit(cp) == 0. and cp.can_valid
  cp.update([(11_000_000_000, [frame(45)])])
  assert get_speed_limit(cp) == 45 * CV.MPH_TO_MS
  cp.update([(13_000_000_000, [])])
  assert get_speed_limit(cp) == 0. and cp.can_valid
