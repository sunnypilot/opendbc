import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP


class TestToyotaAutoHoldFlags(unittest.TestCase):
  def _setup(self, car_name, params, alpha_long=True):
    fingerprint = gen_empty_fingerprint()
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, fingerprint, [], alpha_long, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, [], alpha_long, False, False)
    setup_interfaces(CarInterface, CP, CP_SP, [params])
    return CP, CP_SP

  def test_eligible_car_sets_both_flags(self):
    for car_name in ("TOYOTA_PRIUS_TSS2", "TOYOTA_COROLLA_TSS2"):
      with self.subTest(car_name=car_name):
        cp, cp_sp = self._setup(car_name, {"ToyotaAutoHold": "1"})
        self.assertTrue(cp.openpilotLongitudinalControl)
        self.assertTrue(cp_sp.flags & ToyotaFlagsSP.AUTO_BRAKE_HOLD)
        self.assertTrue(cp_sp.safetyParam & ToyotaSafetyFlagsSP.AUTO_BRAKE_HOLD)

  def test_default_off(self):
    cp, cp_sp = self._setup("TOYOTA_PRIUS_TSS2", {})
    self.assertFalse(cp_sp.flags & ToyotaFlagsSP.AUTO_BRAKE_HOLD)
    self.assertFalse(cp_sp.safetyParam & ToyotaSafetyFlagsSP.AUTO_BRAKE_HOLD)

  def test_excluded_platforms(self):
    for car_name in ("TOYOTA_PRIUS", "TOYOTA_RAV4_PRIME", "TOYOTA_CHR_TSS2"):
      with self.subTest(car_name=car_name):
        cp, cp_sp = self._setup(car_name, {"ToyotaAutoHold": "1"})
        self.assertFalse(cp_sp.flags & ToyotaFlagsSP.AUTO_BRAKE_HOLD)
        self.assertFalse(cp_sp.safetyParam & ToyotaSafetyFlagsSP.AUTO_BRAKE_HOLD)

  def test_requires_openpilot_longitudinal(self):
    cp, cp_sp = self._setup("TOYOTA_PRIUS_TSS2", {"ToyotaAutoHold": "1", "ToyotaEnforceStockLongitudinal": "1"})
    self.assertFalse(cp.openpilotLongitudinalControl)
    self.assertFalse(cp_sp.flags & ToyotaFlagsSP.AUTO_BRAKE_HOLD)
    self.assertFalse(cp_sp.safetyParam & ToyotaSafetyFlagsSP.AUTO_BRAKE_HOLD)


if __name__ == "__main__":
  unittest.main()
