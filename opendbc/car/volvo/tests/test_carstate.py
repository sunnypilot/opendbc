import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, ButtonType, CanData, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volvo.carstate import CarState
from opendbc.car.volvo.interface import CarInterface
from opendbc.car.volvo.values import CAR, DBC, EcmAccState

GearShifter = structs.CarState.GearShifter
CCBUTTONS = 0x127
IDLE = bytes.fromhex("88108761a7ff0000")  # CCButtons, no button pressed


def new_car():
  cp = CarInterface.get_non_essential_params(CAR.VOLVO_V60)
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.VOLVO_V60)
  return CarState(cp, cp_sp), CarState.get_can_parsers(cp, cp_sp)


def step(car, t, dat):
  cs, parsers = car
  for parser in parsers.values():
    parser.update([(t, [CanData(CCBUTTONS, dat, 0)])])
  ret, _ = cs.update(parsers)
  return [(be.type, be.pressed) for be in ret.buttonEvents]


class TestVolvoCarState(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC[CAR.VOLVO_V60][Bus.pt])

  def test_tsr_speed_limit(self):
    for tsr_kph in (0, 30, 80, 120):
      with self.subTest(tsr_kph=tsr_kph):
        cs, parsers = new_car()
        addr, dat, bus = self.packer.make_can_msg("FSM5", 2, {"TSR_Speed": tsr_kph})
        for parser in parsers.values():
          parser.update([(1_000_000, [CanData(addr, dat, bus)])])
        _, ret_sp = cs.update(parsers)
        self.assertAlmostEqual(ret_sp.speedLimit, tsr_kph * CV.KPH_TO_MS, places=5)

  def test_gear_lever(self):
    cases = [
      (0, 0, GearShifter.park),
      (1, 0, GearShifter.reverse),
      (1, 8, GearShifter.reverse),
      (2, 0, GearShifter.neutral),
      (3, 40, GearShifter.drive),
    ]
    for gear, speed_kph, expected in cases:
      with self.subTest(gear=gear, speed_kph=speed_kph):
        cs, parsers = new_car()
        msgs = [self.packer.make_can_msg("GearSelector", 0, {"GearLever": gear}),
                self.packer.make_can_msg("VehicleSpeed1", 0, {"VehicleSpeed": speed_kph})]
        for parser in parsers.values():
          parser.update([(1_000_000, [CanData(*m) for m in msgs])])
        ret, _ = cs.update(parsers)
        self.assertEqual(ret.gearShifter, expected)

  def test_lka_press_events(self):
    cs, parsers = new_car()
    events = []
    for t, lka in enumerate((1, 1, 0, 0, 1)):
      msgs = [self.packer.make_can_msg("CCButtons", 0, {"LKA_State": lka})]
      for parser in parsers.values():
        parser.update([(1_000_000 * (t + 1), [CanData(*m) for m in msgs])])
      ret, _ = cs.update(parsers)
      events.append([(be.type, be.pressed) for be in ret.buttonEvents if be.type == ButtonType.lkas])
    # one press and release per LKA_State flip (MADS toggles on it), none at start
    flip = [(ButtonType.lkas, True), (ButtonType.lkas, False)]
    self.assertEqual(events, [[], [], flip, [], flip])

  def test_driver_resume_events(self):
    # Resume needs the bit set and its inverted copy cleared (recorded frames)
    car = new_car()
    resume = bytes.fromhex("88108761a7df0020")
    no_inv = bytes.fromhex("88108761a7ff0020")
    self.assertEqual(step(car, 1_000_000, IDLE), [])
    self.assertEqual(step(car, 2_000_000, no_inv), [])
    self.assertEqual(step(car, 3_000_000, resume), [(ButtonType.resumeCruise, True)])
    self.assertEqual(step(car, 4_000_000, resume), [])
    self.assertEqual(step(car, 5_000_000, IDLE), [(ButtonType.resumeCruise, False)])

  def test_set_plus_stopped_is_not_accel(self):
    # Stopped, Set+ only sets the speed: an accelCruise there reads as "go" to the planner
    for speed_kph, expected in ((0, []), (40, [(ButtonType.accelCruise, False)])):
      with self.subTest(speed_kph=speed_kph):
        cs, parsers = new_car()
        events = []
        for t, set_kph in enumerate((30, 30, 35)):
          msgs = [self.packer.make_can_msg("EngineData", 0, {"ACC_State_ECM": EcmAccState.ENGAGED}),
                  self.packer.make_can_msg("VehicleSpeed1", 0, {"VehicleSpeed": speed_kph}),
                  self.packer.make_can_msg("ACC_Speed", 0, {"ACC_Speed": set_kph})]
          for parser in parsers.values():
            parser.update([(1_000_000 * (t + 1), [CanData(*m) for m in msgs])])
          ret, _ = cs.update(parsers)
          events = [(be.type, be.pressed) for be in ret.buttonEvents]
        self.assertEqual(events, expected)


if __name__ == "__main__":
  unittest.main()
