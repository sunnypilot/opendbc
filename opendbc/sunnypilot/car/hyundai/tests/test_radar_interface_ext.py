import unittest

from opendbc.testing import parameterized

from opendbc.can import CANPacker
from opendbc.car import CanData, gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car import Bus
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.escc import ESCC_MSG
from opendbc.sunnypilot.car.hyundai.radar_interface_ext import radar_track_layout
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

ESCC_CARS = [
  (CAR.HYUNDAI_ELANTRA_2021, ESCC_MSG),
]

CAMERA_SCC_CARS = [
  (CAR.HYUNDAI_KONA_EV_2022, 0, 0x420, "SCC11"),
  (CAR.HYUNDAI_IONIQ_5, HyundaiFlags.CANFD_CAMERA_SCC.value, 0x1A0, "SCC_CONTROL"),
]

STANDARD_RADAR_CARS = [
  (CAR.HYUNDAI_ELANTRA_2021, 0),
  (CAR.HYUNDAI_SANTA_FE, 0),
]


class TestRadarInterfaceExt(unittest.TestCase):

  @staticmethod
  def _setup_platform(car_name, additional_flags=0, escc_msg=None):
    """Set up the platform with specific parameters"""
    CarInterface = interfaces[car_name]

    CP = CarInterface.get_non_essential_params(car_name)
    CP.flags |= additional_flags

    CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)

    CI = CarInterface(CP, CP_SP)

    RD = CI.RadarInterface(CP, CP_SP)

    if escc_msg is not None and hasattr(RD, 'use_escc'):
      try:
        RD.use_escc = True
      except AttributeError:
        object.__setattr__(RD, 'use_escc', True)

    return RD, CP, CP_SP

  @parameterized("car_name, escc_msg", ESCC_CARS)
  def test_escc_radar_interface(self, car_name, escc_msg):
    """Test radar interface for ESCC-enabled cars"""
    RD, CP, CP_SP = self._setup_platform(car_name, escc_msg=escc_msg)

    # Assert that ESCC features are present
    if hasattr(RD, 'use_escc'):
      self.assertTrue(RD.use_escc, "ESCC car should have use_escc=True")
    if hasattr(RD, 'use_radar_interface_ext'):
      self.assertTrue(RD.use_radar_interface_ext, "ESCC car should use radar interface ext")

    # Run radar interface once
    RD.update([])

    # Test radar fault
    if not CP.radarUnavailable and RD.rcp is not None:
      cans = [(0, [CanData(0, b'', 0) for _ in range(5)])]
      rr = RD.update(cans)
      self.assertTrue(rr is None or len(rr.errors) > 0)

  @parameterized("car_name, flags, expected_trigger, msg_src", CAMERA_SCC_CARS)
  def test_camera_scc_radar_interface(self, car_name, flags, expected_trigger, msg_src):
    """Test radar interface for Camera SCC cars"""
    RD, CP, CP_SP = self._setup_platform(car_name, additional_flags=flags)

    # Assert Camera SCC flag is set appropriately
    if flags & HyundaiFlags.CAMERA_SCC:
      self.assertTrue(CP.flags & HyundaiFlags.CAMERA_SCC, "Car should have CAMERA_SCC flag")
    if flags & HyundaiFlags.CANFD_CAMERA_SCC:
      self.assertTrue(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC, "Car should have CANFD_CAMERA_SCC flag")

    # Check if using radar interface ext
    if hasattr(RD, 'use_radar_interface_ext'):
      self.assertTrue(RD.use_radar_interface_ext, "Camera SCC car should use radar interface ext")

    # Verify trigger message
    if hasattr(RD, 'trigger_msg'):
      self.assertEqual(RD.trigger_msg, expected_trigger, f"Expected trigger_msg {expected_trigger}, got {RD.trigger_msg}")

    # Run radar interface once
    RD.update([])

    # Test radar fault
    if not CP.radarUnavailable and RD.rcp is not None:
      cans = [(0, [CanData(0, b'', 0) for _ in range(5)])]
      rr = RD.update(cans)
      self.assertTrue(rr is None or len(rr.errors) > 0)

  @parameterized("car_name, flags", STANDARD_RADAR_CARS)
  def test_standard_radar_interface(self, car_name, flags):
    """Test radar interface for standard radar cars"""
    RD, CP, CP_SP = self._setup_platform(car_name, additional_flags=flags)

    # Standard cars should not use radar interface ext
    if hasattr(RD, 'use_radar_interface_ext'):
      self.assertFalse(RD.use_radar_interface_ext, "Standard car should not use radar interface ext")

    # Run radar interface once
    RD.update([])

    # For standard radar, test the _update method directly if available
    if not CP.radarUnavailable and RD.rcp is not None and \
          hasattr(RD, '_update') and hasattr(RD, 'trigger_msg'):
      # Setup for _update test if needed
      if hasattr(RD, 'updated_messages'):
        RD.updated_messages = {RD.trigger_msg}
      RD._update(RD.updated_messages)

    # Test radar fault
    if not CP.radarUnavailable and RD.rcp is not None:
      cans = [(0, [CanData(0, b'', 0) for _ in range(5)])]
      rr = RD.update(cans)
      self.assertTrue(rr is None or len(rr.errors) > 0)


# (car, A-CAN bus, real frame, decoded slot-1 values, yRel sign)
RADAR_TRACK_CARS = [
  # LKA steering harness: A-CAN is bus 0. 79f534ddd71804c0/00000207--d9c251d178/1
  (CAR.GENESIS_GV80_2025, 0, 0x3B0, "8f4a804a24b83007e0e0eccd3fe19fff01000005d0020000",
   {'STATE': 3, 'LONG_DIST': 22.4, 'LAT_DIST': -15.3, 'REL_SPEED': -0.51}),
  # LFA steering harness: A-CAN is bus 1. 2022 Tucson Hybrid
  (CAR.HYUNDAI_TUCSON_4TH_GEN, 1, 0x214, "8008b10a461100004af40b8f395900004500000000000000ff0f000000000000",
   {'1_STATE_ALT': 2, '2_STATE_ALT': 0, '1_LONG_DIST': 54.9, '1_LAT_DIST': 9.55, '1_REL_SPEED': -16.49}),
]


def _radar_tracks_fingerprint(car_name, bus, size=None):
  layout = radar_track_layout(car_name)
  fingerprint = gen_empty_fingerprint()
  if bus == 0:
    fingerprint[2][0x50] = 16
  fingerprint[bus].update({addr: size or layout.size for addr in layout.addrs})
  return fingerprint


DBC_NAMES = {car: DBC[car][Bus.radar] for car, *_ in RADAR_TRACK_CARS}


class TestRadarTracks(unittest.TestCase):
  @staticmethod
  def _setup(car_name, fingerprint):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, fingerprint, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, [], False, False, False)
    return CarInterface.RadarInterface(CP, CP_SP), CP, CP_SP

  @parameterized("car_name, bus, addr, dat, expected", RADAR_TRACK_CARS)
  def test_detection(self, car_name, bus, addr, dat, expected):
    RD, CP, CP_SP = self._setup(car_name, _radar_tracks_fingerprint(car_name, bus))
    self.assertFalse(CP.radarUnavailable)
    self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)
    self.assertTrue(RD.use_radar_tracks)
    self.assertEqual(RD.trigger_msg, radar_track_layout(car_name).addrs[-1])

    # other layouts share these addresses at other sizes
    for fingerprint in (_radar_tracks_fingerprint(car_name, bus, size=8), gen_empty_fingerprint()):
      RD, CP, CP_SP = self._setup(car_name, fingerprint)
      self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)
      self.assertFalse(RD.use_radar_tracks)

  def test_camera_scc_without_tracks(self):
    RD, CP, _ = self._setup(CAR.HYUNDAI_TUCSON_4TH_GEN, gen_empty_fingerprint())
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.assertFalse(CP.radarUnavailable)
    self.assertEqual(RD.trigger_msg, 0x1A0)

  def test_no_radar_dbc(self):
    self.assertIsNone(radar_track_layout(CAR.KIA_EV6))
    RD, _, _ = self._setup(CAR.KIA_EV6, _radar_tracks_fingerprint(CAR.HYUNDAI_TUCSON_4TH_GEN, 1))
    self.assertFalse(RD.use_radar_tracks)

  @parameterized("car_name, bus, addr, dat, expected", RADAR_TRACK_CARS)
  def test_real_frame(self, car_name, bus, addr, dat, expected):
    RD, _, _ = self._setup(car_name, _radar_tracks_fingerprint(car_name, bus))
    RD.rcp.update([(0, [(addr, bytes.fromhex(dat), bus)])])
    msg = RD.rcp.vl[f"RADAR_TRACK_{addr:x}"]
    for sig, val in expected.items():
      self.assertAlmostEqual(msg[sig], val, places=2)

  @parameterized("car_name, bus, addr, dat, expected", RADAR_TRACK_CARS)
  def test_tracks(self, car_name, bus, addr, dat, expected):
    RD, _, _ = self._setup(car_name, _radar_tracks_fingerprint(car_name, bus))
    layout = radar_track_layout(car_name)
    packer = CANPacker(DBC_NAMES[car_name])
    slot = layout.slots[-1]
    measured, coasted = layout.valid_states

    def cycle(t, state):
      msgs = []
      for track_addr in layout.addrs:
        values = {f'{slot}{layout.state}': state, f'{slot}LONG_DIST': 30.0, f'{slot}LAT_DIST': -1.5, f'{slot}REL_SPEED': -2.0} \
                 if track_addr == addr else {}
        msgs.append(packer.make_can_msg(f"RADAR_TRACK_{track_addr:x}", bus, values))
      return RD.update([(int(t * 1e9), msgs)])

    track_ids = set()
    for i in range(5):
      rr = cycle(i * 0.05, measured)
      self.assertFalse(rr.errors.canError)
      self.assertEqual(len(rr.points), 1)
      pt = rr.points[0]
      self.assertAlmostEqual(pt.dRel, 30.0, places=2)
      self.assertAlmostEqual(pt.yRel, -1.5 * layout.lat_sign, places=2)
      self.assertAlmostEqual(pt.vRel, -2.0, places=2)
      track_ids.add(pt.trackId)
    self.assertEqual(len(track_ids), 1)

    self.assertEqual(len(cycle(0.25, coasted).points), 1)
    self.assertEqual(len(cycle(0.3, 0).points), 0)
    self.assertNotIn(cycle(0.35, measured).points[0].trackId, track_ids)
