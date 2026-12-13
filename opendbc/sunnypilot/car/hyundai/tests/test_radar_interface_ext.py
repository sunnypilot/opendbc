import unittest

from opendbc.testing import parameterized

from opendbc.can import CANPacker
from opendbc.car import CanData, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.escc import ESCC_MSG
from opendbc.sunnypilot.car.hyundai.interceptors.adas_drv_interceptor import ADAS_INTERCEPTOR_HEARTBEAT_MSG
from opendbc.sunnypilot.car.hyundai.radar_interface_ext import LAYOUT_210, LAYOUT_3A5, RADAR_TRACK_LAYOUTS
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


# (car, layout, A-CAN bus, real frame, decoded slot-1 values, yRel per LAT_DIST)
RADAR_TRACK_CARS = [
  # LKA steering harness: A-CAN is bus 0. 79f534ddd71804c0/00000207--d9c251d178/1
  (CAR.GENESIS_GV80_2025, LAYOUT_3A5, 0, 0x3B0, "8f4a804a24b83007e0e0eccd3fe19fff01000005d0020000",
   {'STATE': 3, 'LONG_DIST': 22.4, 'LAT_DIST': -15.3, 'REL_SPEED': -0.51}, 1.0),
  # LFA steering harness: A-CAN is bus 1. 2022 Tucson Hybrid
  (CAR.HYUNDAI_TUCSON_4TH_GEN, LAYOUT_210, 1, 0x214, "8008b10a461100004af40b8f395900004500000000000000ff0f000000000000",
   {'1_STATE_ALT': 2, '2_STATE_ALT': 0, '1_LONG_DIST': 54.9, '1_LAT_DIST': 9.55, '1_REL_SPEED': -16.49}, -1.0),
  # 2022 Ioniq 5. 671dc883648885b0/00000143--d68cead6e8/5
  (CAR.HYUNDAI_IONIQ_5, LAYOUT_210, 0, 0x214, "70ec51020d0530eb90f1f2de3a00400100000001030110edc421f2fa3a000000",
   {'1_STATE_ALT': 2, '2_STATE_ALT': 1, '1_LONG_DIST': 20.0, '1_LAT_DIST': -10.45, '1_REL_SPEED': -13.14}, 1.0),
  # 2025 Ioniq 5 N. acd9494bc2ae2ef5/00000006--e61eb069b2/5
  (CAR.HYUNDAI_IONIQ_5, LAYOUT_3A5, 0, 0x3B0, "7281f04a23213079bfc005bd3d00800000000000d0020000",
   {'STATE': 3, 'LONG_DIST': 19.1, 'LAT_DIST': 4.6, 'REL_SPEED': -5.79}, 1.0),
  # camera SCC, A-CAN is bus 1. d59ca223dca8da93/000002b8--6511fc24be/22
  (CAR.HYUNDAI_SONATA_2024, LAYOUT_3A5, 1, 0x3B0, "772b545225ff308900c2f9b23ef81f0000000000d0020000",
   {'STATE': 3, 'LONG_DIST': 51.25, 'LAT_DIST': -5.0, 'REL_SPEED': -3.34}, 1.0),
]


def _radar_tracks_fingerprint(layouts, bus, size=None):
  fingerprint = gen_empty_fingerprint()
  if bus == 0:
    fingerprint[2][0x50] = 16
  for layout in layouts:
    fingerprint[bus].update({addr: size or layout.size for addr in layout.addrs})
  return fingerprint


class TestRadarTracks(unittest.TestCase):
  @staticmethod
  def _setup(car_name, fingerprint, alpha_long=False):
    car_fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.adas)]
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_params(car_name, fingerprint, car_fw, alpha_long, False, False)
    CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, car_fw, alpha_long, False, False)
    return CarInterface.RadarInterface(CP, CP_SP), CP, CP_SP

  @parameterized("car_name, layout, bus, addr, dat, expected, lat_sign", RADAR_TRACK_CARS)
  def test_detection(self, car_name, layout, bus, addr, dat, expected, lat_sign):
    RD, CP, CP_SP = self._setup(car_name, _radar_tracks_fingerprint([layout], bus))
    self.assertFalse(CP.radarUnavailable)
    self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)
    self.assertEqual(bool(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS_3A5), layout.dbc == LAYOUT_3A5.dbc)
    self.assertEqual(RD.layout.dbc, layout.dbc)
    self.assertEqual(RD.layout.lat_sign, lat_sign)
    self.assertEqual(RD.trigger_msg, layout.addrs[-1])

    # other layouts share these addresses at other sizes
    for fingerprint in (_radar_tracks_fingerprint([layout], bus, size=8), gen_empty_fingerprint()):
      RD, CP, CP_SP = self._setup(car_name, fingerprint)
      self.assertFalse(CP_SP.flags & (HyundaiFlagsSP.RADAR_TRACKS | HyundaiFlagsSP.RADAR_TRACKS_3A5))
      self.assertFalse(RD.use_radar_tracks)

  def test_platforms(self):
    for car_name in CAR:
      if car_name in RADAR_TRACK_LAYOUTS:
        continue
      for bus in (0, 1):
        RD, _, CP_SP = self._setup(car_name, _radar_tracks_fingerprint([LAYOUT_210, LAYOUT_3A5], bus))
        self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS, car_name)
        self.assertFalse(RD.use_radar_tracks, car_name)

  def test_ambiguous_layouts(self):
    RD, CP, CP_SP = self._setup(CAR.HYUNDAI_IONIQ_5, _radar_tracks_fingerprint([LAYOUT_210, LAYOUT_3A5], 0))
    self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)
    self.assertTrue(CP.radarUnavailable)

  def test_ecu_disabled_for_long(self):
    fingerprint = _radar_tracks_fingerprint([LAYOUT_210], 0)
    RD, CP, CP_SP = self._setup(CAR.HYUNDAI_IONIQ_5, fingerprint, alpha_long=True)
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)
    self.assertTrue(CP.radarUnavailable)

    fingerprint[0][ADAS_INTERCEPTOR_HEARTBEAT_MSG] = 8
    RD, CP, CP_SP = self._setup(CAR.HYUNDAI_IONIQ_5, fingerprint, alpha_long=True)
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)

    # camera SCC keeps the radar alive
    RD, CP, CP_SP = self._setup(CAR.HYUNDAI_TUCSON_4TH_GEN, _radar_tracks_fingerprint([LAYOUT_210], 1), alpha_long=True)
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS)

  def test_camera_scc_without_tracks(self):
    RD, CP, _ = self._setup(CAR.HYUNDAI_TUCSON_4TH_GEN, gen_empty_fingerprint())
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.assertFalse(CP.radarUnavailable)
    self.assertEqual(RD.trigger_msg, 0x1A0)

  @parameterized("car_name, layout, bus, addr, dat, expected, lat_sign", RADAR_TRACK_CARS)
  def test_real_frame(self, car_name, layout, bus, addr, dat, expected, lat_sign):
    RD, _, _ = self._setup(car_name, _radar_tracks_fingerprint([layout], bus))
    RD.rcp.update([(0, [(addr, bytes.fromhex(dat), bus)])])
    msg = RD.rcp.vl[f"RADAR_TRACK_{addr:x}"]
    for sig, val in expected.items():
      self.assertAlmostEqual(msg[sig], val, places=2)

  @parameterized("car_name, layout, bus, addr, dat, expected, lat_sign", RADAR_TRACK_CARS)
  def test_tracks(self, car_name, layout, bus, addr, dat, expected, lat_sign):
    RD, _, _ = self._setup(car_name, _radar_tracks_fingerprint([layout], bus))
    packer = CANPacker(layout.dbc)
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
      self.assertAlmostEqual(pt.yRel, -1.5 * lat_sign, places=2)
      self.assertAlmostEqual(pt.vRel, -2.0, places=2)
      track_ids.add(pt.trackId)
    self.assertEqual(len(track_ids), 1)

    self.assertEqual(len(cycle(0.25, coasted).points), 1)
    self.assertEqual(len(cycle(0.3, 0).points), 0)
    self.assertNotIn(cycle(0.35, measured).points[0].trackId, track_ids)
