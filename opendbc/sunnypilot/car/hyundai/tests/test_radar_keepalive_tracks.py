"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.sunnypilot.car.hyundai.radar_keepalive import MIN_TRACK_QUALITY, PARAM, RADAR_TRACK_ADDRS, RADAR_TRACKS_DBC, TRACKS_PARAM, \
  TWIN_MAX_OFFSET, is_second_return, is_weak_clutter, radar_lat_sign, radar_tracks_in_fingerprint
from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RADAR_EMPTY_NS, RADAR_SILENT_NS
from opendbc.sunnypilot.car.hyundai.longitudinal.controller import LongitudinalController
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from opendbc.sunnypilot.car.interfaces import setup_interfaces

Ecu = structs.CarParams.Ecu

# a 2022 Kia EV6's front radar (keep-alive on): two consecutive cycles stopped in Drive (a stationary object ~3 m
# ahead on the right, roadside clutter, a car far ahead), and one in Park before the drive (empty)
CYCLE_A = {
  0x210: "2481770a23ff30f9d0d0fd00000000000000000a251d30091acb180000f41f00",
  0x211: "f2e37701040110f1c792fe00000000000000000a25ff3007b77200008001c0ff",
  0x212: "5a96770a23d130f87a610a00000700000000000a0fff30f50133f90000fb1f00",
  0x213: "a4fd770a25ff300922b3f90000ff1f000000000a0fff30f40364fe0040e51f00",
  0x214: "bbdc77000000000000000000000000000000000a0e2430eec151fd0000b71f00",
  0x215: "4eb3770a24ff30033ea0fd00000000000000000a0d3830ece891fd0000f01f00",
  0x216: "e921770a23ff30f92311fa000000000000000000000000000000000000000000",
  0x217: "159677000000000000000000000000000000000a23ff30fa8824fe0040f41f00",
  0x218: "8a6c77000000000000000000000000000000000a23d230fa6ba70c0000fd1f00",
  0x219: "5e62770a0eff30f131a6fe004005000000000000000000000000000000000000",
  0x21a: "4bb3770000000000000000000000000000000000000000000000000000000000",
  0x21b: "7a80770000000000000000000000000000000000000000000000000000000000",
  0x21c: "ed19770000000000000000000000000000000000000000000000000000000000",
  0x21d: "dc2a770000000000000000000000000000000000000000000000000000000000",
  0x21e: "8f7f770000000000000000000000000000000000000000000000000000000000",
  0x21f: "be4c770000000000000000000000000000000000000000000000000000000000",
}

CYCLE_B = {
  0x210: "1f91780a23ff30f9d0d0fd00000000000000000a251e300919fb180000f71f00",
  0x211: "dde378000000000000000000000000000000000a25ff3007b772000080000000",
  0x212: "306e780a23d230f87a610a00000500000000000a23ff30f50123f90000f81f00",
  0x213: "1953780a25ff300922b3f900000000000000000a23ff30f40364fe0040e21f00",
  0x214: "55107801210110e9ca41ff00000000000000000b222541eec141fd0000b71f00",
  0x215: "89ee780a24ff30033ea0fd00000000000000000a213930ede8c1fd0100fc1f00",
  0x216: "9e80780a23ff30f92311fa000001000000000000000000000000000000000000",
  0x217: "d0ce78000000000000000000000000000000000a23ff30fa88e4fd0040e41f00",
  0x218: "f82c78000000000000000000000000000000000a23d330fa6b570c0000f21f00",
  0x219: "64a2780a22ff30f13186fe004003000000000000000000000000000000000000",
  0x21a: "cac7780000000000000000000000000000000000000000000000000000000000",
  0x21b: "fbf4780000000000000000000000000000000000000000000000000000000000",
  0x21c: "6c6d780000000000000000000000000000000000000000000000000000000000",
  0x21d: "5d5e780000000000000000000000000000000000000000000000000000000000",
  0x21e: "0e0b780000000000000000000000000000000000000000000000000000000000",
  0x21f: "3f38780000000000000000000000000000000000000000000000000000000000",
}

CYCLE_PARK = {
  0x210: "8f73640000000000000000000000000000000000000000000000000000000000",
  0x211: "be40640000000000000000000000000000000000000000000000000000000000",
  0x212: "ed15640000000000000000000000000000000000000000000000000000000000",
  0x213: "dc26640000000000000000000000000000000000000000000000000000000000",
  0x214: "4bbf640000000000000000000000000000000000000000000000000000000000",
  0x215: "7a8c640000000000000000000000000000000000000000000000000000000000",
  0x216: "29d9640000000000000000000000000000000000000000000000000000000000",
  0x217: "18ea640000000000000000000000000000000000000000000000000000000000",
  0x218: "26fa640000000000000000000000000000000000000000000000000000000000",
  0x219: "17c9640000000000000000000000000000000000000000000000000000000000",
  0x21a: "449c640000000000000000000000000000000000000000000000000000000000",
  0x21b: "75af640000000000000000000000000000000000000000000000000000000000",
  0x21c: "e236640000000000000000000000000000000000000000000000000000000000",
  0x21d: "d305640000000000000000000000000000000000000000000000000000000000",
  0x21e: "8050640000000000000000000000000000000000000000000000000000000000",
  0x21f: "b163640000000000000000000000000000000000000000000000000000000000",
}


def sx(v: int, bits: int) -> int:
  return v - (1 << bits) if v >= 1 << (bits - 1) else v


def manual_tracks(cycle: dict[int, str]) -> dict[int, tuple[float, float, float]]:
  """Independent of the DBC: the bit layout checked on EV6 drives against the ADAS ECU's lead (slot key ->
  (dRel, yRel, vRel) for STATE_ALT 2 or 3)."""
  out = {}
  for addr, h in cycle.items():
    x = int.from_bytes(bytes.fromhex(h), "little")
    for slot, base in enumerate((0, 128)):
      if (x >> (24 + base)) & 3 in (2, 3):
        out[(addr - 0x210) * 2 + slot] = (((x >> (64 + base)) & 0xfff) * 0.05, sx((x >> (76 + base)) & 0xfff, 12) * 0.05,
                                          sx((x >> (88 + base)) & 0x3fff, 14) * 0.01)
  return out


def hda2_fingerprint(tracks=True, length=32, missing=None):
  fingerprint = gen_empty_fingerprint()
  fingerprint[CanBus(None, fingerprint).CAM] = {0x50: 16}  # the camera's LKAS: LKA steering (HDA II)
  if tracks:
    fingerprint[0].update({addr: length for addr in RADAR_TRACK_ADDRS if addr != missing})
  return fingerprint


# front radar firmware: the EV6's (positive left; as carParams logs it, also with a reply to the manufacturing date request,
# a made-up date here) and a Tucson's (positive right)
EV6_RADAR_FW = (b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         ", b"\xf1\x8b\x20\x20\x01\x01")
NX4_RADAR_FW = (b"\xf1\x00NX4__               1.00 1.00 99110-N9100         ",)


def radar_fw(*versions):
  return [structs.CarParams.CarFw(ecu=Ecu.fwdRadar, fwVersion=v, address=0x7d0, subAddress=0) for v in versions]


def hda2_car(params=None, alpha_long=True, car=CAR.KIA_EV6, radar=EV6_RADAR_FW, **fingerprint_kwargs):
  fingerprint = hda2_fingerprint(**fingerprint_kwargs)
  car_fw = [structs.CarParams.CarFw(ecu=Ecu.adas, fwVersion=b"", address=0x730, subAddress=0), *radar_fw(*radar)]
  CP = CarInterface.get_params(car, fingerprint, car_fw, alpha_long, False, False)
  CP.carFw = car_fw  # as get_car sets it, before the sunnypilot setup
  CP_SP = CarInterface.get_params_sp(CP, car, fingerprint, car_fw, alpha_long, False, False)
  setup_interfaces(CarInterface, CP, CP_SP, [params or {}])
  return CP, CP_SP


class TestRadarTracksSetup(unittest.TestCase):
  def test_detected_from_fingerprint(self):
    self.assertTrue(radar_tracks_in_fingerprint(hda2_fingerprint(), 0))
    for kwargs in ({"tracks": False}, {"length": 24}, {"missing": 0x21f}):
      with self.subTest(**kwargs):
        self.assertFalse(radar_tracks_in_fingerprint(hda2_fingerprint(**kwargs), 0))
        _, CP_SP = hda2_car(**kwargs)
        self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS_210)
    _, CP_SP = hda2_car()
    self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS_210)

  def test_tracks_param(self):
    # card passes the params as typed values (bools); the tests elsewhere use strings: both
    for on in (True, "1"):
      with self.subTest(on=on):
        CP, CP_SP = hda2_car({TRACKS_PARAM: on})
        self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS)
        self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE)  # the tracks need the keep-alive
        self.assertFalse(CP.radarUnavailable)
        self.assertIs(type(CP_SP.flags), int)

  def test_tracks_param_off_or_unavailable(self):
    cases = (
      ("keep-alive only", {PARAM: True}, {}, True),
      ("both off", {PARAM: False, TRACKS_PARAM: False}, {}, False),
      ("no track list", {TRACKS_PARAM: True}, {"tracks": False}, False),
      ("stock longitudinal", {TRACKS_PARAM: True}, {"alpha_long": False}, False),
    )
    for name, params, kwargs, keepalive in cases:
      with self.subTest(name):
        CP, CP_SP = hda2_car(params, **kwargs)
        self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS)
        self.assertEqual(bool(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE), keepalive)
        self.assertTrue(CP.radarUnavailable)


class TestRadarLatSign(unittest.TestCase):
  def test_known_radars(self):
    self.assertEqual(radar_lat_sign(radar_fw(*EV6_RADAR_FW)), 1.)
    self.assertEqual(radar_lat_sign(radar_fw(*NX4_RADAR_FW)), -1.)
    # the rule reads any "..._ RDR" / "...__" radar; only the EV6's is checked: RADAR_TRACK_CARS is the gate for the rest
    self.assertEqual(radar_lat_sign(radar_fw(b"\xf1\x00NE1_ RDR -----      1.00 1.00 99110-GI000         ")), 1.)

  def test_unknown_or_disagreeing(self):
    cases = (
      ("no radar", []),
      ("no version", radar_fw(b"\xf1\x8b\x20\x20\x01\x01")),
      ("unknown radar", radar_fw(b"\xf1\x00ABC RADAR 1.00 99110-XX000")),
      ("empty version", radar_fw(b"\xf1\x00")),
      ("two radars", radar_fw(*EV6_RADAR_FW, *NX4_RADAR_FW)),
      ("known and unknown", radar_fw(*EV6_RADAR_FW, b"\xf1\x00ABC RADAR 1.00 99110-XX000")),
      ("another ECU", [structs.CarParams.CarFw(ecu=Ecu.fwdCamera, fwVersion=EV6_RADAR_FW[0], address=0x7c4, subAddress=0)]),
    )
    for name, fw in cases:
      with self.subTest(name):
        self.assertIsNone(radar_lat_sign(fw))

  def test_tracks_need_a_known_radar_on_a_checked_car(self):
    # the keep-alive stays as its own param asks; the tracks need RADAR_TRACK_CARS and a known radar
    cases = (
      ("no radar firmware", {"radar": ()}),
      ("unknown radar", {"radar": (b"\xf1\x00ABC RADAR 1.00 99110-XX000",)}),
      ("radars disagree", {"radar": EV6_RADAR_FW + NX4_RADAR_FW}),
      ("car not checked", {"car": CAR.HYUNDAI_IONIQ_5}),
    )
    for name, kwargs in cases:
      with self.subTest(name):
        CP, CP_SP = hda2_car({PARAM: True, TRACKS_PARAM: True}, **kwargs)
        self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_TRACKS_210)  # the track list is there
        self.assertTrue(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE)
        self.assertFalse(CP_SP.flags & HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS)
        self.assertTrue(CP.radarUnavailable)
        self.assertFalse(CarInterface.RadarInterface(CP, CP_SP).use_keepalive_tracks)

  def test_refused_tracks_are_logged(self):
    with patch("opendbc.sunnypilot.car.interfaces.carlog") as log:
      hda2_car({TRACKS_PARAM: True}, radar=())
      log.warning.assert_called_once()
      log.reset_mock()
      hda2_car({TRACKS_PARAM: True})
      hda2_car({PARAM: True}, radar=())  # the keep-alive alone reads no tracks: nothing to say
      log.warning.assert_not_called()


class TestRadarTracks(unittest.TestCase):
  def setUp(self):
    CP, CP_SP = hda2_car({TRACKS_PARAM: True})
    self.RI = CarInterface.RadarInterface(CP, CP_SP)
    self.t = 0
    self.counters = dict.fromkeys(RADAR_TRACK_ADDRS, 0)

  def feed(self, cycle, corrupt=None):
    # as the EV6's radar sends a cycle: its messages in a burst (each within ~12 ms of its last), cycles 50 ms apart
    ret = None
    self.t += 42_500_000
    for addr in sorted(cycle):
      dat = bytearray.fromhex(cycle[addr])
      if addr == corrupt:
        dat[10] ^= 0xff  # the checksum no longer matches
      self.t += 500_000
      out = self.RI.update([(self.t, [CanData(addr, bytes(dat), 0)])])
      ret = out if out is not None else ret
    return ret

  def points(self, ret):
    return {pt.trackId: (pt.dRel, pt.yRel, pt.vRel) for pt in ret.points}

  def tracks(self):
    # every track read, published or not (a track trailing a nearer one isn't published)
    return {pt.trackId: (pt.dRel, pt.yRel, pt.vRel) for pt in self.RI.pts.values()}

  def feed_tracks(self, tracks, skip=()):
    # (dRel, yRel, vRel, RCS[, STATE_ALT[, TRACK_QUALITY[, MOTION_STATE]]]) packed with the DBC; skip not sent
    packer = CANPacker(RADAR_TRACKS_DBC)
    frames = {}
    for addr in RADAR_TRACK_ADDRS:
      i = (addr - RADAR_TRACK_ADDRS[0]) * 2
      vals = {}
      for slot, tr in (("1_", tracks[i] if i < len(tracks) else None), ("2_", tracks[i + 1] if i + 1 < len(tracks) else None)):
        if tr is not None:
          vals |= {f"{slot}STATE_ALT": tr[4] if len(tr) > 4 else 2, f"{slot}LONG_DIST": tr[0], f"{slot}LAT_DIST": tr[1],
                   f"{slot}REL_SPEED": tr[2], f"{slot}RCS": tr[3],
                   f"{slot}TRACK_QUALITY": tr[5] if len(tr) > 5 else 97,
                   f"{slot}MOTION_STATE": tr[6] if len(tr) > 6 else 1}
      if addr not in skip:
        self.counters[addr] = (self.counters[addr] + 1) % 256
        frames[addr] = bytes(packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 0, vals | {"COUNTER": self.counters[addr]})[1]).hex()
    return self.feed(frames)

  def published(self, ret):
    return sorted(round(pt.dRel, 1) for pt in ret.points)

  def test_frames_valid(self):
    for cycle in (CYCLE_A, CYCLE_B, CYCLE_PARK):
      for addr, h in cycle.items():
        dat = bytes.fromhex(h)
        self.assertEqual(len(dat), 32)
        self.assertEqual(hkg_can_fd_checksum(addr, None, bytearray(dat)), dat[0] | dat[1] << 8)

  def test_points_match_layout(self):
    self.assertEqual(self.RI.trigger_msg, 0x21f)
    ret = self.feed(CYCLE_A)
    self.assertIsNotNone(ret)
    self.assertFalse(ret.errors.canError)
    expected = manual_tracks(CYCLE_A)
    self.assertGreaterEqual(len(expected), 5)
    got = sorted(self.tracks().values())
    self.assertEqual(len(got), len(expected))
    for g, e in zip(got, sorted(expected.values()), strict=True):
      for gv, ev in zip(g, e, strict=True):
        self.assertAlmostEqual(gv, ev, places=4)
    # the stationary object: a few metres ahead, on the right (yRel negative), standing still while the car stands
    self.assertTrue(any(2 < d < 5 and -3 < y < -1 and abs(v) < 0.3 for d, y, v in got))
    # what's published: the tracks read, less weak clutter and second returns
    self.assertTrue(set(self.points(ret).items()) <= set(self.tracks().items()))
    self.assertEqual(len(ret.points),
                     sum(not is_weak_clutter(self.RI.track_info[k]) and not is_second_return(k, self.RI.pts, self.RI.track_info)
                         for k in self.RI.pts))
    # CYCLE_A holds both solid reflectors (the stationary object TQ=36, the car TQ=37) and weak clutter (TQ=13..15, RCS=-20..-11)
    self.assertLess(len(ret.points), len(expected))
    self.assertTrue(any(2 < pt.dRel < 5 and -3 < pt.yRel < -1 for pt in ret.points))

  def test_weak_clutter_not_published_but_keeps_track_id(self):
    # a fence that became a phantom stopped lead (TQ 13, RCS -22): hidden while weak, keeps its trackId if it later strengthens
    ret = self.feed_tracks([(11.5, -2.5, -0.8, -22, 2, 13), (30.0, 0.2, -1.0, 8, 2, 97)])
    self.assertEqual(self.published(ret), [30.0])
    self.assertEqual(len(self.RI.pts), 2)
    clutter_id = next(pt.trackId for pt in self.RI.pts.values() if abs(pt.dRel - 11.5) < 0.1)
    # Strengthens above MIN_TRACK_QUALITY -> published with the same trackId
    ret = self.feed_tracks([(11.0, -2.5, -0.8, -5, 2, MIN_TRACK_QUALITY), (29.9, 0.2, -1.0, 8, 2, 97)])
    self.assertEqual(self.published(ret), [11.0, 29.9])
    self.assertIn(clutter_id, self.points(ret))

  def test_weak_clutter_gate_boundaries(self):
    # Only tracks below BOTH MIN_TRACK_QUALITY and MIN_CLUTTER_RCS are hidden (a far stopped queue, TQ 36-40 / RCS +6..+27, stays)
    ret = self.feed_tracks([
      (10.0, 0.0, -1.0, -1, 2, MIN_TRACK_QUALITY - 1),  # hidden: below both
      (20.0, 0.0, -1.0, -5, 2, MIN_TRACK_QUALITY),      # kept: TQ meets floor
      (30.0, 0.0, -1.0, 0, 2, 15),                      # kept: RCS meets floor
      (40.0, 0.0, -1.0, 8, 2, 97),                      # kept: both pass
    ])
    self.assertEqual(self.published(ret), [20.0, 30.0, 40.0])

  def test_weak_clutter_does_not_hide_car_behind_it(self):
    # Weak clutter 4 m ahead of another weak track cannot suppress it via is_second_return
    ret = self.feed_tracks([
      (15.0, 0.2, -5.0, -5, 2, 15, 1),   # weak stationary clutter (TQ=15, RCS=-5, MS=1): hidden
      (19.0, 0.2, -5.0, -12, 2, 36, 1),  # solid target behind it (TQ=36): must stay published
    ])
    self.assertEqual(self.published(ret), [19.0])

  def test_weak_moving_target_is_not_hidden(self):
    # Low-RCS, low-TQ moving targets (motorcycles, cyclists, pedestrians: MOTION_STATE=2) stay published;
    # identical stationary weak clutter (MOTION_STATE=1) is hidden
    ret = self.feed_tracks([
      (18.0, 0.3, -4.0, -8, 2, 20, 2),   # moving weak VRU: kept
      (25.0, 0.3, -4.0, -8, 2, 20, 1),   # stationary weak clutter: hidden
    ])
    self.assertEqual(self.published(ret), [18.0])

  def test_only_moving_is_exempt(self):
    # the exemption is MOTION_STATE 2 alone: a weak target not classified moving (0 unknown, e.g. a new track; 3 stopped,
    # sent by other radars with this layout) is hidden like stationary clutter, whatever it is
    ret = self.feed_tracks([
      (18.0, 0.3, -4.0, -8, 2, 20, 0),   # unknown: hidden
      (25.0, 0.3, -4.0, -8, 2, 20, 3),   # stopped: hidden
      (32.0, 0.3, -4.0, -8, 2, 20, 2),   # moving: kept
    ])
    self.assertEqual(self.published(ret), [32.0])

  def test_lateral_sign_from_the_radar(self):
    # a radar sending LAT_DIST positive right is turned around to radard's positive left. An EV6 fingerprint with an
    # NX4__ radar passes the setup's gate too (radar_tracks_supported takes any known sign on a checked car); the flags are
    # set here so the test covers the reader alone
    self.feed_tracks([(30., 1.5, -2., 10.)])
    self.assertEqual(list(self.tracks().values()), [(30., 1.5, -2.)])
    CP, CP_SP = hda2_car({TRACKS_PARAM: True}, radar=NX4_RADAR_FW)
    CP_SP.flags |= HyundaiFlagsSP.RADAR_KEEPALIVE.value | HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS.value
    CP.radarUnavailable = False
    self.RI = CarInterface.RadarInterface(CP, CP_SP)
    self.assertTrue(self.RI.use_keepalive_tracks)
    self.feed_tracks([(30., 1.5, -2., 10.)])
    self.assertEqual(list(self.tracks().values()), [(30., -1.5, -2.)])

  def test_reader_refuses_an_unknown_radar(self):
    # the reader's own check, should the flag ever come without a known radar: no tracks read, empty radar data
    CP, CP_SP = hda2_car({TRACKS_PARAM: True}, radar=(b"\xf1\x00ABC RADAR 1.00 99110-XX000",))
    CP_SP.flags |= HyundaiFlagsSP.RADAR_KEEPALIVE.value | HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS.value
    CP.radarUnavailable = False
    self.RI = CarInterface.RadarInterface(CP, CP_SP)
    self.assertFalse(self.RI.use_keepalive_tracks)
    self.assertIsNone(self.RI.rcp)
    ret = self.feed(CYCLE_A)
    self.assertTrue(ret is None or len(ret.points) == 0)

  def test_track_ids(self):
    self.feed(CYCLE_A)
    first = self.tracks()
    self.feed(CYCLE_B)
    second = self.tracks()
    kept = manual_tracks(CYCLE_A).keys() & manual_tracks(CYCLE_B).keys()
    self.assertGreater(len(kept), 0)
    self.assertEqual(len(set(first) & set(second)), len(kept))  # a slot keeps its trackId
    self.assertEqual(self.points(self.feed(CYCLE_PARK)), {})  # in Park the list is empty
    self.feed(CYCLE_A)
    again = self.tracks()
    self.assertEqual(len(again), len(first))
    self.assertGreater(min(again), max(first) if first else -1)  # tracks that come back are new tracks

  def test_measured_flag(self):
    # a coasted track (the radar predicting an object it lost) is published, flagged not measured (deprecated.measured)
    for states, want in (((2, 3), {30: True, 60: False}), ((3, 2), {30: False, 60: True})):
      ret = self.feed_tracks([(30.0, 0.2, -1.0, 8, states[0]), (60.0, -0.5, 0.0, 6, states[1])])
      self.assertEqual({round(pt.dRel): pt.deprecated.measured for pt in ret.points}, want)

  def test_bad_checksum_ignored(self):
    self.feed(CYCLE_PARK)
    self.feed(CYCLE_A, corrupt=0x210)
    keys = manual_tracks(CYCLE_A)
    from_210 = {k for k in keys if k < 2}
    self.assertGreater(len(from_210), 0)
    self.assertEqual(set(self.RI.pts), set(keys) - from_210)  # 0x210 still empty, from the Park cycle

  def test_second_return_not_published(self):
    # a car 20 m ahead and its weak second return ~4 m behind it (RCS 8 and -14, the p50s): only the car. The twin keeps
    # its trackId
    ret = self.feed_tracks([(20.0, 0.3, -1.5, 8), (24.2, 0.6, -1.4, -14)])
    self.assertEqual(len(ret.points), 1)
    for got, want in zip((ret.points[0].dRel, ret.points[0].yRel, ret.points[0].vRel), (20.0, 0.3, -1.5), strict=True):
      self.assertAlmostEqual(got, want, places=4)
    self.assertEqual(len(self.RI.pts), 2)
    ids = set(self.tracks())
    ret = self.feed_tracks([(19.9, 0.3, -1.5, 8)])  # the car alone
    self.assertEqual(len(ret.points), 1)
    self.assertTrue(set(self.points(ret)) <= ids)

  def test_distinct_objects_published(self):
    cases = (
      # (name, near track, far track)
      ("stopped car behind a weak road marking", (15.0, 0.3, -8.0, -12), (19.5, 0.1, -8.0, 10)),
      ("two cars alike", (10.0, 0.0, -2.0, 9), (14.5, 0.2, -2.0, 7)),
      ("a coasted track ahead", (20.0, 0.3, -1.5, 10, 3), (24.0, 0.3, -1.5, -14)),
      ("other speed", (20.0, 0.3, -1.5, 8), (24.0, 0.3, 0.5, -14)),
      ("other lane", (20.0, 0.3, -1.5, 8), (24.0, 3.5, -1.5, -14)),
      ("farther than a car length", (20.0, 0.3, -1.5, 8), (20.0 + TWIN_MAX_OFFSET + 1.0, 0.3, -1.5, -14)),
    )
    for name, near, far in cases:
      with self.subTest(name):
        self.setUp()
        ret = self.feed_tracks([near, far])
        self.assertEqual(self.published(ret), [round(near[0], 1), round(far[0], 1)])

  def test_invalid_tracks_camera_only(self):
    # a message missing past its timeout: no tracks and no CAN error (radard goes on with the camera alone), then back
    car = [(20.0, 0.3, -1.5, 8)]
    self.assertEqual(self.published(self.feed_tracks(car)), [20.0])
    ret = None
    for _ in range(40):  # ~0.8 s without 0x215 (its timeout is 0.5 s at 20 Hz)
      out = self.feed_tracks(car, skip=(0x215,))
      ret = out if out is not None else ret
    self.assertFalse(self.RI.rcp.can_valid)
    self.assertEqual(len(ret.points), 0)
    self.assertFalse(any(ret.errors.to_dict().values()))
    for _ in range(3):
      ret = self.feed_tracks(car)
    self.assertTrue(self.RI.rcp.can_valid)
    self.assertEqual(self.published(ret), [20.0])

  def test_late_cycle_keeps_tracks(self):
    # one radar cycle lost (~100 ms without one): nothing sent meanwhile, and the tracks keep their trackIds
    ret = self.feed_tracks([(20.0, 0.3, -1.5, 8)])
    ids = set(self.points(ret))
    for _ in range(11):
      self.t += 10_000_000
      self.assertIsNone(self.RI.update([(self.t, [CanData(0x100, bytes(8), 1)])]))
    self.assertEqual(set(self.points(self.feed_tracks([(19.8, 0.3, -1.5, 8)]))), ids)

  def test_no_warning_before_a_valid_cycle(self):
    # card's first CAN can hold only the end of a radar cycle: not a radar fault
    def ours(warning):  # the parser logs its own "not valid" through the same logger
      return [c for c in warning.call_args_list if "radar keep-alive" in str(c)]
    with patch("opendbc.sunnypilot.car.hyundai.radar_interface_ext.carlog.warning") as warning:
      self.feed({a: CYCLE_A[a] for a in (0x21c, 0x21d, 0x21e, 0x21f)})
      self.assertFalse(self.RI.rcp.can_valid)
      self.assertEqual(ours(warning), [])
      car = [(20.0, 0.3, -1.5, 8)]
      self.feed_tracks(car)  # a valid cycle, then 0x215 missing past its timeout: that is worth one warning
      self.assertTrue(self.RI.rcp.can_valid)
      for _ in range(20):  # past its timeout, and past the parser's few invalid reads before can_valid turns False
        self.feed_tracks(car, skip=(0x215,))
      self.assertEqual(len(ours(warning)), 1)

  def test_resume_after_silence_no_old_tracks(self):
    # a car in 0x210, the radar silent 5 s, then back mid-cycle with an empty list (0x21c-0x21f first): the old car isn't
    # published again (code review); the first full cycle is the radar's now
    self.feed_tracks([(20.0, 0.3, -1.5, 8)])
    for _ in range(500):
      self.t += 10_000_000
      self.RI.update([(self.t, [CanData(0x100, bytes(8), 1)])])
    ret = self.feed_tracks([], skip=range(0x210, 0x21c))
    self.assertIsNotNone(ret)
    self.assertEqual(len(ret.points), 0)
    self.assertEqual(self.published(self.feed_tracks([(30.0, 0.3, -1.5, 8)])), [30.0])

  def test_dropped_message_not_published(self):
    # 0x210, holding the car, stops while the others go on: the car goes with the next cycle, not the parser's timeout
    # ~0.6 s later (code review)
    self.assertEqual(self.published(self.feed_tracks([(20.0, 0.3, -1.5, 8), None, (40.0, 0.0, -1.5, 8)])), [20.0, 40.0])
    car_id = next(pt.trackId for pt in self.RI.pts.values() if abs(pt.dRel - 20.0) < 0.01)
    # missed once: the car once more as it was (radard keeps its track), not frozen for the parser's ~0.6 s timeout
    ret = self.feed_tracks([(19.9, 0.3, -1.5, 8), None, (39.9, 0.0, -1.5, 8)], skip=(0x210,))
    self.assertEqual(self.published(ret), [20.0, 39.9])
    self.assertTrue(self.RI.rcp.can_valid)
    # back a cycle later: the same track; a corrupt message would be the same (read only with a good checksum)
    ret = self.feed_tracks([(19.8, 0.3, -1.5, 8), None, (39.8, 0.0, -1.5, 8)])
    self.assertEqual(self.published(ret), [19.8, 39.8])
    self.assertIn(car_id, self.points(ret))
    # missed twice and more: gone from the second, and a new track when it comes again
    pub = [self.published(self.feed_tracks([None, None, (39.7, 0.0, -1.5, 8)], skip=(0x210,))) for _ in range(3)]
    self.assertEqual(pub, [[19.8, 39.7], [39.7], [39.7]])
    self.assertNotIn(0, self.RI.pts)
    ret = self.feed_tracks([(19.5, 0.3, -1.5, 8), None, (39.6, 0.0, -1.5, 8)])
    self.assertNotIn(car_id, self.points(ret))

  def test_dropped_message_reads_its_last_frame(self):
    # the radar drops the car in a cycle whose 0x21F is lost, then the car's message is missed: its last frame (car gone)
    # counts, not the car as last published (code review)
    self.assertEqual(self.published(self.feed_tracks([(20.0, 0.3, -1.5, 8), None, (40.0, 0.0, -1.5, 8)])), [20.0, 40.0])
    self.assertIsNone(self.feed_tracks([None, None, (39.9, 0.0, -1.5, 8)], skip=(0x21f,)))
    self.assertEqual(self.published(self.feed_tracks([None, None, (39.8, 0.0, -1.5, 8)], skip=(0x210,))), [39.8])

  def test_dropped_message_keeps_hiding_its_twin(self):
    # the car in 0x210, its weak second return in 0x211; 0x210 lost for a cycle: the twin stays hidden (radard would match
    # the camera's lead to it, ~4 m too far), and the car comes back as the same track (code review)
    ret = self.feed_tracks([(20.0, 0.3, -1.5, 8), None, (24.2, 0.6, -1.4, -14)])
    self.assertEqual(self.published(ret), [20.0])
    ids = set(self.points(ret))
    self.assertEqual(self.published(self.feed_tracks([(19.9, 0.3, -1.5, 8), None, (24.1, 0.6, -1.4, -14)], skip=(0x210,))), [20.0])
    ret = self.feed_tracks([(19.8, 0.3, -1.5, 8), None, (24.0, 0.6, -1.4, -14)])
    self.assertEqual(self.published(ret), [19.8])
    self.assertEqual(set(self.points(ret)), ids)

  def test_can_valid_read_once_a_cycle(self):
    # the parser counts each read of an invalid can_valid: one read per radar cycle, so its 5-cycle grace holds
    car = [(20.0, 0.3, -1.5, 8)]
    self.feed_tracks(car)
    cnts = []
    for _ in range(20):
      self.feed_tracks(car, skip=(0x215,))
      cnts.append(self.RI.rcp.can_invalid_cnt)
    steps = [b - a for a, b in zip(cnts, cnts[1:], strict=False) if b > a]
    self.assertTrue(steps)
    self.assertEqual(set(steps), {1})

  def test_silent_radar_warns_once(self):
    def ours(warning):
      return [c for c in warning.call_args_list if "radar keep-alive" in str(c)]
    with patch("opendbc.sunnypilot.car.hyundai.radar_interface_ext.carlog.warning") as warning:
      self.feed_tracks([(20.0, 0.3, -1.5, 8)])
      for _ in range(60):
        self.t += 10_000_000
        self.RI.update([(self.t, [CanData(0x100, bytes(8), 1)])])
      self.assertEqual(len(ours(warning)), 1)
      self.assertIn("silent", str(ours(warning)[0]))

  def test_silent_radar_camera_only(self):
    # no radar frames, other CAN going on: radard still gets empty radar data at 20 Hz (with none, radarState goes invalid)
    self.feed_tracks([(20.0, 0.3, -1.5, 8)])
    last_radar, sent = self.t, []
    for _ in range(60):  # card at 100 Hz, 0.6 s
      self.t += 10_000_000
      out = self.RI.update([(self.t, [CanData(0x100, bytes(8), 1)])])
      if out is not None:
        sent.append(self.t - last_radar)
        self.assertEqual(len(out.points), 0)
        self.assertFalse(any(out.errors.to_dict().values()))
    self.assertGreater(sent[0], RADAR_SILENT_NS)
    self.assertLessEqual(sent[0], RADAR_SILENT_NS + 10_000_000)
    self.assertTrue(all(b - a == RADAR_EMPTY_NS for a, b in zip(sent, sent[1:], strict=False)))
    self.assertEqual(self.RI.pts, {})
    # the radar back: its tracks again
    self.assertEqual(self.published(self.feed_tracks([(20.0, 0.3, -1.5, 8)])), [20.0])

  def test_dbc_layout(self):
    # the generated DBC is the one the parser reads, and it round-trips the slot signals
    packer = CANPacker(RADAR_TRACKS_DBC)
    vals = {"1_STATE_ALT": 2, "1_LONG_DIST": 31.5, "1_LAT_DIST": -2.35, "1_REL_SPEED": -4.21,
            "2_STATE_ALT": 3, "2_LONG_DIST": 120.0, "2_LAT_DIST": 1.2, "2_REL_SPEED": 0.5}
    _, dat, _ = packer.make_can_msg("RADAR_TRACK_215", 0, vals)
    got = manual_tracks({0x215: bytes(dat).hex()})
    self.assertEqual(sorted(got), [10, 11])
    for (d, y, v), (ed, ey, ev) in zip((got[10], got[11]), ((31.5, -2.35, -4.21), (120.0, 1.2, 0.5)), strict=True):
      self.assertAlmostEqual(d, ed, places=4)
      self.assertAlmostEqual(y, ey, places=4)
      self.assertAlmostEqual(v, ev, places=4)

  def test_tracks_parser_whatever_the_dbc(self):
    # with the tracks on, the radar interface reads 0x210-0x21F even if the platform's DBC named a radar bus (review note)
    CP, CP_SP = hda2_car({TRACKS_PARAM: True})
    with patch.dict(DBC[CP.carFingerprint], {Bus.radar: "hyundai_kia_mando_front_radar_generated"}):
      RI = CarInterface.RadarInterface(CP, CP_SP)
    self.assertEqual(RI.trigger_msg, 0x21f)
    self.assertIn(0x21f, RI.rcp.message_states)

  def test_not_read_without_the_param(self):
    CP, CP_SP = hda2_car({PARAM: True})
    RI = CarInterface.RadarInterface(CP, CP_SP)
    self.assertTrue(CP.radarUnavailable)
    self.assertIsNone(RI.rcp)  # no radar to read: the base interface's empty radar data
    outs = [RI.update([(i * 10_000_000, [CanData(addr, bytes.fromhex(h), 0) for addr, h in CYCLE_A.items()])]) for i in range(5)]
    self.assertEqual([len(o.points) for o in outs if o is not None], [0])


class TestTuningUnchanged(unittest.TestCase):
  def test_tracks_keep_the_no_radar_tuning(self):
    # reading the tracks sets radarUnavailable False for radard; sunnypilot's longitudinal tuning, which reads it, stays as
    # without a radar: no jerk-limited integration, the fixed 5.0 lower jerk in Predictive
    car_ctrl = SimpleNamespace(longActive=True, actuators=SimpleNamespace(accel=0.0))
    car_state = SimpleNamespace(out=SimpleNamespace(vEgo=10.0, aEgo=-3.5), aBasis=-3.3)
    results = {}
    for name, radar_unavailable, flags in (("no radar", True, 0), ("tracks", False, HyundaiFlagsSP.RADAR_KEEPALIVE_TRACKS.value),
                                           ("a radar", False, 0)):
      CP = structs.CarParams(carFingerprint=CAR.KIA_EV6, radarUnavailable=radar_unavailable)
      ctrl = LongitudinalController(CP, structs.CarParamsSP(flags=HyundaiFlagsSP.LONG_TUNING_PREDICTIVE.value | flags))
      ctrl.accel_cmd, ctrl.accel_last = -3.5, -1.0
      ctrl.calculate_jerk(car_ctrl, car_state, structs.CarControl.Actuators.LongControlState.pid)
      ctrl.calculate_accel(car_ctrl)
      results[name] = (ctrl.radar_unavailable, ctrl.jerk_lower, ctrl.actual_accel)
    self.assertEqual(results["tracks"], results["no radar"])
    self.assertEqual(results["no radar"][1:], (5.0, -3.5))
    self.assertNotEqual(results["a radar"], results["no radar"])  # the coupling this keeps the tracks out of


if __name__ == "__main__":
  unittest.main()
