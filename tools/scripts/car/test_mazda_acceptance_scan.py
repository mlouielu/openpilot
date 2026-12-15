import os
import tempfile
import unittest
from types import SimpleNamespace

from tools.scripts.car.mazda_acceptance_scan import (
  bursts,
  classify,
  collect,
  crz_info_inverted_sum,
  decode_crz_events,
  decode_crz_info,
  local_rlogs,
  moto_be,
  pair,
  read_route,
)

MS = 1_000_000


def crz_info_bytes(counter: int, accel: float, engaged: bool = True, good_checksum: bool = True) -> bytes:
  raw = round((accel + 4.0) * 1024)
  dat = bytearray(8)
  dat[2] = (raw >> 11) & 0x03
  dat[3] = (raw >> 3) & 0xFF
  dat[4] = ((raw & 0x07) << 5) | (0x02 if engaged else 0)
  dat[6] = counter & 0x0F
  dat[7] = crz_info_inverted_sum(dat)
  if not good_checksum:
    dat[7] ^= 0x01
  return bytes(dat)


def crz_events_bytes(accel_request: float, ctr: int = 0) -> bytes:
  raw = round((accel_request + 4.0) / 0.0009768009768)
  dat = bytearray(8)
  dat[4] = (raw >> 12) & 0x01
  dat[5] = (raw >> 4) & 0xFF
  dat[6] = ((raw & 0x0F) << 4) | (ctr & 0x0F)
  return bytes(dat)


def event(kind, t, address, dat, bus=0):
  frame = SimpleNamespace(address=address, dat=dat, src=bus)
  return SimpleNamespace(which=lambda k=kind: k, logMonoTime=t * MS, **{kind: [frame]})


class TestDecode(unittest.TestCase):
  def test_moto_be_reproduces_known_accel_cmd_slice(self):
    # the probe's confirmed vector: CRZ_INFO 01ffe21826800857 decodes ACCEL_CMD 0.1884765625 m/s^2
    dat = bytes.fromhex("01ffe21826800857")
    self.assertEqual((dat[2] & 3) << 11 | dat[3] << 3 | dat[4] >> 5, moto_be(dat, 17, 13))
    self.assertAlmostEqual(decode_crz_info(dat)["accel"], 0.1885, places=4)
    self.assertTrue(decode_crz_info(dat)["chk_ok"])

  def test_crz_info_round_trip(self):
    for counter in (0, 5, 15):
      for accel in (-0.8, -0.1, 0.0, 1.5):
        info = decode_crz_info(crz_info_bytes(counter, accel))
        self.assertEqual(info["counter"], counter)
        self.assertAlmostEqual(info["accel"], round(accel, 4), places=2)
        self.assertTrue(info["engaged"])
        self.assertTrue(info["chk_ok"])

  def test_bad_checksum_is_flagged(self):
    self.assertFalse(decode_crz_info(crz_info_bytes(3, -0.2, good_checksum=False))["chk_ok"])

  def test_crz_events_accel_request_round_trip(self):
    for a in (-0.3, 0.0, 0.5, -0.8):
      self.assertAlmostEqual(decode_crz_events(crz_events_bytes(a))["accel_request"], a, places=2)


class TestScoring(unittest.TestCase):
  def test_pair_takes_the_next_echo(self):
    sent = [(100 * MS, {"accel": -0.2}), (200 * MS, {"accel": -0.3})]
    echoes = [(90 * MS, {"accel_request": 0.0}), (115 * MS, {"accel_request": -0.2}), (210 * MS, {"accel_request": -0.3})]
    paired = pair(sent, echoes)
    self.assertEqual(paired[0][2]["accel_request"], -0.2)  # the 115 ms echo, not the earlier 90 ms
    self.assertEqual(paired[1][2]["accel_request"], -0.3)

  def test_pair_none_when_echo_too_far(self):
    sent = [(100 * MS, {"accel": -0.2})]
    echoes = [(500 * MS, {"accel_request": -0.2})]
    self.assertIsNone(pair(sent, echoes)[0][2])

  def test_bursts_split_on_the_gap_accel(self):
    def row(accel):
      return (0, {"accel": accel, "counter": 0, "chk_ok": True}, None)
    rows = [row(0.0), row(-0.1), row(-0.2), row(0.0), row(0.0), row(-0.3), row(-0.4)]
    self.assertEqual([2, 2], [len(g) for g in bursts(rows)])

  def test_bursts_ignore_ordinary_braking(self):
    def row(accel):
      return (0, {"accel": accel, "counter": 0, "chk_ok": True}, None)
    # a long run of off-grid braking that is not preceded by an exact-zero gap: not the probe, so no burst
    rows = [row(-0.23), row(-0.41), row(-0.67), row(-0.88), row(-1.1), row(-0.52)]
    self.assertEqual([], bursts(rows))
    # even an on-grid run that is not gap-preceded is rejected
    self.assertEqual([], bursts([row(-0.5)] + [row(-0.1), row(-0.2), row(-0.3)]))
    # a gap then a clean on-grid staircase is the one burst, capped at the longest test
    staircase = [row(-0.1 * (i + 1)) for i in range(8)]
    self.assertEqual([8], [len(g) for g in bursts([row(0.0)] + staircase + [row(0.0)])])

  def test_classify_maps_the_proposed_sequence(self):
    self.assertEqual("counter_reappear", classify([0, 1, 2, 1, 3], False))
    self.assertEqual("counter_repeat", classify([0, 0], False))
    self.assertEqual("counter_window", classify([0, 1, 2, 3, 1], False))
    self.assertEqual("checksum", classify([0, 1, 2, 3, 4], True))
    self.assertEqual("monotonic5", classify([0, 1, 2, 3, 4], False))
    self.assertEqual("waveform", classify([0, 1, 2, 3, 4, 5, 6, 7], False))

  def test_collect_reads_sends_from_sendcan_and_echo_from_can(self):
    msgs = [
      event("sendcan", 10, 0x21B, crz_info_bytes(3, -0.2)),
      event("can", 12, 0x21F, crz_events_bytes(-0.2)),
      event("can", 13, 0x21B, crz_info_bytes(9, -0.9), bus=2),  # bus 2, ignored
    ]
    sent, echoes = collect(read_route(msgs))
    self.assertEqual(1, len(sent))
    self.assertEqual(3, sent[0][1]["counter"])
    self.assertEqual(1, len(echoes))


class TestLocalRlogs(unittest.TestCase):
  def test_route_prefix_sorts_segments_numerically(self):
    with tempfile.TemporaryDirectory() as d:
      route = os.path.join(d, "0000004a--c788cbc7e8")
      for seg in (0, 1, 2, 10):  # created out of numeric order below to prove the sort
        os.makedirs(f"{route}--{seg}")
      for seg in (10, 2, 0, 1):
        open(f"{route}--{seg}/rlog", "w").close()
      files = local_rlogs(route)
      self.assertEqual([f"{route}--{seg}/rlog" for seg in (0, 1, 2, 10)], files)

  def test_single_rlog_file(self):
    with tempfile.TemporaryDirectory() as d:
      f = os.path.join(d, "rlog.bz2")
      open(f, "w").close()
      self.assertEqual([f], local_rlogs(f))

  def test_segment_directory(self):
    with tempfile.TemporaryDirectory() as d:
      seg = os.path.join(d, "0000004a--c788cbc7e8--0")
      os.makedirs(seg)
      open(f"{seg}/rlog.zst", "w").close()
      self.assertEqual([f"{seg}/rlog.zst"], local_rlogs(seg))

  def test_not_a_local_path_returns_none(self):
    self.assertIsNone(local_rlogs("0000004a--c788cbc7e8|2024-01-01--00-00-00"))


if __name__ == "__main__":
  unittest.main()
