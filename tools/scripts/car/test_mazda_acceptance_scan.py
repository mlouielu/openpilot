import os
import tempfile
import unittest
from types import SimpleNamespace

from tools.scripts.car.mazda_acceptance_scan import (
  DIP_ACCEL,
  GAP_ACCEL,
  HOLD_FRAMES,
  classify,
  collect,
  crz_info_inverted_sum,
  decode_crz_events,
  decode_crz_info,
  local_rlogs,
  marked_runs,
  moto_be,
  read_route,
  verdict,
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


def sent_frames(spec, t0=0):
  """(counter, accel, good_checksum) per 50 Hz frame -> decoded (t, info) rows, as collect() returns them"""
  return [((t0 + 20 * i) * MS, decode_crz_info(crz_info_bytes(c, a, good_checksum=ok))) for i, (c, a, ok) in enumerate(spec)]


class TestDecode(unittest.TestCase):
  def test_moto_be_reproduces_known_accel_cmd_slice(self):
    # the probe's confirmed vector: CRZ_INFO 01ffe21826800857 decodes ACCEL_CMD 0.1884765625 m/s^2
    dat = bytes.fromhex("01ffe21826800857")
    self.assertEqual((dat[2] & 3) << 11 | dat[3] << 3 | dat[4] >> 5, moto_be(dat, 17, 13))
    self.assertAlmostEqual(decode_crz_info(dat)["accel"], 0.1885, places=4)
    self.assertTrue(decode_crz_info(dat)["chk_ok"])

  def test_crz_info_round_trip(self):
    for counter in (0, 5, 15):
      for accel in (-0.8, -0.3, 0.0, 1.5):
        info = decode_crz_info(crz_info_bytes(counter, accel))
        self.assertEqual(info["counter"], counter)
        self.assertAlmostEqual(info["accel"], round(accel, 4), places=2)
        self.assertTrue(info["engaged"])
        self.assertTrue(info["chk_ok"])

  def test_bad_checksum_is_flagged(self):
    self.assertFalse(decode_crz_info(crz_info_bytes(3, DIP_ACCEL, good_checksum=False))["chk_ok"])

  def test_crz_events_accel_request_round_trip(self):
    for a in (-0.3, 0.0, 0.5, -0.8):
      self.assertAlmostEqual(decode_crz_events(crz_events_bytes(a))["accel_request"], a, places=2)

  def test_collect_reads_sends_from_sendcan_and_echo_from_can(self):
    msgs = [
      event("sendcan", 10, 0x21B, crz_info_bytes(3, DIP_ACCEL)),
      event("can", 12, 0x21F, crz_events_bytes(-0.2)),
      event("can", 13, 0x21B, crz_info_bytes(9, -0.9), bus=2),  # bus 2, ignored
    ]
    sent, echoes = collect(read_route(msgs))
    self.assertEqual(1, len(sent))
    self.assertEqual(3, sent[0][1]["counter"])
    self.assertEqual(1, len(echoes))


class TestMarkedRuns(unittest.TestCase):
  def test_finds_a_gap_preceded_run_of_identical_dip_copies(self):
    gap = [(c, GAP_ACCEL, True) for c in (5, 6, 7)]
    marked = [(7, DIP_ACCEL, True)] * HOLD_FRAMES  # reappear-like: same counter, four copies
    after = [(8, GAP_ACCEL, True)]
    runs = marked_runs(sent_frames(gap + marked + after))
    self.assertEqual(1, len(runs))
    prev, run = runs[0]
    self.assertEqual(7, prev[1]["counter"])
    self.assertEqual(HOLD_FRAMES, len(run))
    self.assertTrue(all(r[1]["counter"] == 7 for r in run))

  def test_ignores_ordinary_braking_with_changing_counters(self):
    # openpilot's own braking at -0.3 never repeats a counter, even right after a 0.0 frame
    spec = [(0, GAP_ACCEL, True)] + [(c, DIP_ACCEL, True) for c in range(1, 9)]
    self.assertEqual([], marked_runs(sent_frames(spec)))

  def test_ignores_a_dip_run_not_preceded_by_a_gap(self):
    spec = [(2, -0.5, True)] + [(3, DIP_ACCEL, True)] * HOLD_FRAMES
    self.assertEqual([], marked_runs(sent_frames(spec)))

  def test_ignores_a_run_longer_than_the_probe_holds(self):
    spec = [(2, GAP_ACCEL, True)] + [(3, DIP_ACCEL, True)] * (HOLD_FRAMES + 2)
    self.assertEqual([], marked_runs(sent_frames(spec)))


class TestClassify(unittest.TestCase):
  def test_all_six_tests_by_delta(self):
    prev = 10
    self.assertEqual(("control", 1), classify(prev, 11, True))
    self.assertEqual(("checksum", 1), classify(prev, 11, False))
    self.assertEqual(("reappear", 15), classify(prev, 9, True))
    self.assertEqual(("repeat", 0), classify(prev, 10, True))
    self.assertEqual(("window", 14), classify(prev, 8, True))
    self.assertEqual(("skip", 2), classify(prev, 12, True))

  def test_wraps_and_unknowns(self):
    self.assertEqual(("control", 1), classify(15, 0, True))
    self.assertEqual(("reappear", 15), classify(0, 15, True))
    self.assertEqual(("unknown", 5), classify(0, 5, True))
    self.assertEqual(("unknown", 15), classify(0, 15, False))  # a bad checksum outside the checksum test


class TestVerdict(unittest.TestCase):
  def echoes(self, values, t0=0, step=20):
    return [((t0 + step * i) * MS, {"accel_request": v}) for i, v in enumerate(values)]

  def test_accepted_on_a_dip(self):
    # baseline 0.0 at the run's start (t=40 ms), then the rate-limited dip to -0.25 and back
    e = self.echoes([0.0, 0.0, 0.0, 0.0, -0.08, -0.08, -0.16, -0.16, -0.25, -0.25, -0.17, -0.09, 0.0])
    v, base, low = verdict(40 * MS, e)
    self.assertEqual("ACCEPTED", v)
    self.assertAlmostEqual(0.0, base)
    self.assertAlmostEqual(-0.25, low)

  def test_rejected_when_flat(self):
    e = self.echoes([0.001] * 20)
    self.assertEqual("rejected", verdict(40 * MS, e)[0])

  def test_a_small_wiggle_is_not_a_dip(self):
    e = self.echoes([0.0, 0.0, 0.0, -0.04, -0.06, -0.03, 0.0, 0.0])
    self.assertEqual("rejected", verdict(40 * MS, e)[0])

  def test_no_echo_without_samples(self):
    self.assertEqual("no echo", verdict(40 * MS, [])[0])
    self.assertEqual("no echo", verdict(40 * MS, self.echoes([0.0], t0=1000))[0])  # nothing before the run
    self.assertEqual("no echo", verdict(40 * MS, self.echoes([0.0], t0=0))[0])     # nothing after it

  def test_ignores_samples_past_the_window(self):
    e = self.echoes([0.0, 0.0, 0.0] + [0.0] * 13 + [-0.4])  # the drop lands ~300 ms after the start
    self.assertEqual("rejected", verdict(40 * MS, e)[0])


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
