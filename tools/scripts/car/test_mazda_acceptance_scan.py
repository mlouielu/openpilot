import os
import tempfile
import unittest
from types import SimpleNamespace

from tools.scripts.car.mazda_acceptance_scan import (
  CRZ_EVENTS,
  CRZ_INFO,
  TX_ECHO_BUS,
  Occurrence,
  Sent,
  analyze,
  ap,
  collect,
  crz_info_inverted_sum,
  decode_crz_events,
  decode_crz_info,
  find_tests,
  judge,
  local_rlogs,
  moto_be,
  read_route,
  tag_index,
)
from tools.scripts.car.mazda_pcm_twin import Frame, model, run, sort_frames

MS = 1_000_000
OFFSET_NS = 3 * MS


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


def synthetic_log(model_name: str = "event+differs", phase: int = 3, n_tests: int = len(ap.TESTS),
                  stop_after_frames: int | None = None, swap_first_pair_echo: bool = False) -> list[tuple]:
  """The real probe's sends over n_tests tests as logged frames (sendcan, the panda's echoes), and the PCM's
  ACCEL_REQUEST from the twin running model_name at one phase"""
  probe = ap.AcceptanceProbe()
  rows: list[tuple] = []
  frames: list[Frame] = []
  k, started, sent, swapped = 0, 0, 0, False
  while stop_after_frames is None or sent < stop_after_frames:
    t = k * 10 * MS + OFFSET_NS
    was_active = probe.active
    sends = probe.update(True, True, k, 5)
    started += probe.active and not was_active
    if started > n_tests:
      break  # the gap before this extra test already covers the last test's window
    datas = [crz_info_bytes(s.counter, s.accel, good_checksum=not s.break_checksum) for s in sends]
    for n, (s, dat) in enumerate(zip(sends, datas, strict=True)):
      rows.append(("sendcan", t, CRZ_INFO, 0, dat))
      frames.append(Frame(t, k, n, s.counter, s.accel, not s.break_checksum))
      sent += 1
    echoes = list(datas)
    if swap_first_pair_echo and not swapped and len(echoes) == 2:
      echoes.reverse()
      swapped = True
    rows += [("can", t + MS, CRZ_INFO, TX_ECHO_BUS, dat) for dat in echoes]
    k += 1
  m = model(model_name)
  times, outs = run(sort_frames(frames), m, m.phases()[phase])
  rows += [("can", t + 2 * MS, CRZ_EVENTS, 0, crz_events_bytes(o)) for t, o in zip(times, outs, strict=True)]
  rows.sort(key=lambda r: r[1])  # stable: frames of one sendcan msg stay together, in order
  return rows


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
    self.assertFalse(decode_crz_info(crz_info_bytes(3, ap.DIP_ACCEL, good_checksum=False))["chk_ok"])

  def test_crz_events_accel_request_round_trip(self):
    for a in (-0.3, 0.0, 0.5, -0.8):
      self.assertAlmostEqual(decode_crz_events(crz_events_bytes(a))["accel_request"], a, places=2)

  def test_collect_sorts_frames_by_source(self):
    msgs = [
      event("sendcan", 10, CRZ_INFO, crz_info_bytes(3, ap.DIP_ACCEL)),
      event("can", 11, CRZ_INFO, crz_info_bytes(3, ap.DIP_ACCEL), bus=TX_ECHO_BUS),
      event("can", 12, CRZ_EVENTS, crz_events_bytes(-0.2)),
      event("can", 13, CRZ_INFO, crz_info_bytes(9, -0.9), bus=0),  # the radar's own
      event("can", 14, CRZ_INFO, crz_info_bytes(9, -0.9), bus=2),  # bus 2, ignored
    ]
    log = collect(read_route(msgs))
    self.assertEqual([3], [s.counter for s in log.sent])
    self.assertEqual([9], [s.counter for s in log.radar])
    self.assertEqual(1, len(log.tx))
    self.assertEqual(1, len(log.echoes))

  def test_collect_keeps_batches(self):
    rows = [("sendcan", 10 * MS, CRZ_INFO, 0, crz_info_bytes(c, 0.)) for c in (1, 2)]
    rows.append(("sendcan", 20 * MS, CRZ_INFO, 0, crz_info_bytes(3, 0.)))
    log = collect(rows)
    self.assertEqual([(0, 0), (0, 1), (1, 0)], [(s.batch, s.order) for s in log.sent])


class TestFind(unittest.TestCase):
  def test_tag_index(self):
    def sent(raw, ok=True):
      return Sent(0, 0, 0, 0, raw, ok)
    self.assertEqual(0, tag_index(sent(4095)))
    self.assertEqual(len(ap.TESTS) - 1, tag_index(sent(4096 - len(ap.TESTS))))
    self.assertIsNone(tag_index(sent(4096)))
    self.assertIsNone(tag_index(sent(4096 - len(ap.TESTS) - 1)))
    self.assertIsNone(tag_index(sent(4095, ok=False)))

  def test_finds_every_test_with_its_counter(self):
    log = collect(synthetic_log())
    occs = find_tests(log.sent)
    self.assertEqual(list(ap.TEST_NAMES), [o.name for o in occs])
    self.assertTrue(all(o.complete for o in occs))
    for o in occs:
      first = [f for slot in ap.TESTS[o.index][1] for f in slot][0]
      self.assertEqual((o.last + first[0]) % 16, o.frames[0].counter, o.name)

  def test_stop_hold_frames_are_not_tags(self):
    # the stop hold's raw -1 command, with counters rising and no gap frame before it
    sent = [Sent(i * 20 * MS, i, 0, i % 16, 4095, True) for i in range(30)]
    self.assertEqual([], find_tests(sent))

  def test_a_test_cut_short(self):
    full = collect(synthetic_log(n_tests=3))
    occs = find_tests(full.sent)
    first_frame_of_third = occs[2].frames[0]
    cut_at = next(n for n, s in enumerate(full.sent) if s == first_frame_of_third) + 1
    log = collect(synthetic_log(n_tests=3, stop_after_frames=cut_at))
    last = find_tests(log.sent)[-1]
    self.assertFalse(last.complete)
    judge(last, log.echoes)
    self.assertEqual("cut", last.observed)


class TestJudge(unittest.TestCase):
  def occ(self):
    return Occurrence(0, "step+1", 0, 0, 100 * MS, True)

  def test_dip_flat_and_no_echo(self):
    echoes = [(90 * MS, 0.001), (140 * MS, -0.08), (180 * MS, -0.16)]
    o = self.occ()
    judge(o, echoes)
    self.assertEqual(("dip", 0.001, -0.16), (o.observed, o.baseline, o.minimum))
    o = self.occ()
    judge(o, [(90 * MS, 0.001), (140 * MS, -0.05)])
    self.assertEqual("flat", o.observed)
    o = self.occ()
    judge(o, [(90 * MS, 0.001), (400 * MS, -0.3)])  # past the 250 ms window
    self.assertEqual("no echo", o.observed)


class TestPairOrder(unittest.TestCase):
  def test_in_order(self):
    res = analyze(collect(synthetic_log()))
    pairs = [o for o in res.occurrences if o.tx_check]
    self.assertEqual(8, len(pairs))
    self.assertTrue(all(o.tx_check == "ok" for o in pairs), [(o.name, o.tx_check) for o in pairs])

  def test_out_of_order(self):
    res = analyze(collect(synthetic_log(swap_first_pair_echo=True)))
    checks = {o.name: o.tx_check for o in res.occurrences if o.tx_check}
    self.assertIn(checks["same dip1st"], ("order", "split"))


class TestEndToEnd(unittest.TestCase):
  def test_the_twin_recovers_the_pcm_that_made_the_log(self):
    for name in ("event+differs", "latest20+differs"):
      res = analyze(collect(synthetic_log(name, n_tests=2 * len(ap.TESTS))))
      control = [o for o in res.occurrences if o.name == "step+1" and o.judged]
      self.assertTrue(control and all(o.observed == "dip" for o in control))
      best_ll = res.ranking[0][1]
      self.assertAlmostEqual(best_ll, dict(res.ranking)[name], msg=f"{name}: {res.ranking[:3]}")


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
