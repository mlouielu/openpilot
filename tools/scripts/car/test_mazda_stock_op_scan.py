import unittest

from tools.scripts.car.mazda_stock_op_scan import CRZ_EVENTS, CRZ_INFO, PANDA_ECHO, Log, counter_ahead, crz_events_accel, crz_info_accel, \
                                                  periods, tally, verdicts

MS = 1_000_000


def crz_info(accel: float, counter: int) -> bytes:
  raw = round((accel + 4) * 1024)
  return bytes([0, 0, raw >> 11, (raw >> 3) & 0xFF, (raw & 0x07) << 5, 0, counter & 0x0F, 0])


def crz_events(accel: float) -> bytes:
  raw = round((accel + 4) / 0.0009768)
  return bytes([0, 0, 0, 0, raw >> 12, (raw >> 4) & 0xFF, (raw & 0x0F) << 4, 0])


def drive(cycles: int, radar_accel: float, op_accel: float, follows: str, copy_delay_ms: int = 5, start: int = 0,
          standstill: bool = False, late_every: int = 0) -> Log:
  """cycles radar frames 20 ms apart, a copy behind each, and the PCM's request following one of them. With late_every,
  each such copy goes out after the radar's next frame, with a counter that is no longer one ahead"""
  log = Log()
  for k in range(cycles):
    t = start + k * 20 * MS
    late = late_every and k % late_every == 0
    log.frame(t, CRZ_INFO, 0, crz_info(radar_accel, k))
    log.frame(t + (25 if late else copy_delay_ms) * MS, CRZ_INFO, PANDA_ECHO, crz_info(op_accel, k + 1))
    log.frame(t + 12 * MS, CRZ_EVENTS, 0, crz_events(op_accel if follows == "op" else radar_accel))
    log.states.append((t, 0. if standstill else 15., standstill, False, False))
  return log


class TestDecode(unittest.TestCase):
  def test_accels_round_trip(self):
    for accel in (-3.5, -1.5, -0.25, 0., 0.5, 2.):
      self.assertAlmostEqual(accel, crz_info_accel(crz_info(accel, 3)), places=3)
      self.assertAlmostEqual(accel, crz_events_accel(crz_events(accel)), places=3)

  def test_only_bus_0_and_its_echo(self):
    log = Log()
    log.frame(0, CRZ_INFO, 2, crz_info(0., 0))               # the camera's side
    log.frame(0, CRZ_INFO, PANDA_ECHO + 2, crz_info(0., 0))  # openpilot's frame for the camera
    log.frame(0, CRZ_EVENTS, 2, crz_events(0.))
    self.assertEqual(([], [], []), (log.radar, log.copies, log.requests))


class TestVerdicts(unittest.TestCase):
  def share(self, log: Log) -> tuple[dict[str, int], float | None]:
    return tally(verdicts(log), 0, 10**12)

  def test_the_pcm_follows_openpilot(self):
    n, share = self.share(drive(50, 0.5, -0.5, "op"))
    self.assertEqual(1., share)
    self.assertEqual(0, n["radar"] + n["both"] + n["neither"])

  def test_the_pcm_follows_the_radar(self):
    _, share = self.share(drive(50, 0.5, -0.5, "radar"))
    self.assertEqual(0., share)

  def test_agreeing_commands_tell_nothing(self):
    n, share = self.share(drive(50, 0.3, 0.305, "op"))
    self.assertIsNone(share)
    self.assertEqual(50, n["both"])

  def test_a_standstill_tells_nothing(self):
    self.assertEqual([], verdicts(drive(50, 0.5, -0.5, "op", standstill=True)))

  def test_no_verdict_without_a_live_radar(self):
    log = drive(50, 0.5, -0.5, "op")
    log.radar.clear()  # openpilot owns the radar: its frames are the only ones
    self.assertEqual([], verdicts(log))
    self.assertEqual([], periods(log))


class TestPeriods(unittest.TestCase):
  def test_a_gap_splits_them(self):
    log = drive(50, 0.5, -0.5, "op")
    later = drive(25, 0.5, -0.5, "op", start=3000 * MS)
    log.radar += later.radar
    log.copies += later.copies
    spans = periods(log)
    self.assertEqual(2, len(spans))
    self.assertEqual((5 * MS, 49 * 20 * MS + 5 * MS), spans[0])

  def test_counter_ahead(self):
    self.assertEqual((50, 50), counter_ahead(drive(50, 0.5, -0.5, "op")))
    ok, total = counter_ahead(drive(50, 0.5, -0.5, "op", late_every=10))
    self.assertEqual((45, 50), (ok, total))


if __name__ == "__main__":
  unittest.main()
