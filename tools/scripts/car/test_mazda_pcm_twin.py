import importlib.util
import sys
import unittest
from pathlib import Path

from tools.scripts.car.mazda_pcm_twin import (
  MODELS,
  Frame,
  Model,
  arbitrate_emergency,
  arbitrate_min,
  arbitrate_shadow,
  dipped,
  model,
  predict,
  predict_all,
  radar_trace,
  rank,
  run,
  simulate_race,
  sort_frames,
)

MS = 1_000_000
OFFSET_NS = 3 * MS  # frames off the 2 ms phase grid, as real ones never sit exactly on a PCM tick
PROBE_PATH = Path(__file__).resolve().parents[3] / "opendbc_repo" / "opendbc" / "car" / "mazda" / "acceptance_probe.py"


def load_probe():
  spec = importlib.util.spec_from_file_location("mazda_acceptance_probe", PROBE_PATH)
  mod = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = mod
  spec.loader.exec_module(mod)
  return mod


# the fits to the probe's drives need the probe itself, which only the mazda-acceptance-probe branch of opendbc has
ap = load_probe() if PROBE_PATH.exists() else None
needs_probe = unittest.skipUnless(ap, "opendbc without acceptance_probe.py")


def probe_stream(n_tests: int) -> tuple[list[Frame], list[tuple[str, int]]]:
  """The frames the real probe sends over n_tests tests, and (test name, its first frame's time) per test"""
  probe = ap.AcceptanceProbe()
  frames: list[Frame] = []
  starts: list[tuple[str, int]] = []
  k = 0
  while len(starts) < n_tests or probe.active:
    t = k * 10 * MS + OFFSET_NS
    was_active = probe.active
    sends = probe.update(True, True, k, 5)
    if probe.active and not was_active:
      starts.append((sends[0].test, t))
    for n, s in enumerate(sends):
      frames.append(Frame(t, k, n, s.counter, s.accel, not s.break_checksum))
    k += 1
  for _ in range(40):  # the gap after the last test, so its window is covered
    t = k * 10 * MS + OFFSET_NS
    for n, s in enumerate(probe.update(True, True, k, 5)):
      frames.append(Frame(t, k, n, s.counter, s.accel, not s.break_checksum))
    k += 1
  return sort_frames(frames), starts


def windows(starts):
  return [(t, t + 250 * MS) for _, t in starts]


@needs_probe
class TestPairs(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.frames, cls.starts = probe_stream(len(ap.TESTS))
    cls.names = [n for n, _ in cls.starts]

  def p(self, model_name: str, test: str) -> float:
    i = self.names.index(test)
    return predict(self.frames, [windows(self.starts)[i]], model(model_name))[0]

  def test_same_tick_pairs(self):
    expected = {  # dip on: same dip1st, same dip2nd, diff dip1st, diff dip2nd
      "event": (1, 0, 0, 1),
      "latest20": (0, 1, 0, 1),
      "first20": (1, 0, 1, 0),
    }
    for behavior, want in expected.items():
      got = tuple(self.p(f"{behavior}+differs", t) for t in ("same dip1st", "same dip2nd", "diff dip1st", "diff dip2nd"))
      self.assertEqual(want, got, behavior)

  def test_spaced_pairs(self):
    # checked as they arrive, 10 ms apart changes nothing
    got = tuple(self.p("event+differs", t) for t in ("same dip1st 10ms", "same dip2nd 10ms", "diff dip1st 10ms",
                                                      "diff dip2nd 10ms"))
    self.assertEqual((1, 0, 0, 1), got)
    # sampled, it depends where the PCM's tick falls between the two frames
    sampled = [self.p(f"{b}+differs", t) for b in ("latest20", "first20", "latest40", "first40")
               for t in ("same dip1st 10ms", "same dip2nd 10ms", "diff dip1st 10ms", "diff dip2nd 10ms")]
    self.assertTrue(any(0 < p < 1 for p in sampled))

  def test_fast_mailbox_matches_drive_5d(self):
    # what drive 0000005d showed: back to back, the later frame wins (it overwrites the earlier one before the PCM
    # reads it); 10 ms apart, both are read, so the second only counts if its counter differs
    for behavior in ("latest5", "latest10"):
      same_tick = tuple(self.p(f"{behavior}+differs", t) for t in ("same dip1st", "same dip2nd", "diff dip1st", "diff dip2nd"))
      spaced = tuple(self.p(f"{behavior}+differs", t) for t in ("same dip1st 10ms", "same dip2nd 10ms", "diff dip1st 10ms",
                                                                "diff dip2nd 10ms"))
      self.assertEqual((0, 1, 0, 1), same_tick, behavior)
      self.assertEqual((1, 0, 0, 1), spaced, behavior)


class TestRules(unittest.TestCase):
  def test_counter_rules(self):
    def accepted(rule):
      return [d for d in range(16) if Model("event", rule).accepts(0, Frame(0, 0, 0, d, 0., True))]
    self.assertEqual(list(range(1, 16)), accepted("differs"))
    self.assertEqual([1], accepted("e2e1"))
    self.assertEqual(list(range(1, 8)), accepted("e2e7"))
    self.assertFalse(Model("event", "differs").accepts(0, Frame(0, 0, 0, 1, 0., False)))  # wrong checksum

  @needs_probe
  def test_step_sweep_under_differs(self):
    frames, starts = probe_stream(len(ap.TESTS))
    ps = predict(frames, windows(starts), model("event+differs"))
    for (name, _), p in zip(starts, ps, strict=True):
      if name.startswith("step"):
        self.assertEqual(0. if name == "step+0" else 1., p, name)
      if name == "checksum":
        self.assertEqual(0., p)


class TestOutput(unittest.TestCase):
  def stream(self, dip_frames: list[int]) -> list[Frame]:
    """50 Hz frames with rising counters, the ones at the given indices sending the dip"""
    return [Frame(i * 20 * MS + OFFSET_NS, i, 0, i % 16, -0.3 if i in dip_frames else 0., True) for i in range(40)]

  def test_an_80ms_hold_dips(self):
    frames = self.stream([20, 21, 22, 23])
    times, outs = run(frames, model("event+differs"), 0)
    self.assertTrue(dipped(times, outs, 20 * 20 * MS, 20 * 20 * MS + 250 * MS))

  def test_a_single_10ms_dip_does_not(self):
    # a dip frame, then 10 ms later a baseline frame that replaces it before two output steps go by
    frames = self.stream([])
    frames.append(Frame(20 * 20 * MS + OFFSET_NS + 10 * MS, 999, 0, 7, -0.3, True))  # a dip between two baselines
    frames.append(Frame(20 * 20 * MS + OFFSET_NS + 19 * MS, 1000, 0, 8, 0., True))  # 9 ms later
    frames = sort_frames(frames)
    for phase in model("event+differs").phases():
      times, outs = run(frames, model("event+differs"), phase)
      self.assertFalse(dipped(times, outs, 20 * 20 * MS, 20 * 20 * MS + 250 * MS))


class TestSelection(unittest.TestCase):
  @needs_probe
  def test_the_generating_model_ranks_first(self):
    frames, starts = probe_stream(2 * len(ap.TESTS))
    ws = windows(starts)
    preds = predict_all(frames, ws)
    for name in ("event+differs", "latest20+differs", "first40+differs", "event+e2e7"):
      m = model(name)
      times, outs = run(frames, m, m.phases()[3], end_ns=ws[-1][1] + 20 * MS)
      ys = [dipped(times, outs, s, e) for s, e in ws]
      ranking = rank(preds, ys)
      best = ranking[0][1]
      self.assertAlmostEqual(best, dict(ranking)[name], msg=f"{name} not best: {ranking[:3]}")

  def test_models(self):
    self.assertEqual(27, len(MODELS))  # 9 behaviors x 3 rules


class TestRace(unittest.TestCase):
  SEC = 1_000_000_000

  def brake_trace(self):
    # a radar cruising at -0.05 with a 1 s brake to -3.0 in the middle
    def accel(t):
      return -3.0 if self.SEC <= t < 2 * self.SEC else -0.05
    return radar_trace(4 * self.SEC, accel, jitter_ns=2 * MS)

  def test_min_arbitration_never_underbrakes(self):
    # openpilot always wanting more braking than the radar: the raced output is never less braking, in or out of emergency
    radar = radar_trace(3 * self.SEC, -0.5, jitter_ns=2 * MS)
    r = simulate_race(radar, -2.0, model("latest10+differs"), 500_000, arb=arbitrate_min, emergency_level=-0.2)
    self.assertLessEqual(r.emergency_lag, 1e-9)

  def test_emergency_braking_is_reached(self):
    # even with openpilot accelerating, the hard radar brake still comes through under emergency arbitration
    r = simulate_race(self.brake_trace(), 0.3, model("latest10+differs"), 500_000, arb=arbitrate_emergency(-1.5))
    self.assertTrue(r.reached_radar_brake)
    self.assertLessEqual(r.max_raced_brake, -3.0 + 0.08 + 1e-9)
    self.assertGreater(r.emergency_steps, 0)

  def test_panda_timing_wins_more_than_python(self):
    radar = self.brake_trace()
    m = model("latest10+differs")
    panda = simulate_race(radar, 0.3, m, 500_000, op_jitter_ns=200 * 1000)
    python = simulate_race(radar, 0.3, m, 16 * MS, op_jitter_ns=200 * 1000)
    self.assertGreater(panda.win_rate, python.win_rate)
    self.assertGreater(panda.win_rate, 0.9)

  def test_the_cars_arbitration_keeps_the_radars_brake(self):
    # radar_shadow.Arbiter, the one the car runs: the hard brake comes through, and cruise is openpilot's
    r = simulate_race(self.brake_trace(), 0.3, model("latest10+differs"), 500_000, arb=arbitrate_shadow())
    self.assertTrue(r.reached_radar_brake)
    self.assertLessEqual(r.max_raced_brake, -3.0 + 0.08 + 1e-9)
    self.assertGreater(r.win_rate, 0.9)

  def test_emergency_arbitration_lets_cruise_through(self):
    # radar coasting, openpilot wanting to accelerate: openpilot owns the command most of the time
    radar = radar_trace(3 * self.SEC, -0.05, jitter_ns=2 * MS)
    r = simulate_race(radar, 0.5, model("latest10+differs"), 500_000, arb=arbitrate_emergency(-1.5))
    self.assertGreater(r.win_rate, 0.9)
    self.assertEqual(0, r.emergency_steps)  # the radar never braked hard, so nothing to preserve


if __name__ == "__main__":
  unittest.main()
