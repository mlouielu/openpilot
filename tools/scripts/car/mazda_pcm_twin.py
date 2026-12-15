"""A twin of the Mazda PCM's CRZ_INFO check: which frames it acts on, and how CRZ_EVENTS.ACCEL_REQUEST follows.

Fitted to the acceptance probe's stopped drives (branch mazda-acceptance-probe: opendbc acceptance_probe.py, scored by
mazda_acceptance_scan.py; reports/mazda-pcm-crz-info.md has the result), then usable offline to try race strategies
against a live radar before anything runs on the road: feed it the frames the PCM would see (ours and the radar's, with
their timing) and it predicts what ACCEL_REQUEST does. Run it for the race of stock+OP (opendbc radar_shadow.py).

A model is a counter rule and a processing behavior:
  rules      differs   accept iff the checksum is right and the counter differs from the last accepted one (what the
                       first stopped drive found for steps -2..+2)
             e2e1      accept iff (counter - last) % 16 == 1, a strict +1
             e2e7      accept iff 1 <= (counter - last) % 16 <= 7
             e2e1 and e2e7 are the counter check of the AUTOSAR E2E protection profiles 1 and 2 (AUTOSAR_SWS_E2ELibrary,
             E2E_P01Check / E2E_P02Check with MaxDeltaCounter 1 or 7): a repeated counter is E2E_P_REPEATED, a step past
             MaxDeltaCounter is E2E_P_WRONGSEQUENCE, and the frame is discarded either way. They're the standard
             automotive alternative to differs, so they're the candidates to rule out
  behaviors  event     every frame is checked as it arrives, in order
             latestN   one frame per N ms tick: the last one received since the previous tick
             firstN    one frame per N ms tick: the first one received since the previous tick
An accepted frame sets the target to its ACCEL_CMD. ACCEL_REQUEST steps toward the target every 20 ms by at most SLEW
(0.08 m/s^2 per 20 ms, measured at a stop on the first owned drive). The PCM's tick and output phases can't be observed,
so every prediction is averaged over PHASES phases, which gives P(dip) per test window; for a sampled behavior the output
steps on the same clock as its ticks. Models are ranked by the log-likelihood of the observed dips.
"""
import bisect
import math
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass

OUT_PERIOD_NS = 20_000_000  # ACCEL_REQUEST steps every 20 ms
SLEW = 0.08                 # m/s^2 per output step at a stop
DIP_THRESH = 0.1            # m/s^2 below the window's starting output that counts as a dip (acceptance_probe.DIP_THRESH)
PHASES = 10
P_CLIP = 0.05               # predictions are clipped to [P_CLIP, 1 - P_CLIP]: no model is trusted to be certain


@dataclass(frozen=True)
class Frame:
  """A CRZ_INFO frame as the PCM receives it. Frames sharing a batch arrive at the same instant, in `order`"""
  t: int          # ns
  batch: int
  order: int
  counter: int
  accel: float    # m/s^2, ACCEL_CMD
  chk_ok: bool
  source: str = "op"  # "op" (openpilot) or "radar" (the stock radar)


def sort_frames(frames: Iterable[Frame]) -> list[Frame]:
  return sorted(frames, key=lambda f: (f.t, f.batch, f.order))


RULES: dict[str, Callable[[int], bool]] = {
  "differs": lambda d: d != 0,
  "e2e1": lambda d: d == 1,
  "e2e7": lambda d: 1 <= d <= 7,
}
# behavior -> (which frame of a tick, tick period in ns); event checks every frame
BEHAVIORS: dict[str, tuple[str, int] | None] = {
  "event": None,
  # faster than the 50 Hz frames: a receive buffer (one CAN mailbox per id) the PCM reads every 5 or 10 ms, so a frame
  # overwrites one that arrived since the last read, but frames 10 ms apart are both read (drive 0000005d)
  "latest5": ("latest", 5_000_000),
  "latest10": ("latest", 10_000_000),
  "first5": ("first", 5_000_000),
  "first10": ("first", 10_000_000),
  "latest20": ("latest", 20_000_000),
  "latest40": ("latest", 40_000_000),
  "first20": ("first", 20_000_000),
  "first40": ("first", 40_000_000),
}


@dataclass(frozen=True)
class Model:
  behavior: str
  rule: str

  @property
  def name(self) -> str:
    return f"{self.behavior}+{self.rule}"

  def accepts(self, last: int | None, frame: Frame) -> bool:
    if not frame.chk_ok:
      return False
    return last is None or RULES[self.rule]((frame.counter - last) % 16)

  def phases(self, n: int = PHASES) -> list[int]:
    sampled = BEHAVIORS[self.behavior]
    period = OUT_PERIOD_NS if sampled is None else sampled[1]
    return [period * k // n for k in range(n)]


MODELS = tuple(Model(b, r) for b in BEHAVIORS for r in RULES)


def model(name: str) -> Model:
  behavior, rule = name.split("+")
  return Model(behavior, rule)


def run(frames: Sequence[Frame], m: Model, phase_ns: int, slew: float = SLEW, end_ns: int | None = None,
        out0: float = 0.0) -> tuple[list[int], list[float]]:
  """Simulate the PCM over frames (sorted with sort_frames). Returns the output step times and ACCEL_REQUEST after each.
  Output steps fall on phase_ns + k * 20 ms; a sampled behavior checks a frame on the steps that are its ticks"""
  if not frames:
    return [], []
  sampled = BEHAVIORS[m.behavior]
  pick, period = sampled if sampled is not None else (None, 0)
  # the clock steps at the tick when it is faster than the output (5 or 10 ms); the output still steps every 20 ms
  step = min(period, OUT_PERIOD_NS) if pick is not None else OUT_PERIOD_NS
  end = end_ns if end_ns is not None else frames[-1].t + 15 * OUT_PERIOD_NS
  t = phase_ns + math.ceil((frames[0].t - phase_ns) / OUT_PERIOD_NS) * OUT_PERIOD_NS
  last: int | None = None
  target = out = out0
  pending: list[Frame] = []
  times: list[int] = []
  outs: list[float] = []
  i, n = 0, len(frames)
  while t <= end:
    while i < n and frames[i].t <= t:
      f = frames[i]
      i += 1
      if pick is None:
        if m.accepts(last, f):
          last, target = f.counter, f.accel
      else:
        pending.append(f)
    if pick is not None and (t - phase_ns) % period == 0:
      if pending:
        f = pending[-1] if pick == "latest" else pending[0]
        pending.clear()
        if m.accepts(last, f):
          last, target = f.counter, f.accel
    if (t - phase_ns) % OUT_PERIOD_NS == 0:
      out += max(-slew, min(slew, target - out))
      times.append(t)
      outs.append(out)
    t += step
  return times, outs


def dipped(times: Sequence[int], outs: Sequence[float], start: int, end: int, thresh: float = DIP_THRESH) -> bool:
  """Whether the output fell thresh below its value at start, within (start, end]"""
  j = bisect.bisect_right(times, start)
  k = bisect.bisect_right(times, end)
  if k <= j:
    return False
  base = outs[j - 1] if j > 0 else outs[j]
  return min(outs[j:k]) <= base - thresh


def predict(frames: Sequence[Frame], windows: Sequence[tuple[int, int]], m: Model, phases: int = PHASES,
            slew: float = SLEW, thresh: float = DIP_THRESH) -> list[float]:
  """P(dip) for each (start, end) window under model m, averaged over the unobservable phases. frames sorted"""
  if not windows:
    return []
  end = max(e for _, e in windows) + OUT_PERIOD_NS
  counts = [0] * len(windows)
  ph = m.phases(phases)
  for phase in ph:
    times, outs = run(frames, m, phase, slew, end)
    for w, (s, e) in enumerate(windows):
      counts[w] += dipped(times, outs, s, e, thresh)
  return [c / len(ph) for c in counts]


def predict_all(frames: Iterable[Frame], windows: Sequence[tuple[int, int]], models: Sequence[Model] = MODELS,
                phases: int = PHASES, slew: float = SLEW, thresh: float = DIP_THRESH) -> dict[str, list[float]]:
  ordered = sort_frames(frames)
  return {m.name: predict(ordered, windows, m, phases, slew, thresh) for m in models}


def log_likelihood(ps: Sequence[float], ys: Sequence[bool]) -> float:
  ll = 0.0
  for p, y in zip(ps, ys, strict=True):
    p = min(max(p, P_CLIP), 1 - P_CLIP)
    ll += math.log(p if y else 1 - p)
  return ll


def rank(predictions: dict[str, list[float]], ys: Sequence[bool]) -> list[tuple[str, float]]:
  """Models by log-likelihood of the observed dips, best first"""
  return sorted(((name, log_likelihood(ps, ys)) for name, ps in predictions.items()), key=lambda x: -x[1])


# ***** racing a live radar *****
# The radar keeps sending CRZ_INFO, so its emergency braking survives. Right after each radar frame the panda sends a
# copy with the next counter and an arbitrated accel; once the PCM reads that copy, the radar's own next frame repeats
# the counter and is dropped (the "differs" rule). Arbitration decides the copy's accel from the radar's and openpilot's.


def arbitrate_min(radar_accel: float, op_accel: float) -> float:
  """Always the more negative: openpilot can only ever brake harder than the radar, never less"""
  return min(radar_accel, op_accel)


def arbitrate_emergency(brake_threshold: float = -1.5) -> Callable[[float, float], float]:
  """openpilot's command passes through, except the radar is let through (the more negative wins) whenever it brakes
  harder than brake_threshold: ordinary cruise is openpilot's, hard radar braking is never weakened"""
  def arb(radar_accel: float, op_accel: float) -> float:
    return min(radar_accel, op_accel) if radar_accel < brake_threshold else op_accel
  return arb


def arbitrate_shadow() -> Callable[[float, float], float]:
  """The arbitration the car runs (opendbc radar_shadow.Arbiter): as arbitrate_emergency, with hysteresis on the
  switch and a command that starts from the radar's and never rises by more than its jerk limit per frame"""
  from opendbc.car.mazda.radar_shadow import Arbiter
  arbiter = None

  def arb(radar_accel: float, op_accel: float) -> float:
    nonlocal arbiter
    if arbiter is None:
      arbiter = Arbiter()
      arbiter.reset(radar_accel)
    return arbiter.update(radar_accel, op_accel)
  return arb


def radar_trace(duration_ns: int, accel, period_ns: int = OUT_PERIOD_NS, start_counter: int = 0,
                jitter_ns: int = 0, start_ns: int = 0) -> list[Frame]:
  """A stock-radar CRZ_INFO stream: a frame every period_ns (+/- jitter), counter rising, accel = accel(t) (a callable
  or a constant). jitter is deterministic from the frame index, so a trace is reproducible"""
  fn = accel if callable(accel) else (lambda _t: accel)
  frames, t, c, i = [], start_ns, start_counter % 16, 0
  while t < start_ns + duration_ns:
    frames.append(Frame(t, i, 0, c % 16, float(fn(t - start_ns)), True, "radar"))
    c += 1
    i += 1
    wob = ((i * 2654435761) % (2 * jitter_ns + 1)) - jitter_ns if jitter_ns else 0
    t += period_ns + wob
  return frames


def race_stream(radar: Sequence[Frame], op_accel, arb: Callable[[float, float], float],
                reaction_ns: int, jitter_ns: int = 0) -> list[Frame]:
  """The radar's frames plus, reaction_ns after each, a copy with its counter + 1 and the arbitrated accel"""
  op = op_accel if callable(op_accel) else (lambda _t: op_accel)
  out = list(radar)
  for k, rf in enumerate(radar):
    wob = ((k * 40503) % (2 * jitter_ns + 1)) - jitter_ns if jitter_ns else 0
    out.append(Frame(rf.t + reaction_ns + wob, rf.batch, 1, (rf.counter + 1) % 16,
                     arb(rf.accel, float(op(rf.t))), True, "op"))
  return sort_frames(out)


def _run_src(frames: Sequence[Frame], m: Model, phase_ns: int, slew: float, end_ns: int,
             out0: float = 0.0) -> tuple[list[int], list[float], list[str | None], list[float]]:
  """run(), but also the source ("op"/"radar") and the target accel that set the current output at each step"""
  sampled = BEHAVIORS[m.behavior]
  pick, period = sampled if sampled is not None else (None, 0)
  step = min(period, OUT_PERIOD_NS) if pick is not None else OUT_PERIOD_NS
  t = phase_ns + math.ceil((frames[0].t - phase_ns) / OUT_PERIOD_NS) * OUT_PERIOD_NS
  last: int | None = None
  target = out = out0
  src: str | None = None
  pending: list[Frame] = []
  times: list[int] = []
  outs: list[float] = []
  srcs: list[str | None] = []
  targets: list[float] = []
  i, n = 0, len(frames)
  while t <= end_ns:
    while i < n and frames[i].t <= t:
      f = frames[i]
      i += 1
      if pick is None:
        if m.accepts(last, f):
          last, target, src = f.counter, f.accel, f.source
      else:
        pending.append(f)
    if pick is not None and (t - phase_ns) % period == 0 and pending:
      f = pending[-1] if pick == "latest" else pending[0]
      pending.clear()
      if m.accepts(last, f):
        last, target, src = f.counter, f.accel, f.source
    if (t - phase_ns) % OUT_PERIOD_NS == 0:
      out += max(-slew, min(slew, target - out))
      times.append(t)
      outs.append(out)
      srcs.append(src)
      targets.append(target)
    t += step
  return times, outs, srcs, targets


@dataclass
class RaceResult:
  win_rate: float          # fraction of output steps whose command came from openpilot
  emergency_lag: float     # worst (raced out - radar-only out) while the radar COMMANDS emergency braking: extra braking
                           # delay at onset, because the raced car starts from openpilot's cruise accel. Bounded by how
                           # much more accel openpilot held than the radar; it is a transient, not a weaker final brake
  lag_at: int              # ns of that worst step (relative to the trace start), -1 if none
  emergency_steps: int     # output steps where the radar alone was commanding emergency braking
  reached_radar_brake: bool  # the raced output reached (within a step) the hardest braking the radar alone did
  max_raced_brake: float   # the hardest braking the raced output reached (most negative)


def simulate_race(radar: Sequence[Frame], op_accel, m: Model, reaction_ns: int,
                  arb: Callable[[float, float], float] | None = None, op_jitter_ns: int = 0,
                  emergency_level: float = -1.5, phases: int = PHASES, slew: float = SLEW) -> RaceResult:
  """Race the radar with counter+1 copies reaction_ns late and report, over the unobservable phases, how often
  openpilot owns the command, and whether the raced output ever brakes LESS than the radar alone would while the radar
  is commanding emergency braking (radar target <= emergency_level). Outside emergency openpilot is meant to differ, so
  that isn't counted. A positive emergency_underbrake is a real safety violation of the arbitration"""
  arb = arb or arbitrate_emergency()
  raced = race_stream(radar, op_accel, arb, reaction_ns, op_jitter_ns)
  end = raced[-1].t + 15 * OUT_PERIOD_NS
  start = radar[0].t
  op_steps = total = emergency = 0
  worst = 0.0
  worst_at = -1
  min_out = 0.0
  radar_min = 0.0
  for phase in m.phases(phases):
    _, r_out, _, r_tgt = _run_src(radar, m, phase, slew, end)            # radar alone
    r_times, o_out, o_src, _ = _run_src(raced, m, phase, slew, end)      # raced
    radar_min = min(radar_min, min(r_out, default=0.0))
    for rt, ro, rtg, oo, os in zip(r_times, r_out, r_tgt, o_out, o_src, strict=True):
      total += 1
      op_steps += os == "op"
      min_out = min(min_out, oo)
      if rtg <= emergency_level:  # the radar is commanding emergency braking right now
        emergency += 1
        if oo - ro > worst:
          worst, worst_at = oo - ro, rt - start
  reached = min_out <= radar_min + slew + 1e-9  # the raced output got within a step of the radar's hardest braking
  return RaceResult(op_steps / total if total else 0.0, worst, worst_at, emergency, reached, min_out)


def _demo() -> None:
  # a radar cruising near 0 with a 1 s hard brake to -3.0 in the middle; openpilot wants a mild +0.3 cruise
  dur = 10 * 1_000_000_000
  def radar_accel(t):
    return -3.0 if 4_000_000_000 <= t < 5_000_000_000 else -0.05
  radar = radar_trace(dur, radar_accel, jitter_ns=2_000_000)
  m = model("latest10+differs")
  print(f"model {m.name}, radar 50 Hz with a 1 s brake to -3.0, openpilot wants +0.3, the car's arbitration (radar_shadow)")
  print(f"{'reaction':>12} {'op wins':>9} {'onset lag':>10} {'full brake':>11} {'hardest brake':>14}")
  for label, rxn in (("panda 0.5 ms", 500_000), ("python 3 ms", 3_000_000), ("python 8 ms", 8_000_000),
                     ("python 12 ms", 12_000_000), ("python 16 ms", 16_000_000)):
    r = simulate_race(radar, 0.3, m, rxn, arb=arbitrate_shadow(), op_jitter_ns=200_000)
    print(f"{label:>12} {r.win_rate:>8.0%} {r.emergency_lag:>9.3f} {str(r.reached_radar_brake):>11} {r.max_raced_brake:>13.2f}")
  print("onset lag: extra braking delay at the brake's start, from openpilot's cruise accel (m/s^2), a transient")
  print("full brake: the raced output still reached the radar's hardest braking")


if __name__ == "__main__":
  _demo()
