"""A twin of the Mazda PCM's CRZ_INFO check: which frames it acts on, and how CRZ_EVENTS.ACCEL_REQUEST follows.

Fitted to the acceptance probe (opendbc acceptance_probe.py, scored by mazda_acceptance_scan.py), then usable offline to
try race strategies against a live radar before anything runs on the road: feed it the frames the PCM would see (ours
and the radar's, with their timing) and it predicts what ACCEL_REQUEST does.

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
