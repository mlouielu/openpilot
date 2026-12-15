#!/usr/bin/env python3
"""Score an acceptance-probe route offline (opendbc acceptance_probe.py) and fit the PCM twin to it (mazda_pcm_twin.py).

While the probe runs, openpilot owns the radar, holds the car stopped and sends every CRZ_INFO (0x21B) on bus 0, every
control frame. Each test is a gap of baseline frames (0.0 m/s^2) ending in a tag, then the test's frames:
  - the tag sends -(i + 1) / 1024 m/s^2, i the index into acceptance_probe.TESTS; its counter is L, the last accepted
  - step+d: L+d held as 4 copies of a -0.3 dip (step+1 is the positive control, step+0 the repeat)
  - checksum: step+1 with a wrong checksum
  - pairs: a dip and a baseline frame in one control frame (back to back) or 10 ms apart, with the same counter or the
    next two, then held
The PCM reports what it acts on in CRZ_EVENTS (0x21F) ACCEL_REQUEST, rate-limited at a stop (~0.08 m/s^2 per 20 ms), so
each test is judged by whether ACCEL_REQUEST dipped DIP_THRESH below its baseline within 250 ms of the test's first frame.
CRZ_EVENTS.ACCEL_CMD is only a coarse copy of ACCEL_REQUEST, not an echo of our command.

The twin then replays every CRZ_INFO the PCM received (ours, and the stock radar's if it talked) under each candidate
model, a counter rule times a processing behavior, and ranks the models by how well they predict the observed dips.
The panda echoes every frame it sends (src 128); for the pairs those echoes confirm the order the two frames went out.
Tests are named by acceptance_probe.py, which is loaded from the opendbc checkout next to this script: one definition.

Logs from the earlier probe designs (the staircase, or the marked frame without tags) are not scoreable by this version.

The injected frames carry odd counters and wrong checksums on purpose, which opendbc's CANParser would drop, so this
decodes the raw bytes. Input is a raw CAN dump (one line "<nanos> <kind> <addr> <bus> <src> <hex>") or, with --route, a
logreader route or a local route path:

  python3 mazda_acceptance_scan.py drive.txt
  python3 mazda_acceptance_scan.py --route "<route>|<seg>"
  python3 mazda_acceptance_scan.py --route /tmp/c5/tmp/c4/0000004a--c788cbc7e8
"""
import argparse
import bisect
import glob
import importlib.util
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

try:
  from tools.scripts.car.mazda_pcm_twin import Frame, predict_all, rank
except ImportError:
  from mazda_pcm_twin import Frame, predict_all, rank

CRZ_INFO = 0x21B
CRZ_EVENTS = 0x21F
TX_ECHO_BUS = 128  # the panda's echo of a frame it sent on bus 0
WINDOW_NS = 250_000_000  # judge a test this long after its first frame (~12 CRZ_EVENTS samples)
PAIR_ECHO_NS = 100_000_000  # look this long after a pair's first frame for its echoes
GAP_RAW = 4096  # ACCEL_CMD raw for 0.0 m/s^2: 1/1024 m/s^2 per bit, offset -4 m/s^2
PROBE_PATH = Path(__file__).resolve().parents[3] / "opendbc_repo" / "opendbc" / "car" / "mazda" / "acceptance_probe.py"


def load_probe(path: Path = PROBE_PATH):
  """acceptance_probe.py by path: it is pure, and the opendbc package import pulls in capnp"""
  spec = importlib.util.spec_from_file_location("mazda_acceptance_probe", path)
  mod = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = mod
  spec.loader.exec_module(mod)
  return mod


ap = load_probe()


def accel_raw(accel: float) -> int:
  return round((accel + 4.0) * 1024)


def moto_be(dat: bytes, start_bit: int, length: int) -> int:
  """Big-endian (Motorola, @0) extraction; reproduces this DBC's CRZ_INFO ACCEL_CMD/CTR/CHKSUM slices."""
  byte, bit = start_bit // 8, start_bit % 8
  val, left = 0, length
  while left > 0:
    take = min(bit + 1, left)
    chunk = (dat[byte] & ((1 << (bit + 1)) - 1)) >> (bit + 1 - take)
    val = (val << take) | chunk
    left -= take
    byte += 1
    bit = 7
  return val


def signed(v: int, bits: int) -> int:
  return v - (1 << bits) if v & (1 << (bits - 1)) else v


def crz_info_inverted_sum(dat: bytes) -> int:
  # inline copy of mazdacan.crz_info_inverted_sum (STOPPING and RESUME_UNLATCHING left out of the sum)
  return 0xFF - ((sum(dat[:7]) - (dat[5] & 0x04) - (dat[6] & 0x40)) & 0xFF)


def decode_crz_info(dat: bytes) -> dict:
  raw = moto_be(dat, 17, 13)
  return {
    "counter": dat[6] & 0x0F,
    "raw": raw,
    "accel": round(raw / 1024.0 - 4.0, 4),
    "engaged": bool(dat[4] & 0x02),
    "chk_ok": dat[7] == crz_info_inverted_sum(dat),
  }


def decode_crz_events(dat: bytes) -> dict:
  return {
    "accel_request": round(moto_be(dat, 32, 13) * 0.0009768009768 - 4.0, 4),
    "accel_cmd": signed(moto_be(dat, 46, 8), 8),  # a coarse copy of accel_request, not an echo of our command
    "accel_cmd_low_res": signed(moto_be(dat, 29, 8), 8),
    "ctr": dat[6] & 0x0F,
  }


def read_dump(path: str):
  """Yield (kind, nanos, addr, bus, dat) from a raw CAN text dump ("<nanos> <kind> <addr> <bus> <src> <hex>")."""
  with open(path) as f:
    for line in f:
      p = line.split()
      if len(p) >= 6 and p[1] in ("can", "sendcan"):
        try:
          yield p[1], int(p[0]), int(p[2], 16), int(p[3]), bytes.fromhex(p[5])
        except ValueError:
          continue


def local_rlogs(route: str):
  """The rlog files for a local --route, sorted by segment number, or None when it isn't a local path.

  Accepts a single rlog file, a segment or route directory, or a route prefix whose segment dirs sit beside it
  (e.g. /tmp/.../0000004a--c788cbc7e8 with 0000004a--c788cbc7e8--0/, --1/, ... each holding rlog[.bz2|.zst])."""
  if os.path.isfile(route):
    return [route]
  pats = [f"{route}--*/rlog*", os.path.join(route, "rlog*"), os.path.join(route, "*", "rlog*")]
  files = {f for p in pats for f in glob.glob(p) if os.path.isfile(f)}
  if not files:
    return None

  def seg_num(f: str) -> int:
    m = re.search(r"--(\d+)(?:/|$)", os.path.dirname(f) or f)
    return int(m.group(1)) if m else 0

  return sorted(files, key=lambda f: (seg_num(f), f))


def read_route(msgs):
  """Yield (kind, nanos, addr, bus, dat) from logreader messages (openpilot logs its own sends as 'sendcan')."""
  for msg in msgs:
    kind = msg.which()
    if kind in ("can", "sendcan"):
      for c in getattr(msg, kind):
        yield kind, msg.logMonoTime, c.address, c.src, bytes(c.dat)


@dataclass(frozen=True)
class Sent:
  """A CRZ_INFO frame on bus 0. Frames of one sendcan msg share a batch and went out back to back, in `order`"""
  t: int
  batch: int
  order: int
  counter: int
  raw: int
  chk_ok: bool

  @property
  def accel(self) -> float:
    return self.raw / 1024.0 - 4.0

  @property
  def key(self) -> tuple[int, int, bool]:
    return self.counter, self.raw, self.chk_ok


@dataclass
class Log:
  sent: list[Sent]                 # openpilot's CRZ_INFO on bus 0, in send order
  radar: list[Sent]                # the stock radar's own CRZ_INFO on bus 0, if it talked
  echoes: list[tuple[int, float]]  # (t, ACCEL_REQUEST)
  tx: list[Sent]                   # the panda's echoes of the CRZ_INFO it sent on bus 0, in the order they went out


def collect(frames) -> Log:
  """openpilot's CRZ_INFO come from sendcan (or 'can' bus 0 in a bus dump without sends), the radar's from 'can' bus 0,
  the PCM's CRZ_EVENTS from 'can' bus 0 and the panda's echoes from 'can' bus 128"""
  sent, rx0, tx, echoes = [], [], [], []
  batch, order, last_t = -1, 0, None
  for kind, nanos, addr, bus, dat in frames:
    if len(dat) != 8:
      continue
    if addr == CRZ_INFO:
      d = decode_crz_info(dat)
      if kind == "sendcan" and bus == 0:
        if nanos != last_t:
          batch, order, last_t = batch + 1, 0, nanos
        sent.append(Sent(nanos, batch, order, d["counter"], d["raw"], d["chk_ok"]))
        order += 1
      elif kind == "can" and bus == 0:
        rx0.append(Sent(nanos, -1, 0, d["counter"], d["raw"], d["chk_ok"]))
      elif kind == "can" and bus == TX_ECHO_BUS:
        tx.append(Sent(nanos, -1, 0, d["counter"], d["raw"], d["chk_ok"]))
    elif addr == CRZ_EVENTS and kind == "can" and bus == 0:
      echoes.append((nanos, decode_crz_events(dat)["accel_request"]))

  if not sent:
    # a bus dump without openpilot's sends: what's on bus 0 is all there is
    sent, rx0 = [Sent(f.t, i, 0, f.counter, f.raw, f.chk_ok) for i, f in enumerate(rx0)], []
  base = (sent[-1].batch + 1) if sent else 0
  radar = [Sent(f.t, base + i, 0, f.counter, f.raw, f.chk_ok) for i, f in enumerate(rx0)]
  sent.sort(key=lambda s: (s.t, s.batch, s.order))
  radar.sort(key=lambda s: s.t)
  tx.sort(key=lambda s: s.t)
  echoes.sort()
  return Log(sent, radar, echoes, tx)


# ***** the tests in the log *****

@dataclass
class Occurrence:
  index: int              # into ap.TESTS
  name: str
  last: int               # L, the tag's counter
  t_tag: int
  t_start: int | None     # the test's first frame
  complete: bool          # every frame of the test went out
  frames: list[Sent] = field(default_factory=list)
  observed: str = "cut"   # "dip", "flat", "no echo" or "cut"
  baseline: float | None = None
  minimum: float | None = None
  tx_check: str = ""      # pairs: "ok", "order", "split" or "missing"

  @property
  def judged(self) -> bool:
    return self.observed in ("dip", "flat")


def _batches(sent: list[Sent]) -> list[tuple[int, list[Sent]]]:
  out: list[tuple[int, list[Sent]]] = []
  for s in sent:
    if out and out[-1][1][0].batch == s.batch:
      out[-1][1].append(s)
    else:
      out.append((s.t, [s]))
  return out


def tag_index(s: Sent) -> int | None:
  i = GAP_RAW - s.raw - 1
  return i if s.chk_ok and 0 <= i < len(ap.TESTS) else None


def find_tests(sent: list[Sent]) -> list[Occurrence]:
  """Every probe test in the log: a tag right after a gap frame one counter behind, then frames matching the test.
  A stop-hold frame (raw 4095) looks like the first tag, so a candidate only counts if its test's first slot follows"""
  batches = _batches(sent)
  out = []
  for bi in range(1, len(batches)):
    t_tag, fs = batches[bi]
    i = tag_index(fs[0]) if len(fs) == 1 else None
    if i is None:
      continue
    tag = fs[0]
    prev = batches[bi - 1][1]
    if not (len(prev) == 1 and prev[0].raw == GAP_RAW and prev[0].chk_ok and prev[0].counter == (tag.counter - 1) % 16):
      continue
    name, slots = ap.TESTS[i]
    expect = [[((tag.counter + o) % 16, accel_raw(a), not bad) for o, a, bad in slot] for slot in slots if slot]
    got = batches[bi + 1:bi + 1 + len(expect)]
    matched = 0
    for want, (_, bfs) in zip(expect, got, strict=False):
      if [s.key for s in bfs] != want:
        break
      matched += 1
    if matched == 0:
      continue
    frames = [s for _, bfs in got[:matched] for s in bfs]
    out.append(Occurrence(i, name, tag.counter, t_tag, got[0][0], matched == len(expect), frames))
  return out


def judge(occ: Occurrence, echoes: list[tuple[int, float]], thresh: float = ap.DIP_THRESH) -> None:
  """Observed verdict: did ACCEL_REQUEST dip thresh below its value at the test's first frame within WINDOW_NS"""
  if not occ.complete:
    occ.observed = "cut"
    return
  times = [t for t, _ in echoes]
  j = bisect.bisect_right(times, occ.t_start)
  k = bisect.bisect_right(times, occ.t_start + WINDOW_NS)
  if j == 0 or k <= j:
    occ.observed = "no echo"
    return
  occ.baseline = echoes[j - 1][1]
  occ.minimum = min(a for _, a in echoes[j:k])
  occ.observed = "dip" if occ.minimum <= occ.baseline - thresh else "flat"


def check_pair_order(occ: Occurrence, tx: list[Sent]) -> None:
  """For a pair: did the panda's echoes show its two frames going out in send order (and, sent in one control frame,
  with nothing between them)"""
  slots = ap.TESTS[occ.index][1]
  firsts = [f for slot in slots[:2] for f in slot][:2]
  a, b = (((occ.last + o) % 16, accel_raw(acc), not bad) for o, acc, bad in firsts)
  same_batch = len(slots[0]) == 2
  times = [s.t for s in tx]
  lo = bisect.bisect_left(times, occ.t_start)
  hi = bisect.bisect_right(times, occ.t_start + PAIR_ECHO_NS)
  window = [s.key for s in tx[lo:hi]]
  ia = next((n for n, key in enumerate(window) if key == a), None)
  ib = next((n for n, key in enumerate(window) if key == b and (ia is None or n > ia)), None)
  if ia is None or ib is None:
    first_b = next((n for n, key in enumerate(window) if key == b), None)
    occ.tx_check = "order" if (first_b is not None and ia is not None and first_b < ia) else "missing"
  elif same_batch and ib != ia + 1:
    occ.tx_check = "split"
  else:
    occ.tx_check = "ok"


def is_pair(name: str) -> bool:
  return name.startswith(("same ", "diff "))


@dataclass
class Result:
  log: Log
  occurrences: list[Occurrence]
  predictions: dict[str, list[float]]  # model -> P(dip) per judged occurrence, in order
  ranking: list[tuple[str, float]]     # (model, log-likelihood), best first


def analyze(log: Log) -> Result:
  occs = find_tests(log.sent)
  for o in occs:
    judge(o, log.echoes)
    if o.complete and is_pair(o.name):
      check_pair_order(o, log.tx)
  judged = [o for o in occs if o.judged]
  frames = [Frame(s.t, s.batch, s.order, s.counter, s.accel, s.chk_ok, "op") for s in log.sent]
  frames += [Frame(s.t, s.batch, s.order, s.counter, s.accel, s.chk_ok, "radar") for s in log.radar]
  windows = [(o.t_start, o.t_start + WINDOW_NS) for o in judged]
  predictions = predict_all(frames, windows, thresh=ap.DIP_THRESH) if judged else {}
  ranking = rank(predictions, [o.observed == "dip" for o in judged]) if judged else []
  return Result(log, occs, predictions, ranking)


# ***** the report *****

RULE_MEANING = {
  "differs": "a frame is dropped only when its counter repeats the last accepted one",
  "e2e1": "only a counter exactly one past the last accepted is taken (strict +1)",
  "e2e7": "a counter 1 to 7 past the last accepted is taken; a repeat or a step back is dropped",
}
BEHAVIOR_MEANING = {
  "event": "every frame is checked as it arrives, so a later frame repeating the counter is dropped even within one PCM "
           "cycle: a race copy carrying last+1 wins if it lands after the radar's frame and before the radar's next",
  "latest": "only the last frame before each PCM tick counts: a race copy has to be the last frame before every tick",
  "first": "only the first frame after each PCM tick counts: a race copy has to reach the PCM before the radar's frame "
           "in every tick",
}


def _step_label(name: str) -> str | None:
  m = re.fullmatch(r"step([+-]\d+)", name)
  return m.group(1) if m else None


def report(res: Result) -> None:
  log, occs = res.log, res.occurrences
  print(f"bus 0: {len(log.sent)} CRZ_INFO sent, {len(log.radar)} from the radar, {len(log.echoes)} CRZ_EVENTS, "
        f"{len(log.tx)} panda echoes")
  judged = [o for o in occs if o.judged]
  print(f"probe tests: {len(occs)} found, {len(judged)} judged, {sum(o.observed == 'cut' for o in occs)} cut, "
        f"{sum(o.observed == 'no echo' for o in occs)} without echo")
  if not occs:
    print("no probe tests found (did the probe run while owned and stopped, on this probe version?)")
    return

  by_name: dict[str, list[Occurrence]] = {}
  for o in occs:
    by_name.setdefault(o.name, []).append(o)
  print(f"\n  {'test':<18} {'judged':>6} {'dipped':>6} {'cut':>4} {'rate':>5}")
  for name in ap.TEST_NAMES:
    os_ = by_name.get(name, [])
    j = [o for o in os_ if o.judged]
    dips = sum(o.observed == "dip" for o in j)
    rate = f"{dips / len(j):.2f}" if j else "  -"
    print(f"  {name:<18} {len(j):>6} {dips:>6} {sum(o.observed == 'cut' for o in os_):>4} {rate:>5}")

  steps = sorted((int(lbl), name) for name in ap.TEST_NAMES if (lbl := _step_label(name)) is not None)
  marks = []
  for d, name in steps:
    j = [o for o in by_name.get(name, []) if o.judged]
    marks.append("?" if not j else "+" if sum(o.observed == "dip" for o in j) * 2 >= len(j) else ".")
  print("\nstep sweep, L+d (+ mostly dipped, . mostly flat, ? none judged):")
  print("  " + " ".join(f"{d:+d}".rjust(3) for d, _ in steps))
  print("  " + " ".join(m.rjust(3) for m in marks))

  pairs = [o for o in occs if o.tx_check]
  if pairs:
    counts = {k: sum(o.tx_check == k for o in pairs) for k in ("ok", "order", "split", "missing")}
    print("\npair send order, from the panda's echoes: " + ", ".join(f"{k} {v}" for k, v in counts.items()))
    if counts["order"] or counts["split"]:
      print("  !! some pairs did not go out as sent: those tests don't test what their name says")

  control = [o for o in by_name.get("step+1", []) if o.judged]
  if not control:
    print("\n!! the control (step+1) was never judged: nothing here can be trusted yet")
  elif any(o.observed != "dip" for o in control):
    print(f"\n!! the control (step+1) dipped only {sum(o.observed == 'dip' for o in control)} of {len(control)} times: "
          "the read is unreliable, and so is everything below")
  else:
    print(f"\ncontrol (step+1) dipped every time ({len(control)}): the read works")

  if not res.ranking:
    return
  print(f"\ntwin model ranking, log-likelihood of the {len(judged)} judged tests (higher is better):")
  for n, (model, ll) in enumerate(res.ranking[:5], 1):
    print(f"  {n}. {model:<18} {ll:9.2f}")
  top = [m for m, _ in res.ranking[:3]]
  print("\nobserved dip rate vs the twin's P(dip), top models:")
  print(f"  {'test':<18} {'obs':>5} " + " ".join(f"{m:>16}" for m in top))
  index = {id(o): n for n, o in enumerate(judged)}
  for name in ap.TEST_NAMES:
    j = [o for o in by_name.get(name, []) if o.judged]
    if not j:
      continue
    obs = sum(o.observed == "dip" for o in j) / len(j)
    preds = [sum(res.predictions[m][index[id(o)]] for o in j) / len(j) for m in top]
    print(f"  {name:<18} {obs:5.2f} " + " ".join(f"{p:16.2f}" for p in preds))

  best, ll = res.ranking[0]
  behavior, rule = best.split("+")
  margin = ll - res.ranking[1][1] if len(res.ranking) > 1 else float("inf")
  print(f"\nbest fit: {best} (ahead of the next by {margin:.1f} log-likelihood"
        f"{', not decisive: run more rounds' if margin < 2 else ''})")
  print(f"  rule: {RULE_MEANING[rule]}")
  print(f"  behavior: {BEHAVIOR_MEANING[re.sub(r'[0-9]+$', '', behavior)]}"
        + (f" (tick {re.search(r'[0-9]+$', behavior).group()} ms)" if behavior != "event" else ""))


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("log", nargs="?", help="raw CAN text dump")
  parser.add_argument("--route", help="logreader route, or a local route/segment path or rlog file, instead of a dump")
  args = parser.parse_args()
  if not args.log and not args.route:
    parser.error("give a dump path or --route")
  if args.route:
    from openpilot.tools.lib.logreader import LogReader
    files = local_rlogs(args.route)
    frames = read_route(LogReader(files if files else args.route, lazy=True))
  else:
    frames = read_dump(args.log)
  log = collect(frames)
  if not log.sent:
    print("no CRZ_INFO on bus 0 (did the probe run while owned?)")
    return 1
  report(analyze(log))
  return 0


if __name__ == "__main__":
  sys.exit(main())
