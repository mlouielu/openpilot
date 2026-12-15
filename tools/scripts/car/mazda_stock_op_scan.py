#!/usr/bin/env python3
"""Whose command the Mazda's PCM followed in stock+OP, from a drive's log.

In stock+OP (opendbc radar_shadow.py) the stock radar keeps sending CRZ_INFO and openpilot sends a copy behind each
frame with the counter one further and its own ACCEL_CMD. The PCM acts on one of the two per 20 ms cycle, and its own
CRZ_EVENTS.ACCEL_REQUEST follows the ACCEL_CMD it acted on (reports/mazda-pcm-crz-info.md). So each ACCEL_REQUEST
sample is compared with the copies and the radar's commands of the last MATCH_CYCLES cycles, as the car does live
(radar_shadow.Ownership): within MATCH_TOL of a copy and of no radar command it followed openpilot, the other way round
the radar, and when it fits both or neither it tells nothing. Samples at a standstill are left out: the PCM's request
is rate limited there and follows neither closely.

The panda echoes every frame it sends with src 128, so the copies are in the 'can' log next to the radar's frames,
with the time they went out. Only bus 0 is read.

  tools/scripts/car/mazda_stock_op_scan.py --route <route, or a local route/segment path or rlog file>
  ... --trace 300 312    also one row per 0.5 s between those seconds: speed, both commands, and the PCM's request
"""
import argparse
import bisect
import glob
import os
import re
from dataclasses import dataclass, field

CRZ_INFO, CRZ_EVENTS = 0x21B, 0x21F
PT_BUS = 0
PANDA_ECHO = 128         # src of a frame the panda sent on bus 0

MATCH_TOL = 0.01         # m/s^2 between ACCEL_REQUEST and the command it follows (radar_shadow.MATCH_TOL)
MATCH_CYCLES = 5         # radar frames back a sample may be answering (radar_shadow.MATCH_CYCLES)
MATCH_AGE_NS = 120_000_000
PERIOD_GAP_NS = 200_000_000  # no copy for this long ends a stock+OP period
KINDS = ("op", "radar", "both", "neither")


def crz_info_accel(dat: bytes) -> float:
  """CRZ_INFO.ACCEL_CMD, 13 bits from bit 17, 1/1024 m/s^2 offset -4"""
  return (((dat[2] & 0x03) << 11) | (dat[3] << 3) | (dat[4] >> 5)) / 1024 - 4


def crz_events_accel(dat: bytes) -> float:
  """CRZ_EVENTS.ACCEL_REQUEST, 13 bits from bit 32, 0.0009768 m/s^2 offset -4"""
  return (((dat[4] & 0x01) << 12) | (dat[5] << 4) | (dat[6] >> 4)) * 0.0009768 - 4


@dataclass
class Log:
  radar: list[tuple[int, float, int]] = field(default_factory=list)     # (ns, ACCEL_CMD, counter), the radar's CRZ_INFO
  copies: list[tuple[int, float, int]] = field(default_factory=list)    # the same of openpilot's, as they went out
  requests: list[tuple[int, float]] = field(default_factory=list)       # (ns, ACCEL_REQUEST)
  states: list[tuple[int, float, bool, bool, bool]] = field(default_factory=list)  # (ns, vEgo, standstill, gas, brake)

  def frame(self, nanos: int, addr: int, src: int, dat: bytes) -> None:
    if addr == CRZ_INFO and len(dat) == 8 and src in (PT_BUS, PANDA_ECHO + PT_BUS):
      (self.copies if src >= PANDA_ECHO else self.radar).append((nanos, crz_info_accel(dat), dat[6] & 0x0F))
    elif addr == CRZ_EVENTS and len(dat) == 8 and src == PT_BUS:
      self.requests.append((nanos, crz_events_accel(dat)))

  def state_at(self, nanos: int) -> tuple[int, float, bool, bool, bool] | None:
    i = bisect.bisect_right(self.states, nanos, key=lambda s: s[0]) - 1
    return self.states[i] if i >= 0 else None


def local_rlogs(route: str) -> list[str] | None:
  """The rlog files of a local route, sorted by segment number, or None when it isn't a local path: a single rlog
  file, a segment or route directory, or a route prefix whose segment dirs sit beside it (<prefix>--0/, --1/, ...)"""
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


def collect(msgs) -> Log:
  """A Log from logreader messages"""
  log = Log()
  for msg in msgs:
    kind = msg.which()
    if kind == "can":
      for c in msg.can:
        log.frame(msg.logMonoTime, c.address, c.src, bytes(c.dat))
    elif kind == "carState":
      cs = msg.carState
      log.states.append((msg.logMonoTime, cs.vEgo, cs.standstill, cs.gasPressed, cs.brakePressed))
  return log


def verdicts(log: Log) -> list[tuple[int, str]]:
  """(ns, one of KINDS) for each ACCEL_REQUEST sample with a copy and a radar frame before it, while moving"""
  copy_t, radar_t = [c[0] for c in log.copies], [r[0] for r in log.radar]
  out = []
  for t, req in log.requests:
    i, j = bisect.bisect_right(copy_t, t), bisect.bisect_right(radar_t, t)
    copies = [a for ct, a, _ in log.copies[max(i - MATCH_CYCLES, 0):i] if t - ct < MATCH_AGE_NS]
    radars = [a for rt, a, _ in log.radar[max(j - MATCH_CYCLES, 0):j] if t - rt < MATCH_AGE_NS]
    state = log.state_at(t)
    if not copies or not radars or (state is not None and state[2]):
      continue
    op = min(abs(req - a) for a in copies) <= MATCH_TOL
    radar = min(abs(req - a) for a in radars) <= MATCH_TOL
    out.append((t, "both" if op and radar else "op" if op else "radar" if radar else "neither"))
  return out


def tally(verd: list[tuple[int, str]], start: int, end: int) -> tuple[dict[str, int], float | None]:
  """The count of each kind from start to end, and openpilot's share of the samples that tell the two apart"""
  times = [v[0] for v in verd]
  n = dict.fromkeys(KINDS, 0)
  for _, kind in verd[bisect.bisect_left(times, start):bisect.bisect_right(times, end)]:
    n[kind] += 1
  told = n["op"] + n["radar"]
  return n, (n["op"] / told if told else None)


def periods(log: Log) -> list[tuple[int, int]]:
  """(first, last copy's ns) of each run of copies sent beside a live radar"""
  radar_t = [r[0] for r in log.radar]
  out: list[list[int]] = []
  for t, _, _ in log.copies:
    j = bisect.bisect_right(radar_t, t) - 1
    if j < 0 or t - radar_t[j] > MATCH_AGE_NS:
      continue  # openpilot's own frames with the radar silenced
    if out and t - out[-1][1] <= PERIOD_GAP_NS:
      out[-1][1] = t
    else:
      out.append([t, t])
  return [(a, b) for a, b in out]


def counter_ahead(log: Log) -> tuple[int, int]:
  """How many of the copies carried the latest radar frame's counter + 1 when they went out, and of how many"""
  radar_t = [r[0] for r in log.radar]
  ok = total = 0
  for t, _, counter in log.copies:
    j = bisect.bisect_right(radar_t, t) - 1
    if j < 0 or t - radar_t[j] > MATCH_AGE_NS:
      continue
    total += 1
    ok += (log.radar[j][2] + 1) % 16 == counter
  return ok, total


def _pct(share: float | None) -> str:
  return "   ?" if share is None else f"{100 * share:3.0f}%"


def report(log: Log, trace: tuple[float, float] | None = None) -> None:
  spans = periods(log)
  if not spans:
    print("no copies beside a live radar: stock+OP never sent")
    return
  t0 = min(x[0][0] for x in (log.radar, log.requests, log.states) if x)

  def sec(t: int) -> float:
    return (t - t0) / 1e9

  verd = verdicts(log)
  n, share = tally(verd, 0, verd[-1][0] if verd else 0)
  ok, total = counter_ahead(log)
  print(f"{total} copies in {len(spans)} periods, {sum(b - a for a, b in spans) / 1e9:.0f} s of stock+OP")
  print(f"the PCM followed openpilot in {_pct(share).strip()} of the moving samples that tell the two apart")
  print(f"  (op {n['op']}, radar {n['radar']}, both {n['both']}, neither {n['neither']})")
  print(f"copies with the latest radar frame's counter + 1 as they went out: {100 * ok / total:.1f}%")
  print("\n  start     end   m/s at start, end   PCM op   op/radar/both/neither   ended with")
  for a, b in spans:
    n, share = tally(verd, a, b)
    s0, s1 = log.state_at(a), log.state_at(b + 50_000_000)
    v0, v1 = (f"{s[1]:5.1f}" if s else "    ?" for s in (s0, s1))
    ended = "the brake" if s1 and s1[4] else "the gas" if s1 and s1[3] else "a stop" if s1 and s1[2] else ""
    counts = f"{n['op']}/{n['radar']}/{n['both']}/{n['neither']}"
    print(f"{sec(a):7.1f} {sec(b):7.1f}   {v0}  {v1}         {_pct(share)}   {counts:<23} {ended}")

  if trace is None:
    return

  def last(rows, t):
    i = bisect.bisect_right(rows, t, key=lambda r: r[0]) - 1
    return rows[i] if i >= 0 and t - rows[i][0] < MATCH_AGE_NS else None

  def num(row) -> str:
    return "    --" if row is None else f"{row[1]:6.2f}"

  print("\n      t    m/s    copy   radar  request   op/radar/both/neither in the 0.5 s before")
  t = t0 + round(trace[0] * 1e9)
  while t <= t0 + round(trace[1] * 1e9):
    n, _ = tally(verd, t - 500_000_000, t)
    counts = f"{n['op']}/{n['radar']}/{n['both']}/{n['neither']}"
    print(f"{sec(t):7.1f} {num(log.state_at(t))}  {num(last(log.copies, t))}  {num(last(log.radar, t))}   {num(last(log.requests, t))}   {counts}")
    t += 500_000_000


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--route", required=True, help="logreader route, or a local route/segment path or rlog file")
  parser.add_argument("--trace", nargs=2, type=float, metavar=("START", "END"), help="seconds into the drive to print row by row")
  args = parser.parse_args()
  from openpilot.tools.lib.logreader import LogReader
  files = local_rlogs(args.route)
  report(collect(LogReader(files if files else args.route, lazy=True)), tuple(args.trace) if args.trace else None)


if __name__ == "__main__":
  main()
