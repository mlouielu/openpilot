#!/usr/bin/env python3
"""Score an acceptance-probe route offline (opendbc acceptance_probe.py).

While the probe runs, openpilot owns the radar and holds the car stopped. Every probe CRZ_INFO (0x21B) frame on bus 0
sends GAP_ACCEL (0.0) except the frame under test, which sends DIP_ACCEL (-0.3) as HOLD_FRAMES identical copies (same
counter, payload and checksum validity). What the frame under test carries is set by the test: a counter one ahead
(the positive control), a wrong checksum, a reappearing lower counter, a repeat, a reappearance three back, or a skip.

The PCM reports what it acts on in CRZ_EVENTS (0x21F) ACCEL_REQUEST, the accel it forwards to the DSC. At a stop that
is rate-limited (~0.08 m/s^2 per 20 ms, ~4 m/s^3) and updates every other 50 Hz row, so no per-frame value ever
matches row for row. An accepted marked frame drives the PCM's target to -0.3 for ~80 ms and ACCEL_REQUEST dips
~0.24-0.3 below its 0.0 baseline; a rejected one leaves the PCM state unchanged, its identical copies are rejected
too, and ACCEL_REQUEST stays flat. So each marked run is judged by that dip. CRZ_EVENTS.ACCEL_CMD is only a coarse copy
of ACCEL_REQUEST (~1/128 m/s^2 per bit), not an independent echo, and is printed for reference only.

Logs from the earlier staircase design (a distinct -0.1 rung per frame) are not scoreable by this version.

The injected frames carry bad counters and checksums on purpose, which opendbc's CANParser would drop, so this
decodes the raw bytes directly. Input is a raw CAN dump (one line "<nanos> <kind> <addr> <bus> <src> <hex>", as
tools/lib dumps) or, with --route, a logreader route or a local route path.

  python3 mazda_acceptance_scan.py drive.txt
  python3 mazda_acceptance_scan.py --route "<route>|<seg>"
  python3 mazda_acceptance_scan.py --route /tmp/c5/tmp/c4/0000004a--c788cbc7e8
"""
import argparse
import glob
import os
import re
import sys

CRZ_INFO = 0x21B
CRZ_EVENTS = 0x21F

# keep in sync with opendbc acceptance_probe.py
GAP_ACCEL = 0.0    # m/s^2, every probe frame but the one under test
DIP_ACCEL = -0.3   # m/s^2, the frame under test: a gentle braking dip
HOLD_FRAMES = 4    # identical copies of the frame under test
GAP_FRAMES = 25    # clean monotonic frames before each test
# test name by (marked counter - counter of the frame right before the marked run) % 16; checksum shares 1
TESTS = ("control", "checksum", "reappear", "repeat", "window", "skip")
DELTA_TESTS = {1: "control", 15: "reappear", 0: "repeat", 14: "window", 2: "skip"}

ACCEL_TOL = 0.02          # m/s^2 a decoded frame may stray from GAP_ACCEL / DIP_ACCEL (packing is 1/1024 m/s^2)
DIP_THRESH = 0.1          # m/s^2 ACCEL_REQUEST must drop below its baseline to count as accepted
VERDICT_WINDOW_NS = 250_000_000  # look this long after the marked run starts (~12 CRZ_EVENTS samples)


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
  return {
    "counter": dat[6] & 0x0F,
    "accel": round(moto_be(dat, 17, 13) / 1024.0 - 4.0, 4),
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


def collect(frames):
  """Our injected CRZ_INFO come from sendcan (or 'can' in a bus dump without sends); the PCM's CRZ_EVENTS from can."""
  sent_tx, sent_rx, echoes = [], [], []
  for kind, nanos, addr, bus, dat in frames:
    if bus != 0 or len(dat) != 8:
      continue
    if addr == CRZ_INFO and kind == "sendcan":
      sent_tx.append((nanos, decode_crz_info(dat)))
    elif addr == CRZ_INFO and kind == "can":
      sent_rx.append((nanos, decode_crz_info(dat)))
    elif addr == CRZ_EVENTS and kind == "can":
      echoes.append((nanos, decode_crz_events(dat)))
  return (sent_tx or sent_rx), echoes


def _is(accel: float, target: float) -> bool:
  return abs(accel - target) < ACCEL_TOL


def marked_runs(sent):
  """The probe's frames under test: maximal runs of >= 2 consecutive DIP_ACCEL frames with one counter, right after a
  GAP_ACCEL frame. Ordinary openpilot frames never repeat a counter, so its braking is never mistaken for one.
  Returns (prev, run) pairs, prev being the (t, info) of the frame just before the run."""
  out, i, n = [], 0, len(sent)
  while i < n:
    info = sent[i][1]
    if not (i > 0 and _is(info["accel"], DIP_ACCEL) and _is(sent[i - 1][1]["accel"], GAP_ACCEL)):
      i += 1
      continue
    j = i
    while j < n and _is(sent[j][1]["accel"], DIP_ACCEL) and sent[j][1]["counter"] == info["counter"]:
      j += 1
    if 2 <= j - i <= HOLD_FRAMES + 1:
      out.append((sent[i - 1], sent[i:j]))
    i = j
  return out


def classify(prev_counter: int, marked_counter: int, chk_ok: bool) -> tuple[str, int]:
  delta = (marked_counter - prev_counter) % 16
  if delta == 1 and not chk_ok:
    return "checksum", delta
  if not chk_ok:
    return "unknown", delta
  return DELTA_TESTS.get(delta, "unknown"), delta


def verdict(start_ns: int, echoes) -> tuple[str, float | None, float | None]:
  """ACCEPTED if ACCEL_REQUEST dips DIP_THRESH below its value at the run's start within the window, else rejected."""
  baseline = None
  window = []
  for t, e in echoes:
    if t <= start_ns:
      baseline = e["accel_request"]
    elif t <= start_ns + VERDICT_WINDOW_NS:
      window.append(e["accel_request"])
    else:
      break
  if baseline is None or not window:
    return "no echo", baseline, None
  low = min(window)
  return ("ACCEPTED" if low <= baseline - DIP_THRESH else "rejected"), baseline, low


INTERPRETATION = {
  "control": ("must be ACCEPTED every time: the read works",
              "REJECTED: the read itself is failing, trust nothing below"),
  "checksum": ("ACCEPTED: the PCM does not check the CRZ_INFO checksum",
               "rejected: the checksum is gated, so ours (accepted on control) is right"),
  "reappear": ("ACCEPTED: a stale lower counter gets back in, so jumping ahead does not outrun the radar",
               "rejected: a lower counter after a higher one is dropped"),
  "repeat": ("ACCEPTED: an exact repeat of the last counter is taken",
             "rejected: exact repeats of the last accepted counter are dropped"),
  "window": ("ACCEPTED: the PCM remembers only the last counter or two",
             "rejected: the PCM remembers at least four counters back"),
  "skip": ("ACCEPTED: no strict +1 increment is required",
           "rejected: the PCM requires each counter to be +1"),
}


def report(runs, echoes) -> None:
  print(f"\n{len(runs)} marked frames\n")
  print(f"  {'test':<9} {'delta':>5} {'chk':>4} {'base':>7} {'min':>7}  verdict")
  tally = {name: [0, 0] for name in (*TESTS, "unknown")}
  for prev, run in runs:
    t0, info = run[0]
    name, delta = classify(prev[1]["counter"], info["counter"], info["chk_ok"])
    v, base, low = verdict(t0, echoes)
    if v != "no echo":
      tally[name][1] += 1
      tally[name][0] += v == "ACCEPTED"
    base_s = f"{base:7.3f}" if base is not None else "     --"
    low_s = f"{low:7.3f}" if low is not None else "     --"
    print(f"  {name:<9} {delta:>5} {'ok' if info['chk_ok'] else 'BAD':>4} {base_s} {low_s}  {v}")

  print("\naccepted / judged, by test:")
  for name in (*TESTS, "unknown"):
    acc, tot = tally[name]
    if tot or name != "unknown":
      print(f"  {name:<9} {acc:>4} / {tot:<4}")

  acc, tot = tally["control"]
  print()
  if tot == 0:
    print("WARNING: no positive-control frame was judged; the read is unverified and no test below can be trusted.")
  elif acc < tot:
    print(f"WARNING: the positive control was accepted only {acc} of {tot} times. The read is unreliable, so the other "
          "tests cannot be trusted (a flat dip there may mean the read missed it, not that the PCM rejected it).")
  else:
    print("Positive control accepted every time: the read works.")

  print("\nwhat it means:")
  for name in TESTS:
    acc, tot = tally[name]
    if not tot:
      continue
    yes, no = INTERPRETATION[name]
    state = "mixed" if 0 < acc < tot else ("yes" if acc == tot else "no")
    text = yes if state == "yes" else no if state == "no" else f"mixed ({acc}/{tot} accepted): {yes}; but not always"
    print(f"  {name:<9} {text}")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("log", nargs="?", help="raw CAN text dump")
  ap.add_argument("--route", help="logreader route, or a local route/segment path or rlog file, instead of a dump")
  args = ap.parse_args()
  if not args.log and not args.route:
    ap.error("give a dump path or --route")
  if args.route:
    from openpilot.tools.lib.logreader import LogReader
    files = local_rlogs(args.route)
    frames = read_route(LogReader(files if files else args.route, lazy=True))
  else:
    frames = read_dump(args.log)
  sent, echoes = collect(frames)
  print(f"bus 0: {len(sent)} CRZ_INFO, {len(echoes)} CRZ_EVENTS")
  if not sent:
    print("no CRZ_INFO on bus 0 (did the probe run while owned?)")
    return 1
  sent.sort(key=lambda x: x[0])
  echoes.sort(key=lambda x: x[0])
  report(marked_runs(sent), echoes)
  return 0


if __name__ == "__main__":
  sys.exit(main())
