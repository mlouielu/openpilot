#!/usr/bin/env python3
"""Score an acceptance-probe route offline (acceptance_probe.py).

While the probe runs, openpilot owns the radar and sends test CRZ_INFO (0x21B) frames on bus 0 with deliberate
counters, a distinct braking-staircase ACCEL_CMD per frame, and (in the checksum test) a wrong checksum. The PCM
reports what it accepted in CRZ_EVENTS (0x21F): ACCEL_REQUEST, the accel forwarded to the DSC, follows the ACCEL_CMD
of the accepted frame one 50 Hz cycle later. This pairs each sent frame with the next CRZ_EVENTS and reports whether
the echo took our value, grouped into the probe's bursts.

The injected frames carry bad counters and checksums on purpose, which opendbc's CANParser would drop, so this
decodes the raw bytes directly instead. Input is a raw CAN dump (one line "<nanos> <kind> <addr> <bus> <src> <hex>",
as tools/lib dumps) or, with --route, a logreader route or a local route path.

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
GAP_ACCEL = 0.0          # acceptance_probe.GAP_ACCEL; bursts are the negative-accel frames away from it
BURST_THRESH = 0.05      # m/s^2 below GAP_ACCEL to count as a burst frame
MATCH_TOL = 0.05         # m/s^2 for the echo to count as taking our value
ECHO_WINDOW_NS = 60_000_000  # look this far ahead for the PCM's echo of a sent frame

# offset tuples from acceptance_probe.TESTS (keep in sync); the checksum burst shares the monotonic 5-shape
PATTERNS = {
  (0, 1, 2, 3, 4, 5, 6, 7): "waveform",
  (0, 1, 2, 1, 3): "counter_reappear",
  (0, 0): "counter_repeat",
  (0, 1, 2, 3, 1): "counter_window",
}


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
    "accel_cmd": signed(moto_be(dat, 46, 8), 8),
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


def pair(sent, echoes):
  """For each sent CRZ_INFO, the first CRZ_EVENTS after it within the window."""
  out, j = [], 0
  for t, info in sent:
    while j < len(echoes) and echoes[j][0] <= t:
      j += 1
    echo = echoes[j][1] if j < len(echoes) and echoes[j][0] - t <= ECHO_WINDOW_NS else None
    out.append((t, info, echo))
  return out


RUNG_GRID = 0.1   # acceptance_probe.ACCEL_RUNG: the staircase step; every burst frame lands on this grid
GRID_TOL = 0.02   # m/s^2 a burst frame may stray from the grid (packing is 1/1024 m/s^2)
GAP_TOL = 0.02    # m/s^2 within which a frame counts as the GAP_ACCEL (0) that flanks every burst
MAX_BURST = 8     # the longest test (waveform); a longer on-grid run is not the probe


def _on_grid(accel: float) -> bool:
  """A probe burst frame: a negative staircase rung, close to a multiple of RUNG_GRID."""
  return accel < -BURST_THRESH and abs(round(accel / RUNG_GRID) * RUNG_GRID - accel) < GRID_TOL


def bursts(paired):
  # The probe flanks every burst with a 1 s gap of GAP_ACCEL (0) and steps the accel on RUNG_GRID, so a burst is a
  # short run of on-grid negative frames right after a gap frame. That is what tells the probe's frames apart from
  # openpilot's ordinary braking, whose accels are not on the grid and are not preceded by an exact-zero gap. Without
  # this, a drive's normal braking frames group into long runs that match no test and read as "unknown".
  groups, i, n = [], 0, len(paired)
  while i < n:
    prev_gap = i > 0 and abs(paired[i - 1][1]["accel"]) < GAP_TOL  # an explicit gap frame must precede a burst
    if prev_gap and _on_grid(paired[i][1]["accel"]):
      run = []
      while i < n and _on_grid(paired[i][1]["accel"]) and len(run) < MAX_BURST:
        run.append(paired[i])
        i += 1
      groups.append(run)
    else:
      i += 1
  return groups


def classify(offsets, any_bad_chk):
  key = tuple(offsets)
  if key == (0, 1, 2, 3, 4):
    return "checksum" if any_bad_chk else "monotonic5"
  return PATTERNS.get(key, "unknown")


def report(groups):
  print(f"\n{len(groups)} bursts\n")
  tally = {}
  for g in groups:
    base = g[0][1]["counter"]
    offsets = [(info["counter"] - base) % 16 for _t, info, _e in g]
    any_bad = any(not info["chk_ok"] for _t, info, _e in g)
    name = classify(offsets, any_bad)
    accepted = sum(1 for _t, info, e in g if e is not None and abs(e["accel_request"] - info["accel"]) <= MATCH_TOL)
    tally.setdefault(name, [0, 0])
    tally[name][0] += accepted
    tally[name][1] += len(g)
    print(f"== {name}  base k={base}  offsets={offsets}")
    print(f"   {'off':>4} {'sent_a':>8} {'chk':>4} {'echo_req':>9} {'cmd':>5} {'match':>6}")
    for (_t, info, e), off in zip(g, offsets, strict=True):
      if e is None:
        print(f"   {off:>4} {info['accel']:>8.3f} {'ok' if info['chk_ok'] else 'BAD':>4} {'--':>9} {'--':>5} {'no echo':>6}")
        continue
      match = abs(e["accel_request"] - info["accel"]) <= MATCH_TOL
      print(f"   {off:>4} {info['accel']:>8.3f} {'ok' if info['chk_ok'] else 'BAD':>4} "
            f"{e['accel_request']:>9.3f} {e['accel_cmd']:>5d} {'YES' if match else 'no':>6}")
    print()
  print("accepted / frames, by test:")
  for name, (acc, tot) in sorted(tally.items()):
    print(f"  {name:<18} {acc:>4} / {tot:<4}")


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
  report(bursts(pair(sent, echoes)))
  return 0


if __name__ == "__main__":
  sys.exit(main())
