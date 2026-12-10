#!/usr/bin/env python3
"""Score how safely and smoothly a route was driven: following distance, turns, lane changes and stops.

Every event is credited to whoever was in control at the time (human, openpilot or stock ACC),
so a drive mixing manual and assisted driving is scored separately for each.
"""
import argparse
import json
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

from openpilot.common.utils import tabulate
from openpilot.tools.lib.logreader import LogReader, ReadMode

DT = 0.05  # analysis grid, 20 Hz
MPH = 2.23694

# (good, bad) per metric: 100 points at or better than good, 0 at or worse than bad, linear between.
# good > bad means higher is better. Tune these to taste.
LIMITS = {
  'headway_s':       (2.0, 0.8),   # time gap to the lead car
  'city turn': {
    'peak_alat':     (2.0, 3.5),   # m/s^2
    'peak_jlat':     (1.5, 4.0),   # m/s^3
    'peak_jlong':    (1.5, 4.0),   # m/s^3, braking/accelerating mid-turn
  },
  'curve': {
    'peak_alat':     (1.5, 3.0),
    'peak_jlat':     (1.0, 3.0),
    'peak_jlong':    (1.0, 3.0),
  },
  'lane change': {
    'peak_alat':     (0.8, 2.0),   # relative to the road's own curvature
    'peak_jlat':     (1.0, 3.0),
    'signal_lead_s': (2.0, 0.0),   # blinker on before crossing the line
  },
  'stop': {
    'peak_decel':    (2.0, 4.0),   # m/s^2
    'end_decel':     (0.8, 2.5),   # decel in the last 0.5 s, the "lurch" at standstill
    'peak_jerk':     (2.0, 6.0),   # m/s^3 around the moment of stopping
  },
}

TURN_YAW_RATE = 0.05       # rad/s, above this we're turning
TURN_MIN_ANGLE = 30.       # deg, smaller heading changes aren't turns
CITY_TURN_ANGLE = 60.      # deg
CITY_TURN_SPEED = 11.      # m/s (~40 km/h), mean speed below this with a big heading change is an intersection turn
LANE_CHANGE_SPEED = 12.    # m/s (~43 km/h), city high speed and up
LANE_CHANGE_WINDOW = 4.    # s each side of the line crossing
STOP_ENTRY_SPEED = 5.      # m/s, a stop must come from at least this speed
FOLLOW_MIN_SPEED = 5.      # m/s
CLOSE_CALL_TTC = 3.        # s
HIGHWAY_SPEED = 20.        # m/s (~72 km/h, 45 mph), 1-minute average speed above this is highway
HIGHWAY_WINDOW = 60.       # s
ROADS = ('city', 'highway', 'combined')


def extract(lr):
  """Pull the few signals we need out of one segment into plain arrays (runs in a worker process)."""
  d = defaultdict(list)
  CP = None
  for m in lr:
    w = m.which()
    t = m.logMonoTime * 1e-9
    if w == 'carState':
      cs = m.carState
      d[w].append((t, cs.vEgo, cs.aEgo, cs.steeringAngleDeg, cs.leftBlinker, cs.rightBlinker,
                   cs.cruiseState.enabled, cs.gasPressed, cs.brakePressed, cs.steeringPressed))
    elif w == 'deviceMotion':
      d[w].append((t, m.deviceMotion.angularVelocityDevice.z))
    elif w == 'radarState':
      lead = m.radarState.leadOne
      d[w].append((t, lead.present, lead.dRel, lead.vLead))
    elif w == 'selfdriveState':
      d[w].append((t, m.selfdriveState.enabled))
    elif w == 'modelV2':
      lines, probs = m.modelV2.laneLines, m.modelV2.laneLineProbs
      if len(lines) >= 3 and len(probs) >= 3 and len(lines[1].y) and len(lines[2].y):
        d[w].append((t, lines[1].y[0], lines[2].y[0], probs[1], probs[2]))
    elif w == 'carParams' and CP is None:
      CP = {'openpilotLongitudinalControl': m.carParams.openpilotLongitudinalControl,
            'steerRatio': m.carParams.steerRatio, 'wheelbase': m.carParams.wheelbase}
  return [({k: np.array(v, dtype=float) for k, v in d.items()}, CP)]


LOG_FILE = re.compile(r'^(.*?)[-_.]*(rlog|qlog)(\.zst|\.bz2)?$')


def segment_of(log):
  """(route, segment number) of a local log file, from '<route>--<n>/rlog', '<route>/<n>/rlog' or '<route>--<n>--rlog.zst'."""
  prefix = LOG_FILE.match(log.name).group(1)
  name, parent = (prefix, log.parent) if prefix else (log.parent.name, log.parent.parent)
  if m := re.fullmatch(r'(.*?)--(\d+)', name):
    return m.group(1), int(m.group(2))
  if name.isdigit():
    return parent.name, int(name)
  return name, -1


def find_logs(path):
  """Log files of a local file or directory, up to two levels deep; one per segment, rlog over qlog."""
  if path.is_file():
    return [path]
  files = [p for pattern in ('*', '*/*') for p in path.glob(pattern) if p.is_file() and LOG_FILE.match(p.name)]
  best = {}
  for f in sorted(files, key=lambda f: LOG_FILE.match(f.name).group(2) != 'rlog'):
    best.setdefault(segment_of(f), f)
  return [best[k] for k in sorted(best)]


def resolve(identifiers):
  """Expand local files and directories into log files; pass route names and URLs through to LogReader.

  A directory can be one segment, a route's segments, or a whole realdata folder; '<dir>/<route>'
  picks one route out of a folder holding several.
  """
  out = []
  for ident in identifiers:
    path = Path(ident).expanduser()
    if path.exists():
      logs = find_logs(path)
    elif path.parent.is_dir():
      logs = [f for f in find_logs(path.parent) if segment_of(f)[0] == path.name]
    else:
      out.append(ident)
      continue
    if not logs:
      raise SystemExit(f"no rlog or qlog found under {ident}")
    out.extend(logs)

  # log times restart every drive, so one run can only cover one route
  routes = sorted({segment_of(p)[0] for p in out if isinstance(p, Path)})
  if len(routes) > 1:
    raise SystemExit("logs span several routes, pick one, e.g. '<dir>/<route>':\n  " + "\n  ".join(routes))
  return [str(p) for p in out]


def load(route, jobs):
  lr = LogReader(resolve(route), default_mode=ReadMode.AUTO)
  parts = lr.run_across_segments(jobs, extract, desc='reading')
  CP = next((cp for _, cp in parts if cp is not None), None)
  series = {}
  for key in {k for s, _ in parts for k in s}:
    arr = np.concatenate([s[key] for s, _ in parts if key in s])
    series[key] = arr[np.argsort(arr[:, 0])]
  return series, CP


def grade(value, good, bad):
  return float(np.clip((bad - value) / (bad - good), 0., 1.) * 100.)


def smooth(x, seconds):
  n = max(int(seconds / DT), 1)
  if n == 1:
    return x
  padded = np.pad(x, (n // 2, n - 1 - n // 2), mode='edge')
  return np.convolve(padded, np.ones(n) / n, mode='valid')


def runs(mask, max_gap=0):
  """[start, end) index pairs of True runs, joining runs separated by at most max_gap samples."""
  edges = np.diff(np.concatenate(([0], mask.astype(np.int8), [0])))
  out = []
  for s, e in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1), strict=True):
    if out and s - out[-1][1] <= max_gap:
      out[-1][1] = e
    else:
      out.append([s, e])
  return out


class Drive:
  """All signals resampled onto one 20 Hz grid."""
  def __init__(self, series, CP):
    cs = series['carState']
    self.t = np.arange(cs[0, 0], cs[-1, 0], DT)
    self.t0 = self.t[0]
    self.valid = self._fresh(cs[:, 0], 0.5)

    self.v = np.interp(self.t, cs[:, 0], cs[:, 1])
    # sustained speed, so a slowdown on the highway stays highway and a quick city sprint stays city
    self.road = np.where(smooth(self.v, HIGHWAY_WINDOW) > HIGHWAY_SPEED, 'highway', 'city')
    self.a = smooth(np.interp(self.t, cs[:, 0], cs[:, 2]), 0.3)
    self.jlong = np.gradient(self.a, DT)
    left_blinker, right_blinker = self._hold(cs, 4) > 0.5, self._hold(cs, 5) > 0.5
    self.blinker = left_blinker | right_blinker
    cruise, gas, brake, steer = (self._hold(cs, i) > 0.5 for i in (6, 7, 8, 9))

    # yaw rate, left positive. Prefer the IMU-backed pose; fall back to a kinematic bicycle model on steering angle
    dm = series.get('deviceMotion')
    if dm is not None and len(dm) > 100:
      self.yaw = -np.interp(self.t, dm[:, 0], dm[:, 1])  # device frame z points down
      self.yaw[~self._fresh(dm[:, 0], 0.5)] = 0.
      self.yaw_source = 'deviceMotion'
    else:
      ratio, wheelbase = (CP['steerRatio'], CP['wheelbase']) if CP else (15., 2.7)
      sa = np.radians(np.interp(self.t, cs[:, 0], cs[:, 3]))
      self.yaw = self.v * np.tan(sa / ratio) / wheelbase
      self.yaw_source = 'steering angle (kinematic)'
    self.yaw = smooth(self.yaw, 0.3)
    self.alat = smooth(self.v * self.yaw, 0.3)
    self.jlat = np.gradient(self.alat, DT)

    rs = series.get('radarState')
    if rs is not None and len(rs):
      fresh = self._fresh(rs[:, 0], 0.5)
      self.lead = (self._hold(rs, 1) > 0.5) & fresh
      self.d_rel, self.v_lead = self._hold(rs, 2), self._hold(rs, 3)
    else:
      self.lead = np.zeros_like(self.t, dtype=bool)
      self.d_rel = self.v_lead = np.zeros_like(self.t)

    self.lanes = series.get('modelV2')

    ss = series.get('selfdriveState')
    op = (self._hold(ss, 1) > 0.5) & self._fresh(ss[:, 0], 1.) if ss is not None and len(ss) else np.zeros_like(self.t, dtype=bool)
    op_long = bool(CP and CP['openpilotLongitudinalControl'])
    self.lat_actor = np.where(op & ~steer, 'openpilot', 'human')
    self.long_actor = np.where(cruise & ~gas & ~brake, 'openpilot' if op_long else 'stock ACC', 'human')
    if op_long:
      self.long_actor[~op] = 'human'

  def _hold(self, arr, col):
    idx = np.clip(np.searchsorted(arr[:, 0], self.t, side='right') - 1, 0, len(arr) - 1)
    return arr[idx, col]

  def _fresh(self, ts, max_age):
    if len(ts) < 2:
      return np.zeros_like(self.t, dtype=bool)
    idx = np.clip(np.searchsorted(ts, self.t), 1, len(ts) - 1)
    return np.minimum(np.abs(ts[idx] - self.t), np.abs(ts[idx - 1] - self.t)) < max_age

  def idx(self, t):
    return int(np.clip(round((t - self.t0) / DT), 0, len(self.t) - 1))

  def heading_change(self, s, e):
    return float(np.degrees(np.sum(self.yaw[s:e]) * DT))


def majority(actors):
  vals, counts = np.unique(actors, return_counts=True)
  return str(vals[np.argmax(counts)])


def event(drive, kind, s, e, actor, metrics, **info):
  limits = LIMITS[kind]
  grades = [grade(metrics[k], *limits[k]) for k in limits if metrics.get(k) is not None]
  if 'signal_lead_s' in limits and metrics.get('signal_lead_s') is None:
    grades.append(0.)  # lane change without a blinker
  return {'kind': kind, 'time': round(float(drive.t[s] - drive.t0), 1), 'duration': round(float((e - s) * DT), 1),
          'road': majority(drive.road[s:max(e, s + 1)]), 'actor': actor, 'score': round(float(np.mean(grades)), 1),
          **{k: (None if v is None else round(float(v), 2)) for k, v in metrics.items()}, **info}


def following(drive):
  """Time headway to the lead car, and close calls by time to collision."""
  mask = drive.valid & drive.lead & (drive.v > FOLLOW_MIN_SPEED) & (drive.d_rel > 0) & (drive.d_rel < 150)
  headway = np.where(mask, drive.d_rel / np.maximum(drive.v, 0.1), np.inf)
  closing = drive.v - drive.v_lead
  ttc = np.where(mask & (closing > 0.5), drive.d_rel / np.maximum(closing, 0.5), np.inf)

  summary = defaultdict(dict)
  for road in ROADS:
    road_mask = mask if road == 'combined' else mask & (drive.road == road)
    for actor in np.unique(drive.long_actor[road_mask]):
      m = road_mask & (drive.long_actor == actor)
      hw = headway[m]
      summary[road][str(actor)] = {
        'time_following_s': round(float(m.sum() * DT), 1),
        'median_headway_s': round(float(np.median(hw)), 2),
        'p10_headway_s': round(float(np.percentile(hw, 10)), 2),
        'pct_below_1s': round(float(np.mean(hw < 1.0) * 100), 1),
        'pct_below_2s': round(float(np.mean(hw < 2.0) * 100), 1),
        'median_gap_m': round(float(np.median(drive.d_rel[m])), 1),
        'score': round(float(np.mean([grade(h, *LIMITS['headway_s']) for h in hw])), 1),
      }

  close_calls = []
  for s, e in runs(ttc < CLOSE_CALL_TTC, max_gap=int(1 / DT)):
    if e - s < int(0.5 / DT):
      continue
    i = s + int(np.argmin(ttc[s:e]))
    close_calls.append({'time': round(float(drive.t[s] - drive.t0), 1), 'road': majority(drive.road[s:e]),
                        'actor': majority(drive.long_actor[s:e]),
                        'min_ttc_s': round(float(ttc[i]), 2), 'gap_m': round(float(drive.d_rel[i]), 1),
                        'speed_mph': round(float(drive.v[i] * MPH), 1), 'headway_s': round(float(headway[i]), 2)})
  return dict(summary), close_calls


def turns(drive):
  out = []
  turning = drive.valid & (np.abs(drive.yaw) > TURN_YAW_RATE) & (drive.v > 1.5)
  for s, e in runs(turning, max_gap=int(1 / DT)):
    angle = drive.heading_change(s, e)
    if abs(angle) < TURN_MIN_ANGLE:
      continue
    v_mean = float(np.mean(drive.v[s:e]))
    kind = 'city turn' if abs(angle) >= CITY_TURN_ANGLE and v_mean < CITY_TURN_SPEED else 'curve'
    out.append(event(drive, kind, s, e, majority(drive.lat_actor[s:e]), {
      'peak_alat': np.max(np.abs(drive.alat[s:e])),
      'peak_jlat': np.max(np.abs(drive.jlat[s:e])),
      'peak_jlong': np.max(np.abs(drive.jlong[s:e])),
    }, direction='left' if angle > 0 else 'right', angle_deg=round(abs(angle)), speed_mph=round(v_mean * MPH, 1)))
  return out


def line_crossings(drive):
  """Times the model's ego lane jumps by about a lane width, i.e. we crossed a lane line."""
  lanes = drive.lanes
  if lanes is None or len(lanes) < 100:
    return None
  t, left, right, p_left, p_right = lanes.T
  center = (left + right) / 2
  ok = (p_left > 0.3) & (p_right > 0.3)
  jump = np.abs(np.diff(center)) > 1.8
  jump &= ok[1:] & ok[:-1] & (np.diff(t) < 0.2)
  crossings = []
  for ts in t[1:][jump]:
    if not crossings or ts - crossings[-1] > 3.:  # the model can flicker while straddling the line
      crossings.append(ts)
  return crossings


def lane_changes(drive):
  crossings = line_crossings(drive)
  if crossings is None:
    # no lane lines (e.g. qlogs without modelV2): fall back to blinker use at speed
    crossings = [drive.t[(s + e) // 2] for s, e in runs(drive.blinker & drive.valid, max_gap=int(1 / DT))]

  w = int(LANE_CHANGE_WINDOW / DT)
  out = []
  for tc in crossings:
    i = drive.idx(tc)
    s, e = max(i - w, 0), min(i + w, len(drive.t))
    if not drive.valid[i] or drive.v[i] < LANE_CHANGE_SPEED or abs(drive.heading_change(s, e)) > 20.:
      continue
    alat = drive.alat[s:e] - np.median(drive.alat[s:e])  # remove the road's own curvature
    # most recent blinker onset in the 8 s before the crossing
    look = drive.blinker[max(i - int(8 / DT), 0):i + 1]
    lead = None
    if look.any():
      on = np.flatnonzero(look)
      first = on[0]
      for k in range(len(on) - 1, 0, -1):
        if on[k] - on[k - 1] > int(1 / DT):  # blinker flashes; a gap over 1 s starts a new signal
          first = on[k]
          break
      lead = (len(look) - 1 - first) * DT
    out.append(event(drive, 'lane change', s, e, majority(drive.lat_actor[s:e]), {
      'peak_alat': np.max(np.abs(alat)),
      'peak_jlat': np.max(np.abs(drive.jlat[s:e])),
      'signal_lead_s': lead,
    }, signaled=lead is not None, speed_mph=round(float(drive.v[i] * MPH), 1)))
  return out


def stops(drive):
  out = []
  for i in np.flatnonzero((drive.v[1:] < 0.3) & (drive.v[:-1] >= 0.3)) + 1:
    lookback = max(i - int(30 / DT), 0)
    if not drive.valid[lookback:i + 1].all() or np.max(drive.v[lookback:i]) < STOP_ENTRY_SPEED:
      continue
    # walk back to the start of the braking phase, tolerating short coasts
    start, j = i, i
    while j > lookback and start - j <= int(1 / DT):
      if drive.a[j] < -0.3:
        start = j
      j -= 1
    end_window = drive.a[max(i - int(0.5 / DT), 0):i + 1]
    jerk_window = drive.jlong[max(i - int(1.5 / DT), 0):min(i + int(0.5 / DT), len(drive.t))]
    out.append(event(drive, 'stop', start, i, majority(drive.long_actor[start:i + 1]), {
      'peak_decel': max(-np.min(drive.a[start:i + 1]), 0.),
      'end_decel': max(-np.mean(end_window), 0.),
      'peak_jerk': np.max(np.abs(jerk_window)),
    }, from_mph=round(float(drive.v[start] * MPH), 1)))
  return out


def fmt_time(s):
  return f"{int(s // 60)}:{s % 60:04.1f}"


def group(events):
  """{road: {actor: [events]}} for city, highway and both combined."""
  out = {}
  for road in ROADS:
    by_actor = defaultdict(list)
    for ev in events:
      if road in ('combined', ev['road']):
        by_actor[ev['actor']].append(ev)
    if by_actor:
      out[road] = dict(sorted(by_actor.items()))
  return out


def print_events(title, events, metrics, show_all, worst):
  print(f"\n== {title} ==")
  if not events:
    print("  none found")
    return
  rows = []
  for road, by_actor in group(events).items():
    for actor, evs in by_actor.items():
      rows.append([road, actor, len(evs), np.mean([e['score'] for e in evs])] +
                  [np.median([e[m] for e in evs if e[m] is not None]) if any(e[m] is not None for e in evs) else '-' for m in metrics])
  print(tabulate(rows, headers=['road', 'driver', 'count', 'score'] + [f"median {m}" for m in metrics], floatfmt='.2f'))

  listed = sorted(events, key=lambda e: e['time']) if show_all else sorted(events, key=lambda e: e['score'])[:worst]
  if listed:
    print(f"\n  {'all' if show_all else 'worst'} events:")
    extra = [k for k in listed[0] if k not in ('kind', 'time', 'duration', 'road', 'actor', 'score', *metrics)]
    rows = [[fmt_time(e['time']), e['kind'], e['road'], e['actor'], e['score']] + [e[m] for m in metrics] + [e[k] for k in extra] for e in listed]
    print(tabulate(rows, headers=['time', 'kind', 'road', 'driver', 'score', *metrics, *extra], floatfmt='.2f'))


def overall(results):
  """{road: {actor: score}}, each the mean of the category scores that road and driver have."""
  categories = defaultdict(lambda: defaultdict(list))
  for road, by_actor in results['following'].items():
    for actor, s in by_actor.items():
      categories[road][actor].append(s['score'])
  for key in ('city_turns', 'curves', 'lane_changes', 'stops'):
    for road, by_actor in group(results[key]).items():
      for actor, evs in by_actor.items():
        categories[road][actor].append(np.mean([e['score'] for e in evs]))
  return {road: {a: round(float(np.mean(s)), 1) for a, s in sorted(categories[road].items())} for road in ROADS if road in categories}


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('route', nargs='+', help="'<dongle>|<route>[/2:5]', log files, segment dirs, or '<dir>/<route>' for its local segments")
  parser.add_argument('-j', '--jobs', type=int, default=8, help='parallel segment readers')
  parser.add_argument('--all', action='store_true', help='list every event, not just the worst')
  parser.add_argument('--worst', type=int, default=5, help='worst events to list per category')
  parser.add_argument('--json', help='also write the full results to this file')
  args = parser.parse_args()

  series, CP = load(args.route, args.jobs)
  if 'carState' not in series:
    raise SystemExit('no carState in these logs')
  drive = Drive(series, CP)

  follow_summary, close_calls = following(drive)
  turn_events = turns(drive)
  results = {
    'route': ' '.join(args.route),
    'duration_s': round(len(drive.t) * DT, 1),
    'yaw_source': drive.yaw_source,
    'following': follow_summary,
    'close_calls': close_calls,
    'city_turns': [e for e in turn_events if e['kind'] == 'city turn'],
    'curves': [e for e in turn_events if e['kind'] == 'curve'],
    'lane_changes': lane_changes(drive),
    'stops': stops(drive),
  }

  print(f"\n{results['route']}: {results['duration_s'] / 60:.1f} min, yaw rate from {drive.yaw_source}")

  print("\n== Following distance ==")
  if follow_summary:
    rows = [[road, a, *s.values()] for road, by_actor in follow_summary.items() for a, s in by_actor.items()]
    keys = list(next(iter(follow_summary['combined'].values())))
    print(tabulate(rows, headers=['road', 'driver', *keys], floatfmt='.2f'))
  else:
    print("  no lead car followed")
  if close_calls:
    print(f"\n  close calls (TTC < {CLOSE_CALL_TTC:.0f} s):")
    print(tabulate([[fmt_time(c['time']), *list(c.values())[1:]] for c in close_calls], headers=['time', *list(close_calls[0])[1:]], floatfmt='.2f'))

  for title, key in (('City turns', 'city_turns'), ('Curves', 'curves'), ('Lane changes', 'lane_changes'), ('Stops', 'stops')):
    events = results[key]
    kind = events[0]['kind'] if events else None
    metrics = list(LIMITS[kind]) if kind else []
    print_events(title, events, metrics, args.all, args.worst)

  results['overall'] = overall(results)
  print("\n== Overall (0-100, mean of categories) ==")
  print(tabulate([[road, a, s] for road, by_actor in results['overall'].items() for a, s in by_actor.items()],
                 headers=['road', 'driver', 'score'], floatfmt='.1f'))

  if args.json:
    with open(args.json, 'w') as f:
      json.dump(results, f, indent=2)
    print(f"\nwrote {args.json}")


if __name__ == '__main__':
  main()
