"""Driver inputs and reaction time drawn over a clip.

Times are seconds into the route, like clip's --start/--end: each segment is 60 s, and a segment's time starts at its first message.
"""
import numpy as np

from openpilot.tools.lib.logreader import LogReader

STANDSTILL = 0.3  # m/s
REACTION_WINDOW = 10.0  # s after "seen" to look for the driver's response
STOP_WINDOW = 20.0  # s after braking to look for the stop
MS_TO_MPH, MS_TO_KPH = 2.236936, 3.6
FRAME_NS = 50_000_000  # road camera, 20 fps
ROAD_ENCODE_IDX = ('narrowRoadEncodeIdx', 'roadEncodeIdx')

WHITE, LIGHTGRAY, GRAY = (255, 255, 255), (200, 200, 200), (130, 130, 130)
GREEN, RED, YELLOW, BLUE, SALMON = (70, 200, 90), (230, 60, 50), (255, 210, 60), (80, 170, 255), (255, 120, 100)
DARK = (60, 60, 66)  # an indicator that's off

# Mazda pedal signals on bus 0 that carState only has as booleans
MAZDA_GAS = (0x202, 39, 10, 0.1)  # ENGINE_DATA.PEDAL_GAS, %
MAZDA_BRAKE = (0x78, 25, 10, 1.0)  # BRAKE.BRAKE_PRESSURE, raw
MAZDA_BRAKE_RELEASED = 152
MAZDA_BLINK = 0x9a  # BLINK_INFO: the lamps flashing, LEFT_BLINK bit 18 and RIGHT_BLINK bit 19 (carState holds them on between flashes)
BLINK_PERIOD, BLINK_ON = 0.7, 0.35  # s, a typical turn signal when only a steady on is known


def motorola(dat: bytes, start: int, size: int) -> int:
  """a big endian DBC signal, start being its most significant bit"""
  msb = (start // 8) * 8 + (7 - start % 8)
  return (int.from_bytes(dat.ljust(8, b'\0')[:8], 'big') >> (64 - msb - size)) & ((1 << size) - 1)


class Series:
  def __init__(self, t, values):
    order = np.argsort(t, kind='stable')
    self.t, self.values = np.asarray(t, dtype=float)[order], np.asarray(values, dtype=float)[order]

  def __bool__(self):
    return len(self.t) > 0

  def at(self, t):
    """the latest value at or before t"""
    i = np.searchsorted(self.t, t, side='right') - 1
    return self.values[max(i, 0)] if len(self.t) else np.nan


def segment_start(msgs):
  """logMonoTime of the segment's first road camera frame, so times match the video clip shows"""
  starts = [getattr(m, m.which()).timestampSof - getattr(m, m.which()).segmentId * FRAME_NS for m in msgs if m.which() in ROAD_ENCODE_IDX]
  if starts:
    return float(np.median(starts))
  # no video index: the first message, skipping stale ones logged with an earlier time
  monos = np.array([m.logMonoTime for m in msgs])
  return float(monos[monos > monos.max() - 70e9].min())


def load_driver_data(log_paths, first_segment):
  keys = ('v', 'a', 'gas', 'brake', 'cruise', 'engaged', 'gas_pct', 'brake_p', 'steer', 'left', 'right', 'brake_light', 'left_lamp', 'right_lamp')
  data = {k: ([], []) for k in keys}
  brand = None

  def add(key, t, value):
    data[key][0].append(t)
    data[key][1].append(value)

  for seg, path in enumerate(log_paths, start=first_segment):
    if path is None:
      continue
    msgs = list(LogReader(path))
    if not msgs:
      continue
    t0 = segment_start(msgs)
    brand = brand or next((m.carParams.brand for m in msgs if m.which() == 'carParams'), None)
    for m in msgs:
      which = m.which()
      t = seg * 60 + (m.logMonoTime - t0) / 1e9
      if which == 'carState':
        cs = m.carState
        add('v', t, cs.vEgo)
        add('a', t, cs.aEgo)
        add('gas', t, cs.gasPressed)
        add('brake', t, cs.brakePressed)
        add('cruise', t, cs.cruiseState.enabled)
        add('steer', t, cs.steeringAngleDeg)
        add('left', t, cs.leftBlinker)
        add('right', t, cs.rightBlinker)
      elif which == 'brakeLights':
        add('brake_light', t, m.brakeLights.on)
      elif which == 'selfdriveState':
        add('engaged', t, m.selfdriveState.enabled)
      elif which == 'can' and brand == 'mazda':
        for c in m.can:
          if c.src != 0:
            continue
          for key, (addr, start, size, scale) in (('gas_pct', MAZDA_GAS), ('brake_p', MAZDA_BRAKE)):
            if c.address == addr:
              add(key, t, motorola(bytes(c.dat), start, size) * scale)
          if c.address == MAZDA_BLINK and len(c.dat) > 2:
            add('left_lamp', t, (c.dat[2] >> 2) & 1)
            add('right_lamp', t, (c.dat[2] >> 3) & 1)

  series = {k: Series(*v) for k, v in data.items()}
  if not series['brake_light']:  # drives recorded before brakeLights: the pedal
    series['brake_light'] = series['brake']
  if series['brake_p']:
    series['brake_p'].values = np.maximum(series['brake_p'].values - MAZDA_BRAKE_RELEASED, 0)
  return series


def first_time(s: Series, start, end, cond):
  idx = np.flatnonzero((s.t >= start) & (s.t <= end) & cond(s.values))
  return s.t[idx[0]] if len(idx) else None


def distance(v: Series, start, end):
  m = (v.t >= start) & (v.t <= end)
  return float(np.trapezoid(v.values[m], v.t[m])) if m.sum() > 1 else 0.0


def reaction(series, seen):
  """the driver's response to something seen at `seen`: lifting off the gas, braking, and stopping"""
  v, gas, brake = series['v'], series['gas'], series['brake']
  r = {'seen': seen, 'speed': v.at(seen), 'gas_off': None, 'brake': None, 'braking_already': bool(brake.at(seen)),
       'gas_at_seen': bool(gas.at(seen)), 'cruise_at_seen': bool(series['cruise'].at(seen)),
       'stop': None, 'standstill': False, 'peak_decel': None, 'brake_dist': None, 'total_dist': None}

  if gas.at(seen):
    r['gas_off'] = first_time(gas, seen, seen + REACTION_WINDOW, lambda x: x < 0.5)
  r['brake'] = seen if r['braking_already'] else first_time(brake, seen, seen + REACTION_WINDOW, lambda x: x > 0.5)
  if r['brake'] is None:
    return r

  stop = first_time(v, r['brake'], r['brake'] + STOP_WINDOW, lambda x: x < STANDSTILL)
  r['standstill'] = stop is not None
  if stop is None:  # slowed without stopping: end at the lowest speed
    m = (v.t >= r['brake']) & (v.t <= r['brake'] + STOP_WINDOW)
    stop = v.t[m][np.argmin(v.values[m])] if m.any() else None
  if stop is not None:
    a = series['a']
    m = (a.t >= r['brake']) & (a.t <= stop)
    r['stop'] = stop
    r['peak_decel'] = float(-a.values[m].min()) if m.any() else None
    r['brake_dist'] = distance(v, r['brake'], stop)
    r['total_dist'] = distance(v, seen, stop)
  return r


def describe(r, metric):
  speed = r['speed'] * (MS_TO_KPH if metric else MS_TO_MPH)
  lines = [f"seen at {r['seen']:.2f} s, {speed:.0f} {'km/h' if metric else 'mph'}"]
  if r['gas_off'] is not None:
    lines.append(f"off the gas {r['gas_off'] - r['seen']:.2f} s later")
  if r['brake'] is None:
    lines.append(f"no brake within {REACTION_WINDOW:.0f} s")
  elif r['braking_already']:
    lines.append("already braking")
  else:
    lines.append(f"brake {r['brake'] - r['seen']:.2f} s later (reaction time)")
  if r['stop'] is not None:
    what = 'stopped' if r['standstill'] else 'slowest'
    lines.append(f"{what} {r['stop'] - r['brake']:.1f} s after braking, {r['brake_dist']:.1f} m braking, {r['total_dist']:.1f} m from seen")
    if r['peak_decel'] is not None:
      lines.append(f"peak decel {r['peak_decel']:.1f} m/s² ({r['peak_decel'] / 9.81:.2f} g)")
  return lines


def wheel_lines(cx, cy, r, angle_deg):
  """a steering wheel turned by angle_deg (positive = left, counterclockwise): [(x0, y0, x1, y1)] spokes and the top marker's center"""
  th = np.radians(angle_deg)
  def at(deg, rr):
    a = np.radians(deg) - th  # screen angles go clockwise with y down
    return cx + rr * np.cos(a), cy + rr * np.sin(a)
  spokes = [(cx, cy, *at(deg, r)) for deg in (0, 90, 180)]
  return spokes, at(270, r)


def arrow_lines(cx, cy, size, left):
  """a turn signal chevron with a tail, pointing left or right"""
  d = -1 if left else 1
  tip = (cx + d * size / 2, cy)
  return [(*tip, cx - d * size / 6, cy - size / 2), (*tip, cx - d * size / 6, cy + size / 2), (*tip, cx - d * size / 2, cy)]


def place_labels(centers, widths, x0, x1, gap):
  """left edges for labels centered where possible, pushed apart so they don't overlap, and kept within x0..x1"""
  lefts = [min(max(c - w / 2, x0), x1 - w) for c, w in zip(centers, widths, strict=True)]
  for i in range(1, len(lefts)):
    lefts[i] = max(lefts[i], lefts[i - 1] + widths[i - 1] + gap)
  for i in range(len(lefts) - 1, -1, -1):  # then back in from the right edge
    lefts[i] = min(lefts[i], (lefts[i + 1] - gap if i + 1 < len(lefts) else x1) - widths[i])
  return lefts


def dump(series, start, end, step=0.25):
  print(f"brand signals: gas_pct {len(series['gas_pct'].t)} samples, brake_p {len(series['brake_p'].t)} samples")
  for k, s in series.items():
    if s:
      m = (s.t >= start) & (s.t <= end)
      vals = s.values[m]
      print(f"  {k:8s} {len(s.t):6d} samples, t {s.t[0]:8.2f}-{s.t[-1]:8.2f} s, in window: {m.sum():5d}"
            + (f", min {vals.min():7.2f} max {vals.max():7.2f}" if m.any() else ""))
    else:
      print(f"  {k:8s} none")
  print("{:>8s} {:>5s} {:>5s} {:>3s} {:>5s} {:>3s} {:>5s} {:>2s} {:>3s} {:>6s} {:>2s} {:>2s} {:>3s}".format(
    't', 'mph', 'a', 'gas', 'gas%', 'brk', 'brk_p', 'op', 'acc', 'steer', 'L', 'R', 'bl'))
  for t in np.arange(start, end, step):
    keys = ('gas', 'gas_pct', 'brake', 'brake_p', 'engaged', 'cruise', 'steer', 'left', 'right', 'brake_light')
    row = [t, series['v'].at(t) * MS_TO_MPH, series['a'].at(t)] + [series[k].at(t) for k in keys]
    print("{:8.2f} {:5.1f} {:5.1f} {:3.0f} {:5.1f} {:3.0f} {:5.0f} {:2.0f} {:3.0f} {:6.1f} {:2.0f} {:2.0f} {:3.0f}".format(*row))


class DriverOverlay:
  def __init__(self, series, seen=None):
    self.s = series
    self.reaction = reaction(series, seen) if seen is not None else None
    brake_p = series['brake_p']
    self.brake_max = max(float(brake_p.values.max()), 1.0) if brake_p else 1.0

  def _lamp(self, side, t):
    """whether a turn signal lamp is lit: the car's own flashing if logged, else flashing from when the signal came on"""
    lamp = self.s[f'{side}_lamp']
    if lamp:
      return bool(lamp.at(t))
    sig = self.s[side]
    if not sig.at(t):
      return False
    i = np.searchsorted(sig.t, t, side='right') - 1
    off = np.flatnonzero(sig.values[:i + 1] < 0.5)
    on_since = sig.t[off[-1] + 1] if len(off) else sig.t[0]
    return (t - on_since) % BLINK_PERIOD < BLINK_ON

  def state(self, t, metric):
    """what the panel shows at route time t"""
    s = self.s
    gas, brake = bool(s['gas'].at(t)), bool(s['brake'].at(t))
    st = {
      'speed': s['v'].at(t) * (MS_TO_KPH if metric else MS_TO_MPH), 'unit': 'km/h' if metric else 'mph', 'a': s['a'].at(t),
      'gas': gas, 'brake': brake,
      'engaged': bool(s['engaged'].at(t)) if s['engaged'] else False, 'cruise': bool(s['cruise'].at(t)),
      'steer': s['steer'].at(t), 'left': self._lamp('left', t), 'right': self._lamp('right', t), 'brake_light': bool(s['brake_light'].at(t)),
    }
    if s['gas_pct']:
      pct = s['gas_pct'].at(t)
      st['gas_frac'], st['gas_text'] = pct / 100, f"{pct:.0f}%"
    else:
      st['gas_frac'], st['gas_text'] = float(gas), 'ON' if gas else 'off'
    if s['brake_p']:
      p = s['brake_p'].at(t)
      st['brake_frac'], st['brake_text'] = p / self.brake_max, f"{p:.0f}"
    else:
      st['brake_frac'], st['brake_text'] = float(brake), 'ON' if brake else 'off'
    return st

  def timeline(self, t):
    """the reaction as a stopwatch from the moment something was seen, or None before then. Every time counts from seen:
    elapsed (frozen at the end), the bar's phases, split marks as they're reached, and a summary of the phases so far"""
    r = self.reaction
    if r is None or t < r['seen']:
      return None
    seen, brake, stop = r['seen'], r['brake'], r['stop']
    end = stop if stop is not None else (brake if brake is not None else seen + REACTION_WINDOW)
    rel = min(t, end) - seen
    react = (brake if brake is not None else end) - seen

    phases = [(0.0, react, YELLOW)]
    if brake is not None and stop is not None:
      phases.append((react, stop - seen, RED))
    # nothing to lift off when the foot wasn't on the gas: say why instead of leaving out the split
    why = '' if r['gas_at_seen'] or r['braking_already'] else (' · cruise' if r['cruise_at_seen'] else ' · coasting')
    splits = [(0.0, f'seen 0.00{why}', YELLOW)]
    if r['gas_off'] is not None and t >= r['gas_off']:
      splits.append((r['gas_off'] - seen, f"off gas {r['gas_off'] - seen:.2f}", WHITE))
    if brake is not None and t >= brake:
      splits.append((react, 'already braking' if r['braking_already'] else f"brake {react:.2f}", RED))
    if stop is not None and t >= stop:
      splits.append((stop - seen, f"{'stop' if r['standstill'] else 'slowest'} {stop - seen:.2f} · {r['brake_dist']:.0f} m", WHITE))

    if brake is None:
      summary, color = ('reacting…' if t < end else f'no brake in {REACTION_WINDOW:.0f} s'), YELLOW
    elif t < brake:
      summary, color = 'reacting…', YELLOW
    elif stop is not None and t < stop:
      summary, color = f"reaction {react:.2f} s + braking…", RED
    else:
      summary, color = f"reaction {react:.2f} + braking {(stop or brake) - brake:.2f} s", WHITE
    return {'elapsed': rel, 'total': end - seen, 'phases': phases, 'splits': splits, 'summary': summary, 'color': color}

  def render(self, gui_app, font, t, metric):
    import raylib_nb as rl
    from openpilot.system.ui.lib.text_measure import measure_text_cached

    k = gui_app.width / 2160
    pad, size, big = int(24 * k), int(44 * k), int(110 * k)
    bg = rl.Color(0, 0, 0, 150)

    def color(c, a=255):
      return rl.Color(*c, a)

    def text(s, x, y, sz, c=WHITE):
      rl.draw_text_ex(font, s, rl.Vector2(x, y), sz, 0, color(c))
      return int(measure_text_cached(font, s, sz).x)

    def bar(label, x, y, w, h, frac, value_text, c, active):
      text(label, x, y, size, c if active else GRAY)
      bx = x + int(180 * k)
      rl.draw_rectangle(bx, y + int(6 * k), w, h, rl.Color(255, 255, 255, 40))
      rl.draw_rectangle(bx, y + int(6 * k), int(w * min(max(frac, 0.0), 1.0)), h, color(c, 255 if active else 110))
      text(value_text, bx + w + pad, y, size, WHITE if active else GRAY)

    st = self.state(t, metric)

    # panel, bottom left
    w, h = int(820 * k), int(540 * k)
    x0, y0 = pad, gui_app.height - h - pad
    rl.draw_rectangle(x0, y0, w, h, bg)
    x, y = x0 + pad, y0 + pad
    sw = text(f"{st['speed']:.0f}", x, y, big)
    text(st['unit'], x + sw + int(12 * k), y + big - size - int(10 * k), size, LIGHTGRAY)
    text(f"{st['a']:+.1f} m/s²", x + int(430 * k), y + big - size - int(10 * k), size, SALMON if st['a'] < -2 else LIGHTGRAY)
    y += big + int(16 * k)

    bar_w, bar_h = int(380 * k), int(34 * k)
    bar('GAS', x, y, bar_w, bar_h, st['gas_frac'], st['gas_text'], GREEN, st['gas'])
    y += size + int(20 * k)
    bar('BRAKE', x, y, bar_w, bar_h, st['brake_frac'], st['brake_text'], RED, st['brake'])
    y += size + int(28 * k)

    text(f"openpilot {'ENGAGED' if st['engaged'] else 'off'}", x, y, size, BLUE if st['engaged'] else GRAY)
    text(f"cruise {'on' if st['cruise'] else 'off'}", x + int(460 * k), y, size, WHITE if st['cruise'] else GRAY)
    y += size + int(18 * k)

    # steering wheel, turn signals, brake light
    r, cy = 34 * k, y + 36 * k
    cx = x + r
    rl.draw_ring(rl.Vector2(cx, cy), r - 7 * k, r, 0, 360, 48, color(WHITE))
    spokes, marker = wheel_lines(cx, cy, r - 3 * k, st['steer'])
    for x0, y0, x1, y1 in spokes:
      rl.draw_line_ex(rl.Vector2(x0, y0), rl.Vector2(x1, y1), 6 * k, color(WHITE))
    rl.draw_circle_v(rl.Vector2(*marker), 7 * k, color(YELLOW))
    text(f"{st['steer']:+.0f}°", int(cx + r + 16 * k), int(cy - size / 2), size, WHITE)
    for left, ax in ((True, x + 360 * k), (False, x + 720 * k)):
      on = st['left'] if left else st['right']
      for x0, y0, x1, y1 in arrow_lines(ax, cy, 52 * k, left):
        rl.draw_line_ex(rl.Vector2(x0, y0), rl.Vector2(x1, y1), 10 * k, color(GREEN if on else DARK))
    lamp = rl.Rectangle(x + 430 * k, cy - 16 * k, 220 * k, 32 * k)
    rl.draw_rectangle_rounded(lamp, 0.8, 8, color(RED if st['brake_light'] else DARK))
    y += int(84 * k)
    text(f"t {t:7.2f} s", x, y, size, LIGHTGRAY)

    # reaction stopwatch, bottom right
    tl = self.timeline(t)
    if tl is not None:
      bw, big_sz, small = int(1000 * k), int(76 * k), int(36 * k)
      bar_h = int(26 * k)
      box_h = 2 * pad + big_sz + int(16 * k) + bar_h + int(12 * k) + small
      x0, y0 = gui_app.width - bw - pad, gui_app.height - pad - box_h
      rl.draw_rectangle(x0, y0, bw, box_h, bg)
      x, y, w = x0 + pad, y0 + pad, bw - 2 * pad
      nw = text(f"{tl['elapsed']:.2f}", x, y, big_sz, tl['color'])
      text("s", x + nw + int(10 * k), y + big_sz - small - int(6 * k), small, GRAY)
      sw = int(measure_text_cached(font, tl['summary'], small).x)
      text(tl['summary'], x + w - sw, y + big_sz - small - int(6 * k), small, LIGHTGRAY)
      y += big_sz + int(16 * k)
      rl.draw_rectangle(x, y, w, bar_h, rl.Color(255, 255, 255, 40))
      for p0, p1, c in tl['phases']:
        x_a, x_b = x + int(w * p0 / tl['total']), x + int(w * min(p1, tl['elapsed']) / tl['total'])
        if x_b > x_a:
          rl.draw_rectangle(x_a, y, x_b - x_a, bar_h, color(c))
      y += bar_h + int(12 * k)
      centers = [x + w * at / tl['total'] for at, _, _ in tl['splits']]
      widths = [measure_text_cached(font, s, small).x for _, s, _ in tl['splits']]
      for (_, s, c), cx, lx in zip(tl['splits'], centers, place_labels(centers, widths, x, x + w, 16 * k), strict=True):
        rl.draw_rectangle(int(cx) - int(2 * k), y - int(10 * k), int(4 * k), int(8 * k), color(c))
        text(s, int(lx), y, small, c)


if __name__ == "__main__":
  import argparse
  parser = argparse.ArgumentParser(description="print what the clip driver overlay reads from a segment's log")
  parser.add_argument("log", help="rlog of one segment")
  parser.add_argument("segment", type=int, help="its segment number")
  parser.add_argument("start", type=float, help="route time, s")
  parser.add_argument("end", type=float, help="route time, s")
  parser.add_argument("--step", type=float, default=0.25)
  args = parser.parse_args()
  dump(load_driver_data([args.log], args.segment), args.start, args.end, args.step)
