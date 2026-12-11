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

# Mazda pedal signals on bus 0 that carState only has as booleans
MAZDA_GAS = (0x202, 39, 10, 0.1)  # ENGINE_DATA.PEDAL_GAS, %
MAZDA_BRAKE = (0x78, 25, 10, 1.0)  # BRAKE.BRAKE_PRESSURE, raw
MAZDA_BRAKE_RELEASED = 152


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
  data = {k: ([], []) for k in ('v', 'a', 'gas', 'brake', 'cruise', 'engaged', 'gas_pct', 'brake_p')}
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
      elif which == 'selfdriveState':
        add('engaged', t, m.selfdriveState.enabled)
      elif which == 'can' and brand == 'mazda':
        for c in m.can:
          if c.src != 0:
            continue
          for key, (addr, start, size, scale) in (('gas_pct', MAZDA_GAS), ('brake_p', MAZDA_BRAKE)):
            if c.address == addr:
              add(key, t, motorola(bytes(c.dat), start, size) * scale)

  series = {k: Series(*v) for k, v in data.items()}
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
  print(f"{'t':>8s} {'mph':>5s} {'a':>5s} {'gas':>3s} {'gas%':>5s} {'brk':>3s} {'brk_p':>5s} {'op':>2s} {'acc':>3s}")
  for t in np.arange(start, end, step):
    row = [t, series['v'].at(t) * MS_TO_MPH, series['a'].at(t)] + [series[k].at(t) for k in ('gas', 'gas_pct', 'brake', 'brake_p', 'engaged', 'cruise')]
    print("{:8.2f} {:5.1f} {:5.1f} {:3.0f} {:5.1f} {:3.0f} {:5.0f} {:2.0f} {:3.0f}".format(*row))


class DriverOverlay:
  def __init__(self, series, seen=None):
    self.s = series
    self.reaction = reaction(series, seen) if seen is not None else None
    brake_p = series['brake_p']
    self.brake_max = max(float(brake_p.values.max()), 1.0) if brake_p else 1.0

  def render(self, gui_app, font, t, metric):
    import raylib_nb as rl
    from openpilot.system.ui.lib.text_measure import measure_text_cached

    k = gui_app.width / 2160
    pad, size, big = int(24 * k), int(44 * k), int(110 * k)
    bg = rl.Color(0, 0, 0, 150)

    def text(s, x, y, sz, color=rl.WHITE):
      rl.draw_text_ex(font, s, rl.Vector2(x, y), sz, 0, color)
      return int(measure_text_cached(font, s, sz).x)

    def bar(label, x, y, w, h, frac, value_text, color, active):
      text(label, x, y, size, color if active else rl.GRAY)
      bx = x + int(180 * k)
      rl.draw_rectangle(bx, y + int(6 * k), w, h, rl.Color(255, 255, 255, 40))
      rl.draw_rectangle(bx, y + int(6 * k), int(w * min(max(frac, 0.0), 1.0)), h, color if active else rl.Color(color.r, color.g, color.b, 110))
      text(value_text, bx + w + pad, y, size, rl.WHITE if active else rl.GRAY)

    s = self.s
    v, a = s['v'].at(t), s['a'].at(t)
    gas, brake = bool(s['gas'].at(t)), bool(s['brake'].at(t))
    engaged, cruise = bool(s['engaged'].at(t)) if s['engaged'] else False, bool(s['cruise'].at(t))

    # panel, bottom left
    w, h = int(820 * k), int(450 * k)
    x0, y0 = pad, gui_app.height - h - pad
    rl.draw_rectangle(x0, y0, w, h, bg)
    x, y = x0 + pad, y0 + pad
    speed = v * (MS_TO_KPH if metric else MS_TO_MPH)
    sw = text(f"{speed:.0f}", x, y, big)
    text('km/h' if metric else 'mph', x + sw + int(12 * k), y + big - size - int(10 * k), size, rl.LIGHTGRAY)
    text(f"{a:+.1f} m/s²", x + int(430 * k), y + big - size - int(10 * k), size, rl.Color(255, 120, 100, 255) if a < -2 else rl.LIGHTGRAY)
    y += big + int(16 * k)

    bar_w, bar_h = int(380 * k), int(34 * k)
    green, red = rl.Color(70, 200, 90, 255), rl.Color(230, 60, 50, 255)
    if s['gas_pct']:
      pct = s['gas_pct'].at(t)
      bar('GAS', x, y, bar_w, bar_h, pct / 100, f"{pct:.0f}%", green, gas)
    else:
      bar('GAS', x, y, bar_w, bar_h, float(gas), 'ON' if gas else 'off', green, gas)
    y += size + int(20 * k)
    if s['brake_p']:
      p = s['brake_p'].at(t)
      bar('BRAKE', x, y, bar_w, bar_h, p / self.brake_max, f"{p:.0f}", red, brake)
    else:
      bar('BRAKE', x, y, bar_w, bar_h, float(brake), 'ON' if brake else 'off', red, brake)
    y += size + int(28 * k)

    op = 'ENGAGED' if engaged else 'off'
    text(f"openpilot {op}", x, y, size, rl.Color(80, 170, 255, 255) if engaged else rl.GRAY)
    text(f"cruise {'on' if cruise else 'off'}", x + int(460 * k), y, size, rl.WHITE if cruise else rl.GRAY)
    y += size + int(12 * k)
    text(f"t {t:7.2f} s", x, y, size, rl.LIGHTGRAY)

    if self.reaction is not None:
      self._render_reaction(rl, gui_app, text, k, pad, size, bg, t)

  def _render_reaction(self, rl, gui_app, text, k, pad, size, bg, t):
    r = self.reaction
    assert r is not None
    if t < r['seen']:
      return
    yellow, red, white = rl.Color(255, 210, 60, 255), rl.Color(230, 60, 50, 255), rl.WHITE
    lines = [(f"SEEN +{min(t, r['brake'] or np.inf) - r['seen']:.2f} s", yellow)]
    if r['gas_off'] is not None and t >= r['gas_off']:
      lines.append((f"off gas  {r['gas_off'] - r['seen']:.2f} s", white))
    if r['brake'] is not None and t >= r['brake']:
      label = 'already braking' if r['braking_already'] else f"BRAKE  {r['brake'] - r['seen']:.2f} s"
      lines.append((label, red))
    if r['stop'] is not None and t >= r['stop']:
      what = 'STOPPED' if r['standstill'] else 'slowest'
      lines.append((f"{what}  {r['stop'] - r['brake']:.1f} s / {r['brake_dist']:.1f} m after brake", white))

    x0, y0 = gui_app.width - int(1000 * k) - pad, gui_app.height - pad - len(lines) * (size + int(14 * k)) - 2 * pad
    rl.draw_rectangle(x0, y0, int(1000 * k), gui_app.height - pad - y0, bg)
    y = y0 + pad
    for s, color in lines:
      text(s, x0 + pad, y, size, color)
      y += size + int(14 * k)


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
