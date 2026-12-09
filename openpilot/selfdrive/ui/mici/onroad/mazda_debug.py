import math
from collections import deque

import raylib_nb as rl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

FONT_SIZE = 16  # unifont's native size, so it stays crisp
LINE_HEIGHT = 17
PAD = 6
TANK_L, L_PER_GAL = 56.0, 3.785
FUEL_RATE_WINDOW = 5.0  # s, the counter is coarse: ~1.5 counts/s at idle
GEAR_NAMES = {-1: "?", 0: "P", 14: "R", 15: "shift"}
# 0x420's counters, fit to trip A's own average in 0x4f3 (updated once a minute). On three drives the fuel/distance ratio
# was 0.9939, 0.995 and 0.9968 mL per m and reproduced the cluster's average to 0.03 mpg, so the cluster uses these same
# counters: byte1 distance 0.2 m, byte2 fuel 0.1991 mL per count. Not both exactly 0.2, the ratio sits 0.5% under 1
ML_PER_COUNT = 0.1991
M_PER_DIST_COUNT = 0.2
# faster than this is a counter jump (replay seek, glitch), not fuel or distance
MAX_FUEL_COUNTS_PER_S = 60e3 / 3600 / ML_PER_COUNT  # 60 L/h
MAX_DIST_COUNTS_PER_S = 70 / M_PER_DIST_COUNT  # 70 m/s
MPG_CAP = 80  # like the cluster's gauge
MS_TO_MPH = 2.237


class MazdaDebugOverlay(Widget):
  """Text readout of the Mazda CAN fields under investigation, for checking them against the car while driving"""
  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.UNIFONT)
    self._fuel_window: deque[tuple[float, int]] = deque()
    self._lines: list[str] = []
    self._last: tuple[float, int, int] | None = None
    self._trip_fuel_counts = 0
    self._trip_m = 0.

  def _reset(self):
    self._lines = []
    self._fuel_window.clear()
    self._last = None
    self._trip_fuel_counts, self._trip_m = 0, 0.

  def _update_state(self):
    if not (ui_state.mazda_debug_overlay and ui_state.started and ui_state.received_since_started('mazdaDebug')):
      self._reset()
      return

    md = ui_state.sm['mazdaDebug']
    v_ego = ui_state.sm['carState'].vEgo
    now = rl.get_time()

    # fuel used counter: its rate is the fuel flow, its total since the drive started the trip's fuel
    if ui_state.sm.updated['mazdaDebug'] and md.fuelCounter >= 0:
      if self._last is not None:
        dt = min(now - self._last[0], 1.)
        steps = (md.fuelCounter - self._last[1]) % 256
        # an engine can't burn more than ~60 L/h: anything faster is the counter jumping, not fuel
        if steps <= MAX_FUEL_COUNTS_PER_S * dt + 2:
          self._trip_fuel_counts += steps
          self._fuel_window.append((now, steps))
        # trip distance from the car's own distance counter, like the cluster's trip A
        dist_steps = (md.distanceCounter - self._last[2]) % 256
        if dist_steps <= MAX_DIST_COUNTS_PER_S * dt + 2:
          self._trip_m += dist_steps * M_PER_DIST_COUNT
      self._last = (now, md.fuelCounter, md.distanceCounter)
    while self._fuel_window and now - self._fuel_window[0][0] > FUEL_RATE_WINDOW:
      self._fuel_window.popleft()
    rate = sum(s for _, s in self._fuel_window) / FUEL_RATE_WINDOW if self._fuel_window else 0.  # steps/s
    lph = rate * ML_PER_COUNT * 3600 / 1e3

    gear = GEAR_NAMES.get(md.gear, f"D{md.gear}")
    rpm_kph = f"{md.rpm / (v_ego * 3.6):5.1f}/kmh" if v_ego > 3 else ""
    lines = [f"gear {gear:5s} {md.rpm:5.0f}rpm {rpm_kph}"]
    if md.fuelLeftL >= 0:
      lines.append(f"fuel {md.fuelLeftL:5.2f}L {md.fuelLeftL / TANK_L:4.0%} {md.fuelLeftL / L_PER_GAL:4.2f}gal")
    if md.rangeMi >= 0:
      lines.append(f"range {md.rangeMi:3d}mi")
    gph = lph / L_PER_GAL
    inst = f"{min(v_ego * MS_TO_MPH / gph, MPG_CAP):4.1f}mpg" if v_ego > 1 and gph > 1e-3 else \
           f"{MPG_CAP:4.1f}mpg" if v_ego > 1 else "  - mpg"
    trip_l = self._trip_fuel_counts * ML_PER_COUNT / 1e3
    trip_mpg = (self._trip_m / 1609.) / (trip_l / L_PER_GAL) if trip_l > 0.01 else 0.
    lines.append(f"420  fuel {md.fuelCounter:3d} dist {md.distanceCounter:3d} {rate:4.1f}/s")
    lines.append(f"now  {inst} {lph:4.1f}L/h")
    # the car's own trip A average (0x4f3), exactly what the cluster shows: L/100km x0.01, 0xfffe right after a reset
    trip_a = f"{235.215 / (md.tripAvgRaw * 0.01):4.1f}mpg" if 0 < md.tripAvgRaw < 0x8000 else " --.-"
    lines.append(f"A    {trip_a}")
    lines.append(f"trip {trip_mpg:4.1f}mpg {self._trip_m / 1609.:4.1f}mi {trip_l:4.2f}L")

    # in-lane lead: the closest track within 2 m of our lane
    lead = min(((t.dist * math.cos(math.radians(t.angle)), t) for t in md.radarTracks
                if abs(t.dist * math.sin(math.radians(t.angle))) < 2.0), default=None, key=lambda x: x[0])
    if lead is not None:
      gap = f"{lead[0] / v_ego:4.1f}s" if v_ego > 3 else ""
      lines.append(f"lead {lead[0]:5.1f}m {lead[1].vRel:+5.1f}m/s {gap}")
    if md.radarTracks:
      lines.append("trk  " + " ".join(f"{t.dist:.0f}@{t.angle:+.0f}" for t in md.radarTracks))
    self._lines = lines

  def _render(self, rect: rl.Rectangle) -> None:
    if not self._lines:
      return
    width = max(measure_text_cached(self._font, line, FONT_SIZE).x for line in self._lines) + 2 * PAD
    height = len(self._lines) * LINE_HEIGHT + 2 * PAD
    # top right, clear of the speed in the top left and the confidence ball on the right edge
    box = rl.Rectangle(rect.x + rect.width - width - 48, rect.y + 8, width, height)
    rl.draw_rectangle_rounded(box, 0.1, 6, rl.Color(0, 0, 0, 160))
    for i, line in enumerate(self._lines):
      rl.draw_text_ex(self._font, line, rl.Vector2(box.x + PAD, box.y + PAD + i * LINE_HEIGHT), FONT_SIZE, 0,
                      rl.Color(255, 255, 255, 230))
