import math

import raylib_nb as rl
from openpilot.selfdrive.ui.mici.onroad.fuel import FuelTracker, L_PER_GAL, instant_mpg, trip_a_mpg
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

FONT_SIZE = 16  # unifont's native size, so it stays crisp
LINE_HEIGHT = 17
PAD = 6
TANK_L = 56.0
FUEL_RATE_WINDOW = 5.0  # s, the counter is coarse: ~1.5 counts/s at idle
GEAR_NAMES = {-1: "?", 0: "P", 14: "R", 15: "shift"}


class MazdaDebugOverlay(Widget):
  """Text readout of the Mazda CAN fields under investigation, for checking them against the car while driving"""
  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.UNIFONT)
    self._fuel = FuelTracker(FUEL_RATE_WINDOW)
    self._lines: list[str] = []

  def _reset(self):
    self._lines = []
    self._fuel.reset()

  def _update_state(self):
    if not (ui_state.mazda_debug_overlay and ui_state.started and ui_state.received_since_started('mazdaDebug')):
      self._reset()
      return

    md = ui_state.sm['mazdaDebug']
    v_ego = ui_state.sm['carState'].vEgo
    now = rl.get_time()

    # fuel used counter: its rate is the fuel flow, its total since the drive started the trip's fuel
    if ui_state.sm.updated['mazdaDebug']:
      self._fuel.update(now, md.fuelCounter, md.distanceCounter)
    rate = self._fuel.rate(now)
    lph = self._fuel.lph(now)

    gear = GEAR_NAMES.get(md.gear, f"D{md.gear}")
    rpm_kph = f"{md.rpm / (v_ego * 3.6):5.1f}/kmh" if v_ego > 3 else ""
    lines = [f"gear {gear:5s} {md.rpm:5.0f}rpm {rpm_kph}"]
    if md.fuelLeftL >= 0:
      lines.append(f"fuel {md.fuelLeftL:5.2f}L {md.fuelLeftL / TANK_L:4.0%} {md.fuelLeftL / L_PER_GAL:4.2f}gal")
    if md.rangeMi >= 0:
      lines.append(f"range {md.rangeMi:3d}mi")
    mpg = instant_mpg(v_ego, lph)
    inst = f"{mpg:4.1f}mpg" if mpg is not None else "  - mpg"
    lines.append(f"420  fuel {md.fuelCounter:3d} dist {md.distanceCounter:3d} {rate:4.1f}/s")
    lines.append(f"now  {inst} {lph:4.1f}L/h")
    # the car's own trip A average (0x4f3), exactly what the cluster shows: L/100km x0.01, 0xfffe right after a reset
    avg = trip_a_mpg(md.tripAvgRaw)
    trip_a = f"{avg:4.1f}mpg" if avg is not None else " --.-"
    lines.append(f"A    {trip_a}")
    lines.append(f"trip {self._fuel.trip_mpg:4.1f}mpg {self._fuel.trip_m / 1609.344:4.1f}mi {self._fuel.trip_l:4.2f}L")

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
