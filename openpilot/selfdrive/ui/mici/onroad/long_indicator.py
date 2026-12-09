import math
import os

import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, blend_colors
from openpilot.selfdrive.ui.mici.onroad.fuel import MPG_CAP, FuelTracker, instant_mpg, trip_a_mpg
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# bar: a strip on the side panel's edge, dot: a dot moving on that strip instead of filling it, dial: in the speed dial's spot
ECO_STYLE = os.getenv("ECO_STYLE", "bar")
ECO_DOT_RADIUS = 5
ECO_WINDOW = 4.0  # s of fuel counts per reading, the counter is coarse
ECO_RADIUS, ECO_THICKNESS = 22, 5  # the speed dial icon is 56x48
ECO_START, ECO_SWEEP = 150, 240  # degrees, clockwise from bottom left round to bottom right: open at the bottom
ECO_BAR_WIDTH, ECO_BAR_MARGIN = 4, 16  # px, along the side panel's right edge, clear of the rounded corners
# the bar is relative to trip A's average, like Subaru's ECO gauge: the middle is the average, the top twice it
ECO_BAR_TOP = 2.  # x the average
ECO_BLEND = 0.1  # of the bar's height around the middle, where the fill turns from white to green
ECO_AVG_FONT_SIZE, ECO_AVG_Y = 22, 79  # the average's number, between the DMoji (to ~62 px) and the speed dial (from ~96)


class LongIndicator(Widget):
  def __init__(self):
    super().__init__()
    self._icons = [(self._texture('car', 40, 31), 96), (self._texture('distance_1', 33, 8), 123),
                   (self._texture('distance_2', 40, 9), 138), (self._texture('distance_3', 48, 10), 155)]
    self._lit_filters = [FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps) for _ in self._icons]
    self._alpha_filter = FirstOrderFilter(np.zeros(2), 0.05, 1 / gui_app.target_fps)
    self._status = StatusFade(0.1)
    self._txt_speed_dial = self._texture('speed_dial', 56, 48)
    self._should_draw = self._has_lead = False
    # eco dial: the speed dial's spot shows instant mpg on a ring, with a tick at trip A's average
    self._fuel = FuelTracker(ECO_WINDOW)
    self._eco_mpg = FirstOrderFilter(0.0, 0.5, 1 / gui_app.target_fps)
    self._eco_stopped = FirstOrderFilter(0.0, 0.3, 1 / gui_app.target_fps)  # the average's number only shows when stopped
    self._eco_avg: float | None = None
    self._eco = False
    self._font = gui_app.font(FontWeight.SEMI_BOLD)

  @staticmethod
  def _texture(name: str, width: int, height: int) -> rl.Texture:
    return gui_app.texture(f'icons_mici/longitudinal/{name}.png', width, height, keep_aspect_ratio=False)

  def set_should_draw(self, should_draw: bool):
    self._should_draw = should_draw

  def set_has_lead(self, has_lead: bool):
    self._has_lead = has_lead

  def _update_state(self):
    self._eco = ui_state.show_eco_dial and ui_state.started and ui_state.received_since_started('mazdaDebug')
    if not self._eco:
      self._fuel.reset()
      self._eco_mpg.x = self._eco_stopped.x = 0.
      return
    md = ui_state.sm['mazdaDebug']
    now = rl.get_time()
    if ui_state.sm.updated['mazdaDebug']:
      self._fuel.update(now, md.fuelCounter, md.distanceCounter)
    mpg = instant_mpg(ui_state.sm['carState'].vEgo, self._fuel.lph(now))
    self._eco_mpg.update(0. if mpg is None else mpg)  # empty while stopped
    self._eco_stopped.update(ui_state.sm['carState'].vEgo < 0.3)
    self._eco_avg = trip_a_mpg(md.tripAvgRaw)

  def _render(self, rect: rl.Rectangle) -> None:
    long = ui_state.has_longitudinal_control
    dial_alpha, icons_alpha = self._alpha_filter.update(np.array([not long, long]) * self._should_draw).tolist()
    disengaged = self._status.weight(UIStatus.DISENGAGED)
    dial_rect = rl.Rectangle(rect.x - 2, rect.y, rect.width, rect.height)
    dial_lit = (0.9 - (0.9 - DIMMED_ICON_ALPHA) * disengaged) * dial_alpha
    if self._eco and ECO_STYLE == "dial":
      self._draw_eco_dial(dial_rect, dial_lit)
    else:
      self._draw_centered(self._txt_speed_dial, dial_rect, 120, dial_lit)
      if self._eco and ECO_STYLE in ("bar", "dot"):
        self._draw_eco_bar(rect, dial_lit)

    live = ui_state.started and ui_state.received_since_started('selfdriveState')
    personality = ui_state.sm['selfdriveState'].personality.raw if live else ui_state.personality_param
    lit_alpha = 0.9 + (0.63 - 0.9) * disengaged
    for i, ((txt, y), f) in enumerate(zip(self._icons, self._lit_filters, strict=True)):
      lit = f.update(self._has_lead if i == 0 else i <= personality + 1)
      self._draw_centered(txt, rect, y, (0.35 + (lit_alpha - 0.35) * lit) * icons_alpha)

  def _draw_eco_dial(self, rect: rl.Rectangle, alpha: float) -> None:
    """a ring open at the bottom, filled clockwise with instant mpg from 0 to MPG_CAP, ticked at trip A's average"""
    if alpha < 1e-2:
      return
    center = rl.Vector2(rect.x + rect.width / 2, rect.y + 120)
    inner, outer = ECO_RADIUS - ECO_THICKNESS, ECO_RADIUS
    rl.draw_ring(center, inner, outer, ECO_START, ECO_START + ECO_SWEEP, 48, rl.Color(255, 255, 255, round(255 * 0.25 * alpha)))
    fill = min(max(self._eco_mpg.x / MPG_CAP, 0.), 1.)
    if fill > 1e-3:
      rl.draw_ring(center, inner, outer, ECO_START, ECO_START + ECO_SWEEP * fill, 48, rl.Color(255, 255, 255, round(255 * alpha)))
    if self._eco_avg is not None:
      a = math.radians(ECO_START + ECO_SWEEP * min(self._eco_avg / MPG_CAP, 1.))
      p0 = rl.Vector2(center.x + math.cos(a) * (inner - 3), center.y + math.sin(a) * (inner - 3))
      p1 = rl.Vector2(center.x + math.cos(a) * (outer + 3), center.y + math.sin(a) * (outer + 3))
      rl.draw_line_ex(p0, p1, 2, rl.Color(0, 255, 38, round(255 * alpha)))

  def _draw_eco_bar(self, rect: rl.Rectangle, alpha: float) -> None:
    """a thin strip up the side panel's right edge, filled bottom up with instant mpg: the middle line is trip A's
    average and the top twice it, green while beating the average. The average's number shows only when stopped"""
    if alpha < 1e-2:
      return
    x = rect.x + rect.width - ECO_BAR_WIDTH - 2
    top, bottom = rect.y + ECO_BAR_MARGIN, rect.y + rect.height - ECO_BAR_MARGIN
    rl.draw_rectangle_rec(rl.Rectangle(x, top, ECO_BAR_WIDTH, bottom - top), rl.Color(255, 255, 255, round(255 * 0.25 * alpha)))
    white, green = rl.Color(255, 255, 255, round(255 * alpha)), rl.Color(0, 255, 38, round(255 * alpha))
    # without an average yet (just after a trip A reset) fall back to the cluster's 0-80 scale
    full = ECO_BAR_TOP * self._eco_avg if self._eco_avg is not None else MPG_CAP
    fill = min(max(self._eco_mpg.x / full, 0.), 1.)
    better = 0. if self._eco_avg is None else min(max((fill - 0.5) / ECO_BLEND + 0.5, 0.), 1.)
    h = (bottom - top) * fill
    if ECO_STYLE == "dot":
      rl.draw_circle_v(rl.Vector2(x + ECO_BAR_WIDTH / 2, bottom - h), ECO_DOT_RADIUS, blend_colors(white, green, better))
    elif fill > 1e-3:
      rl.draw_rectangle_rec(rl.Rectangle(x, bottom - h, ECO_BAR_WIDTH, h), blend_colors(white, green, better))
    if self._eco_avg is not None:
      y = (top + bottom) / 2
      rl.draw_line_ex(rl.Vector2(x - 3, y), rl.Vector2(x + ECO_BAR_WIDTH + 1, y), 2, green)
      number_alpha = 0.9 * alpha * self._eco_stopped.x
      if number_alpha > 1e-2:
        text = f"{self._eco_avg:.0f}"
        size = measure_text_cached(self._font, text, ECO_AVG_FONT_SIZE)
        rl.draw_text_ex(self._font, text, rl.Vector2(x - 4 - size.x, rect.y + ECO_AVG_Y - size.y / 2), ECO_AVG_FONT_SIZE, 0,
                        rl.Color(255, 255, 255, round(255 * number_alpha)))

  @staticmethod
  def _draw_centered(texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float) -> None:
    pos = rl.Vector2(rect.x + (rect.width - texture.width) / 2, rect.y + y - texture.height / 2)
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha)))
