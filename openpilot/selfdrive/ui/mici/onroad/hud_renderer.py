import math
import numpy as np
import raylib_nb as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, glow_highlight_texture
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import SHADOW_ALPHA, SHADOW_OFFSET, SHADOW_SIGMA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade, lerp_color
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.mici.onroad.accel_bar import AccelBar
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus, ChestnutState
from openpilot.system.ui.lib.application import gui_app, FontWeight, FONT_SCALE
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter


# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds
WHEEL_SIZE = 52
WHEEL_WHITE = rl.Color(255, 255, 255, 255)
WHEEL_GREEN = rl.Color(0, 255, 64, 255)
WHEEL_ORANGE = rl.Color(255, 115, 0, 255)


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 112
  speed_unit: int = 36
  max_speed: int = 36
  set_speed: int = 112
  personality: int = 72
  mpg_decimal: int = 44


FONT_SIZES = FontSizes()
# Inter's baseline sits this far down a line of text, as a share of the font size (hhea ascent / (ascent - descent)).
# Text is drawn FONT_SCALE bigger than asked (see gui_app._patch_text_functions), so the baseline is too
INTER_BASELINE = 2728 / (2728 + 680) * FONT_SCALE
FUEL_PUMP_SIZE = 0.65  # x the unit text's size
STOPPED_MPG_FIELDS = (None, 'driveAvgMpg', 'tripAvgMpg')  # mazdaFuel field by StoppedMpg: off, this drive, trip A
MPG_PEEK_S = 5.  # how long a double press of distance+ at 4 bars shows the mpg while driving
# Inter's blank margin beside each glyph's ink, as a share of the font size: Bold digits' right, SemiBold digits' left
# and the SemiBold dot's either side. For spacing the mpg's decimal by what's visible
INTER_BOLD_DIGIT_RSB = dict(zip('0123456789', (0.05, 0.114, 0.053, 0.052, 0.044, 0.048, 0.05, 0.047, 0.048, 0.048), strict=True))
INTER_SEMI_BOLD_DIGIT_LSB = dict(zip('0123456789', (0.053, 0.054, 0.06, 0.059, 0.051, 0.066, 0.053, 0.042, 0.053, 0.055), strict=True))
INTER_SEMI_BOLD_DOT_BEARING = 0.067
MPG_DECIMAL_GAP = 5  # px of empty space either side of the dot
SHADOW_PAD = 3 * SHADOW_SIGMA
_text_shadows: dict[tuple, np.ndarray] = {}


def _text_shadow(font: rl.Font, text: str, size: int, clip: rl.Rectangle) -> np.ndarray:
  """Blurred alpha of the text at 1x, outside the text. Read back from the screen, which is then restored"""
  rl.cpu.target_raylib()
  screen = rl.cpu.screen()
  k = screen.shape[1] // gui_app.width
  text_size = measure_text_cached(font, text, size)
  w, h = min(int(text_size.x) + 1, gui_app.width), min(int(text_size.y) + 1, gui_app.height)
  region = screen[screen.shape[0] - h * k:, :w * k]
  saved = region.copy()
  region[:] = 0
  rl.begin_scissor_mode(0, 0, w, h)
  rl.draw_text_ex(font, text, rl.Vector2(0, 0), size, 0, rl.WHITE)
  rl.cpu.target_raylib()
  rl.begin_scissor_mode(int(clip.x), int(clip.y), int(clip.width), int(clip.height))
  alpha = np.pad(region[::-1, :, 0].reshape(h, k, w, k).mean(axis=(1, 3)) / 255, SHADOW_PAD)
  region[:] = saved

  ys, xs = (np.arange(n) for n in alpha.shape)
  shadow = np.exp(-np.subtract.outer(ys, ys) ** 2 / (2 * SHADOW_SIGMA ** 2)) @ alpha @ np.exp(-np.subtract.outer(xs, xs) ** 2 / (2 * SHADOW_SIGMA ** 2))
  shadow *= (1 - np.roll(alpha, -SHADOW_OFFSET, axis=0)) / (2 * math.pi * SHADOW_SIGMA ** 2)
  return np.ascontiguousarray(np.rint(255 * shadow), dtype=np.uint8)


def _draw_text(font: rl.Font, text: str, pos: rl.Vector2, size: int, alpha: float, clip: rl.Rectangle) -> None:
  key = (font.texture.id, text, size)
  if key not in _text_shadows:
    _text_shadows[key] = _text_shadow(font, text, size, clip)
  shadow = _text_shadows[key]
  h, w = shadow.shape
  rl.cpu.target_raylib()
  rl.cpu.blit(shadow, w, h, w, True, rl.Rectangle(0, 0, w, h), rl.Rectangle(pos.x - SHADOW_PAD, pos.y - SHADOW_PAD + SHADOW_OFFSET, w, h),
              rl.Vector2(0, 0), 0.0, rl.Color(0, 0, 0, int(255 * SHADOW_ALPHA * alpha)), True)
  rl.draw_text_ex(font, text, pos, size, 0, rl.Color(255, 255, 255, int(255 * 0.9 * alpha)))


def _draw_trip_badge(font: rl.Font, letter: str, pos: rl.Vector2, h: float, alpha: float) -> None:
  """letter in a rounded square h tall at pos (top left), like the cluster's trip A, shadowed like the text"""
  size = round(h * 0.7)
  text = measure_text_cached(font, letter, size)
  for (dx, dy), color in (((0, SHADOW_OFFSET), rl.Color(0, 0, 0, round(255 * 0.5 * alpha))),
                          ((0, 0), rl.Color(255, 255, 255, round(255 * 0.9 * alpha)))):
    rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(pos.x + dx, pos.y + dy, h, h), 0.3, 8, max(2., h * 0.1), color)
    rl.draw_text_ex(font, letter, rl.Vector2(pos.x + dx + (h - text.x) / 2, pos.y + dy + (h - text.y) / 2), size, 0, color)


def _draw_fuel_pump(pos: rl.Vector2, h: float, alpha: float) -> None:
  """a small fuel pump h tall at pos (top left): body with a window, hose and nozzle, shadowed like the text"""
  w = h * 0.55
  for (dx, dy), color in (((0, SHADOW_OFFSET), rl.Color(0, 0, 0, round(255 * 0.5 * alpha))),
                          ((0, 0), rl.Color(255, 255, 255, round(255 * 0.9 * alpha)))):
    x, y = pos.x + dx, pos.y + dy
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 0.25, 4, color)  # body
    rl.draw_line_ex(rl.Vector2(x + w, y + h * 0.3), rl.Vector2(x + w + h * 0.22, y + h * 0.42), max(2., h * 0.08), color)  # hose
    rl.draw_line_ex(rl.Vector2(x + w + h * 0.22, y + h * 0.42), rl.Vector2(x + w + h * 0.22, y + h * 0.8), max(2., h * 0.08), color)
    rl.draw_rectangle_rec(rl.Rectangle(x + w + h * 0.12, y + h * 0.1, h * 0.16, h * 0.22), color)  # nozzle
  # the window, cut out of the body
  rl.draw_rectangle_rec(rl.Rectangle(pos.x + w * 0.2, pos.y + h * 0.15, w * 0.6, h * 0.28), rl.Color(0, 0, 0, round(255 * 0.6 * alpha)))


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self._personality = ''
    self._show_personality = False
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False
    self._chestnut_fade_time: float = 0

    self._can_draw_top_icons = True
    self._show_wheel_critical = False

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._torque_bar = TorqueBar()
    self._accel_bar = AccelBar()

    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/wheel.png', WHEEL_SIZE, WHEEL_SIZE)
    self._txt_wheel_highlight = glow_highlight_texture('icons_mici/wheel.png', WHEEL_SIZE)
    self._txt_chestnut: rl.Texture = gui_app.texture('icons_mici/chestnut.png', 48, 36)
    self._txt_chestnut_green: rl.Texture = gui_app.texture('icons_mici/chestnut_green.png', 48, 36)
    self._txt_chestnut_orange: rl.Texture = gui_app.texture('icons_mici/chestnut_orange.png', 61, 36)
    self._chestnut_icon: rl.Texture | None = None
    self._status = StatusFade(0.1)
    self._wheel_critical_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._wheel_angle_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._set_speed_alpha = 0.0
    self._current_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._stopped_mpg_filter = FirstOrderFilter(0.0, 0.3, 1 / gui_app.target_fps)
    self._stopped_mpg = 0.
    self._stopped_mpg_field: str | None = None
    self._mpg_peek_count = 0
    self._mpg_peek_until = 0.
    self._current_speed_alpha = 0.0
    self._personality_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._chestnut_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_torque_bar_hidden(self, hidden: bool):
    self._torque_bar.set_hidden(hidden)
    self._accel_bar.set_hidden(hidden)

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    # whether we're drawing any top icons currently
    return bool(max(self._set_speed_alpha, self._current_speed_alpha) > 1e-2)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    personality = str(sm['selfdriveState'].personality) if ui_state.received_since_started("selfdriveState") else ''
    if self._personality and personality != self._personality:
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = True
    self._personality = personality
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    car_state = sm['carState']

    set_speed = car_state.vCruiseCluster
    engaged = sm['selfdriveState'].enabled
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = False
    if self._engaged and not engaged:
      self._set_speed_changed_time = 0
    if engaged != self._engaged:
      self._chestnut_fade_time = rl.get_time() if engaged else 0
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""

    # drawn first so it never covers the torque bar
    self._accel_bar.set_torque(self._torque_bar.torque)
    self._accel_bar.render(rect)
    self._torque_bar.render(rect)

    if self.is_cruise_set:
      self._draw_set_speed(rect)

    if ui_state.show_vehicle_speed:
      self._draw_current_speed(rect)

    self._draw_model_source(rect)

  def render_steering_wheel(self, rect: rl.Rectangle) -> None:
    """Draw the steering wheel centered at the bottom of rect, after render() has updated state."""
    self._draw_steering_wheel(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    loading = ui_state.chestnut_state == ChestnutState.LOADING
    if loading:
      icon = self._txt_chestnut
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0))
    elif ui_state.chestnut_state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED):
      icon = self._txt_chestnut_orange
      opacity = 1.0
    elif ui_state.chestnut_state == ChestnutState.ACTIVE:
      icon = self._txt_chestnut_green
      opacity = 1.0
    else:
      return

    if icon is not self._chestnut_icon:
      self._chestnut_fade_time = rl.get_time()
      self._chestnut_icon = icon
    visible = loading or rl.get_time() - self._chestnut_fade_time < SET_SPEED_PERSISTENCE
    alpha = self._chestnut_alpha_filter.update(visible)
    if alpha < 1e-2:
      return

    pos = rl.Vector2(rect.x + 14, rect.y + rect.height - 10 - icon.height)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * opacity * alpha)))

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    engaged = self._status.weight(UIStatus.ENGAGED)
    critical = self._wheel_critical_filter.update(self._show_wheel_critical) * engaged
    status_color = self._status.color({UIStatus.ENGAGED: WHEEL_GREEN, UIStatus.OVERRIDE: WHEEL_WHITE, UIStatus.DISENGAGED: WHEEL_WHITE})
    wheel_color = lerp_color(status_color, WHEEL_ORANGE, critical)
    wheel_txt = self._txt_wheel

    # pos
    pos_x = int(rect.x + rect.width / 2)
    pos_y = int(rect.y + rect.height - 10 - wheel_txt.height / 2)
    # ease between the live angle and rest on ignition changes; carState keeps its last angle once stopped
    rotation = -ui_state.sm['carState'].steeringAngleDeg * self._wheel_angle_filter.update(ui_state.started and ui_state.received_since_started('carState'))

    alpha = 255 * (1 - (1 - DIMMED_ICON_ALPHA) * self._status.weight(UIStatus.DISENGAGED))
    rl.draw_texture_pro(wheel_txt, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(wheel_color.r, wheel_color.g, wheel_color.b, int(alpha)))
    rl.draw_texture_pro(self._txt_wheel_highlight, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(255, 255, 255, int(alpha * engaged)))

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    visible = 0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE and self._can_draw_top_icons
    engaged = 1 - self._status.weight(UIStatus.DISENGAGED)
    alpha = self._set_speed_alpha_filter.update(visible and not self._show_personality) * engaged
    personality_alpha = self._personality_alpha_filter.update(visible and self._show_personality)
    self._set_speed_alpha = max(alpha, personality_alpha)

    if personality_alpha > 1e-2:
      _draw_text(self._font_bold, tr(self._personality), rl.Vector2(rect.x + 17, rect.y + 6), FONT_SIZES.personality, personality_alpha, rect)
      _draw_text(self._font_semi_bold, tr("driving personality"), rl.Vector2(rect.x + 17, rect.y + 88), FONT_SIZES.max_speed, personality_alpha, rect)
    if alpha < 1e-2:
      return

    x = rect.x
    y = rect.y

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    _draw_text(self._font_display, set_speed_text, rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4), FONT_SIZES.set_speed, alpha, rect)
    _draw_text(self._font_semi_bold, tr("MAX"), rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 7 + 4), FONT_SIZES.max_speed, alpha, rect)

  def _mpg_peeking(self) -> bool:
    if ui_state.received_since_started('mazdaFuel'):
      count = ui_state.sm['mazdaFuel'].peekCount
      if count > self._mpg_peek_count:  # card restarts it from 0 each drive
        self._mpg_peek_until = rl.get_time() + MPG_PEEK_S
      self._mpg_peek_count = count
    return rl.get_time() < self._mpg_peek_until

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit in the set speed's spot, swapping out while the set speed or personality shows."""
    showing_set_speed = self.is_cruise_set and 0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE
    alpha = self._current_speed_alpha_filter.update(self._can_draw_top_icons and not showing_set_speed)
    if self.is_cruise_set:
      alpha *= 1 - self._set_speed_alpha
    self._current_speed_alpha = alpha
    peeking = self._mpg_peeking()
    if alpha < 1e-2:
      return

    # stopped, the speed reads 0 and says nothing: show an average mpg there instead,
    # and while driving for a few seconds when asked, falling back to the other average if the chosen one has none yet
    avg = None
    field = STOPPED_MPG_FIELDS[ui_state.stopped_mpg] if 0 <= ui_state.stopped_mpg < len(STOPPED_MPG_FIELDS) else None
    fields = [field] if field else []
    if peeking:
      fields += [f for f in STOPPED_MPG_FIELDS[1:] if f != field]
    if ui_state.received_since_started('mazdaFuel'):
      for f in fields:
        if avg := getattr(ui_state.sm['mazdaFuel'], f) or None:  # 0: no average yet
          field = f
          break
    stopped = self._stopped_mpg_filter.update(avg is not None and (ui_state.sm['carState'].vEgo < 0.3 or peeking))
    if avg is not None:
      self._stopped_mpg, self._stopped_mpg_field = avg, field

    speed_text = str(round(self.speed))
    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    value_pos = rl.Vector2(rect.x + 13 + 4, rect.y + 3 - 8 - 3 + 4)
    unit_pos = rl.Vector2(rect.x + 25, rect.y + FONT_SIZES.current_speed - 7 + 4)
    if (a := alpha * (1 - stopped)) > 1e-2:
      _draw_text(self._font_display, speed_text, value_pos, FONT_SIZES.current_speed, a, rect)
      _draw_text(self._font_semi_bold, unit_text, unit_pos, FONT_SIZES.speed_unit, a, rect)
    if (a := alpha * stopped) > 1e-2:
      # a small decimal and a fuel pump before the unit, so it can't pass for the speed
      whole, decimal = f"{self._stopped_mpg:.1f}".split(".")
      _draw_text(self._font_display, whole, value_pos, FONT_SIZES.current_speed, a, rect)
      whole_w = measure_text_cached(self._font_display, whole, FONT_SIZES.current_speed).x
      # the decimal and the pump sit on the baselines of the number and of "mpg"
      decimal_y = value_pos.y + INTER_BASELINE * (FONT_SIZES.current_speed - FONT_SIZES.mpg_decimal)
      # spaced by ink, not by the glyphs' boxes: their built-in side margins differ, so the dot looked closer to the decimal
      big, small = FONT_SIZES.current_speed * FONT_SCALE, FONT_SIZES.mpg_decimal * FONT_SCALE
      dot_x = value_pos.x + whole_w - INTER_BOLD_DIGIT_RSB[whole[-1]] * big + MPG_DECIMAL_GAP - INTER_SEMI_BOLD_DOT_BEARING * small
      _draw_text(self._font_semi_bold, ".", rl.Vector2(dot_x, decimal_y), FONT_SIZES.mpg_decimal, a, rect)
      dot_ink_end = dot_x + measure_text_cached(self._font_semi_bold, ".", FONT_SIZES.mpg_decimal).x - INTER_SEMI_BOLD_DOT_BEARING * small
      decimal_x = dot_ink_end + MPG_DECIMAL_GAP - INTER_SEMI_BOLD_DIGIT_LSB[decimal] * small
      _draw_text(self._font_semi_bold, decimal, rl.Vector2(decimal_x, decimal_y), FONT_SIZES.mpg_decimal, a, rect)
      pump_h = FONT_SIZES.speed_unit * FUEL_PUMP_SIZE
      icon_pos = rl.Vector2(unit_pos.x, unit_pos.y + INTER_BASELINE * FONT_SIZES.speed_unit - pump_h)
      if self._stopped_mpg_field == 'tripAvgMpg':
        _draw_trip_badge(self._font_bold, "A", icon_pos, pump_h, a)
      else:
        _draw_fuel_pump(icon_pos, pump_h, a)
      _draw_text(self._font_semi_bold, "mpg", rl.Vector2(unit_pos.x + pump_h + 6, unit_pos.y), FONT_SIZES.speed_unit, a, rect)
