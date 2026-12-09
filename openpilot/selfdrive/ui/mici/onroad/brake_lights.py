import math
import numpy as np
import raylib_nb as rl
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TORQUE_ANGLE_SPAN
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter

BRAKE_RED = rl.Color(255, 0, 21, 255)
GLOW_ALPHA = 0.55
GLOW_HEIGHT = 72
GLOW_THIN_HEIGHT = 6  # joins the corners under the bars, below the accel bar's 8px
BARS_RADIUS = 1200  # torque and accel bar arc radius
BARS_MARGIN = 16  # gap past the end of the bars
GLOW_FEATHER = 64  # eases from thin to full height over this, so the inner edges are round


def _glow_mask(width: int, height: int) -> np.ndarray:
  """U shaped alpha along the bottom: tall in the corners and thin under the torque and accel bars"""
  xs, ys = np.arange(width) + 0.5, np.arange(height) + 0.5
  from_bottom = (height - ys)[:, None]

  bars_half = BARS_RADIUS * math.sin(math.radians(TORQUE_ANGLE_SPAN * width / (gui_app.width - SIDE_PANEL_WIDTH) / 2))
  t = np.clip((np.abs(xs - width / 2) - bars_half - BARS_MARGIN) / GLOW_FEATHER, 0, 1)[None, :]
  glow_height = GLOW_THIN_HEIGHT + (GLOW_HEIGHT - GLOW_THIN_HEIGHT) * t * t * (3 - 2 * t)

  alpha = np.clip(1 - from_bottom / glow_height, 0, 1) ** 2
  return np.ascontiguousarray(np.rint(255 * alpha), dtype=np.uint8)


class BrakeLights(Widget):
  """Red U shaped glow along the bottom while the brake lights are on, from the pedal or the car braking itself"""
  def __init__(self):
    super().__init__()
    self._alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._masks: dict[tuple[int, int], np.ndarray] = {}

  def _update_state(self):
    # the pedal on its own for drives recorded before brakeLights
    if ui_state.received_since_started('brakeLights'):
      brake_on = ui_state.sm['brakeLights'].on
    else:
      brake_on = ui_state.received_since_started('carState') and ui_state.sm['carState'].brakePressed
    self._alpha_filter.update(ui_state.started and ui_state.show_brake_lights and brake_on)

  def _render(self, rect: rl.Rectangle) -> None:
    alpha = self._alpha_filter.x
    if alpha < 1e-2:
      return

    w, h = int(rect.width), int(rect.height)
    if (w, h) not in self._masks:
      self._masks[(w, h)] = _glow_mask(w, h)

    color = rl.Color(BRAKE_RED.r, BRAKE_RED.g, BRAKE_RED.b, round(255 * GLOW_ALPHA * alpha))
    rl.cpu.target_raylib()
    rl.cpu.blit(self._masks[(w, h)], w, h, w, True, rl.Rectangle(0, 0, w, h), rl.Rectangle(rect.x, rect.y, w, h),
                rl.Vector2(0, 0), 0.0, color, True)
