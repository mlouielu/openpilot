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
# each from light braking (or the car braking itself) to the brake pressed hard
GLOW_ALPHA, GLOW_ALPHA_MAX = 0.55, 0.85
GLOW_HEIGHT, GLOW_HEIGHT_MAX = 72, 200  # in the corners
GLOW_THIN_HEIGHT, GLOW_THIN_HEIGHT_MAX = 6, 32  # under the bars; 6 stays below the accel bar's 8px, the HUD draws on top
PRESSURE_FULL = 400.  # brakeLights.pressure (raw, released = 0) for the hard ends
PRESSURE_STEPS = 12  # glow sizes, each mask built once
BARS_RADIUS = 1200  # torque and accel bar arc radius
BARS_MARGIN = 16  # gap past the end of the bars
GLOW_FEATHER = 64  # eases from thin to full height over this, so the inner edges are round


def _glow_mask(width: int, height: int, corner_height: float, thin_height: float) -> np.ndarray:
  """U shaped alpha along the bottom: corner_height tall in the corners and thin_height under the torque and accel bars"""
  xs, ys = np.arange(width) + 0.5, np.arange(height) + 0.5
  from_bottom = (height - ys)[:, None]

  bars_half = BARS_RADIUS * math.sin(math.radians(TORQUE_ANGLE_SPAN * width / (gui_app.width - SIDE_PANEL_WIDTH) / 2))
  t = np.clip((np.abs(xs - width / 2) - bars_half - BARS_MARGIN) / GLOW_FEATHER, 0, 1)[None, :]
  glow_height = thin_height + (corner_height - thin_height) * t * t * (3 - 2 * t)

  alpha = np.clip(1 - from_bottom / glow_height, 0, 1) ** 2
  return np.ascontiguousarray(np.rint(255 * alpha), dtype=np.uint8)


class BrakeLights(Widget):
  """Red U shaped glow along the bottom while the brake lights are on, from the pedal or the car braking itself.
  It grows taller and brighter the harder the brake pedal is pressed"""
  def __init__(self):
    super().__init__()
    self._alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._pressure_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._masks: dict[tuple[int, int, int], np.ndarray] = {}

  def _update_state(self):
    # the pedal on its own for drives recorded before brakeLights
    pressure = 0.
    if ui_state.received_since_started('brakeLights'):
      brake_on = ui_state.sm['brakeLights'].on
      pressure = ui_state.sm['brakeLights'].pressure
    else:
      brake_on = ui_state.received_since_started('carState') and ui_state.sm['carState'].brakePressed
    self._alpha_filter.update(ui_state.started and ui_state.show_brake_lights and brake_on)
    self._pressure_filter.update(pressure if brake_on else 0.)

  def _render(self, rect: rl.Rectangle) -> None:
    alpha = self._alpha_filter.x
    if alpha < 1e-2:
      return

    w, h = int(rect.width), int(rect.height)
    hard = float(np.clip(self._pressure_filter.x / PRESSURE_FULL, 0, 1))
    step = round(hard * PRESSURE_STEPS)
    key = (w, h, step)
    if key not in self._masks:
      s = step / PRESSURE_STEPS
      self._masks[key] = _glow_mask(w, h, GLOW_HEIGHT + (GLOW_HEIGHT_MAX - GLOW_HEIGHT) * s,
                                    GLOW_THIN_HEIGHT + (GLOW_THIN_HEIGHT_MAX - GLOW_THIN_HEIGHT) * s)

    glow_alpha = GLOW_ALPHA + (GLOW_ALPHA_MAX - GLOW_ALPHA) * hard
    color = rl.Color(BRAKE_RED.r, BRAKE_RED.g, BRAKE_RED.b, round(255 * glow_alpha * alpha))
    rl.cpu.target_raylib()
    rl.cpu.blit(self._masks[key], w, h, w, True, rl.Rectangle(0, 0, w, h), rl.Rectangle(rect.x, rect.y, w, h),
                rl.Vector2(0, 0), 0.0, color, True)
