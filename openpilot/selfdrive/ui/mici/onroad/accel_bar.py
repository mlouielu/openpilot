import numpy as np
import raylib_nb as rl
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH, blend_colors
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TORQUE_ANGLE_SPAN, arc_bar_pts
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import draw_polygon
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter

# thin arc in the strip under the torque bar, which only grows upwards from 22px above the bottom
ACCEL_LINE_RADIUS = 1200
ACCEL_LINE_OFFSET = 8
ACCEL_LINE_HEIGHT = 8
# m/s^2, coasting wobbles around zero from drag and slopes, so only clear accel or decel shows
ACCEL_DEADZONE = (0.2, 0.4)


class AccelBar(Widget):
  def __init__(self):
    super().__init__()
    self._accel_filter = FirstOrderFilter(0, 0.5, 1 / gui_app.target_fps)
    self._accelerating_filter = FirstOrderFilter(0, 0.3, 1 / gui_app.target_fps)
    self._alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._status = StatusFade(0.1)
    self._hidden = False
    self._torque = 0.0

  def set_hidden(self, hidden: bool):
    self._hidden = hidden

  def set_torque(self, torque: float):
    self._torque = torque

  def _update_state(self):
    if ui_state.has_longitudinal_control:
      accel = ui_state.sm['carControl'].actuators.accel
    elif ui_state.received_since_started('stockAcc') and ui_state.sm['stockAcc'].available:
      accel = ui_state.sm['stockAcc'].accelCmd
    else:
      # stock ACC doesn't share its command, so show the acceleration it produces
      accel = ui_state.sm['carState'].aEgo
    accel = self._accel_filter.update(float(np.clip(np.nan_to_num(accel), ACCEL_MIN, ACCEL_MAX)))
    # only switch color outside the deadzone, so it doesn't flip while fading out
    if abs(accel) > ACCEL_DEADZONE[0]:
      self._accelerating_filter.update(accel > 0)

  def _render(self, rect: rl.Rectangle) -> None:
    # fade out as torque nears its limit so the torque bar has all the attention
    torque_fade = float(np.interp(abs(self._torque), [0.75, 1.0], [1.0, 0.0]))
    alpha = self._alpha_filter.update(not self._hidden and ui_state.show_accel_bar) * (1 - self._status.weight(UIStatus.DISENGAGED)) * torque_fade
    if alpha < 1e-2:
      return

    # nothing while holding speed, fading in with the first bit of accel or decel
    accel = self._accel_filter.x
    alpha *= float(np.interp(abs(accel), ACCEL_DEADZONE, [0.0, 1.0]))
    if alpha < 1e-2:
      return

    # grows out from the center to both sides: length is how hard, color is speeding up or slowing down
    top_angle = -90
    length = accel / ACCEL_MAX if accel > 0 else accel / ACCEL_MIN
    half_span = TORQUE_ANGLE_SPAN * rect.width / (gui_app.width - SIDE_PANEL_WIDTH) / 2 * min(length, 1.0)
    mid_r = ACCEL_LINE_RADIUS + ACCEL_LINE_HEIGHT / 2
    cx = rect.x + rect.width / 2
    cy = rect.y + rect.height + ACCEL_LINE_RADIUS - ACCEL_LINE_OFFSET
    pts = arc_bar_pts(mid_r, ACCEL_LINE_HEIGHT, top_angle - half_span, top_angle + half_span) + np.array([cx, cy], dtype=np.float32)

    color = blend_colors(rl.Color(255, 0, 21, int(255 * 0.9 * alpha)), rl.Color(0, 255, 38, int(255 * 0.9 * alpha)), self._accelerating_filter.x)
    dimmed = rl.Color(255, 255, 255, int(255 * 0.35 * alpha))
    draw_polygon(rect, pts, color=blend_colors(dimmed, color, self._status.weight(UIStatus.ENGAGED)))
