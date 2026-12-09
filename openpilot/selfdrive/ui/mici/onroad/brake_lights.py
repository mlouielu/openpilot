import raylib_nb as rl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter

BRAKE_RED = rl.Color(255, 0, 21, 255)
GLOW_HEIGHT = 48
GLOW_ALPHA = 0.55


class BrakeLights(Widget):
  """Red glow along the bottom while the brake lights are on, from the pedal or the car braking itself"""
  def __init__(self):
    super().__init__()
    self._alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def _update_state(self):
    # the pedal on its own for drives recorded before brakeLights
    if ui_state.received_since_started('brakeLights'):
      brake_on = ui_state.sm['brakeLights'].on
    else:
      brake_on = ui_state.received_since_started('carState') and ui_state.sm['carState'].brakePressed
    self._alpha_filter.update(ui_state.started and brake_on)

  def _render(self, rect: rl.Rectangle) -> None:
    alpha = self._alpha_filter.x
    if alpha < 1e-2:
      return

    top = rl.Color(BRAKE_RED.r, BRAKE_RED.g, BRAKE_RED.b, 0)
    bottom = rl.Color(BRAKE_RED.r, BRAKE_RED.g, BRAKE_RED.b, round(255 * GLOW_ALPHA * alpha))
    rl.draw_rectangle_gradient_v(int(rect.x), int(rect.y + rect.height - GLOW_HEIGHT), int(rect.width), GLOW_HEIGHT, top, bottom)
