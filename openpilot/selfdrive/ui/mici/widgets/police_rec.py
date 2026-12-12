import re
import time

import raylib_nb as rl
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment, TextAlignmentVertical
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.selfdrive.ui.ui_state import ui_state

PARAM_POLL_S = 0.5
REC_RED = rl.Color(226, 44, 44, 255)
IDLE_GRAY = rl.Color(255, 255, 255, 40)


def fit_font_size(text: str, width: float, max_size: int, weight: FontWeight = FontWeight.BOLD) -> int:
  """the largest size up to max_size at which text fits in width. Measured with 0 for every digit, so a countdown keeps its size"""
  template = re.sub(r"\d", "0", text)
  size = max_size
  while size > 12 and measure_text_cached(gui_app.font(weight), template, size).x > width:
    size -= 2
  return size


class PoliceRecPill(Widget):
  """Keeps recording after the engine goes off (policerecd). Tap to arm or disarm; shows the time left once the engine is off"""
  def __init__(self, tappable: bool = True, size: tuple[int, int] = (176, 56)):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, *size))
    self._tappable = tappable
    self.armed = False
    self._stop_at = 0.
    self._read_t = 0.
    if tappable:
      self.set_click_callback(self._toggle)

  def _toggle(self):
    self.armed = not self.armed
    ui_state.params.put_bool("PoliceRecording", self.armed)
    self._read_t = time.monotonic()  # don't read back the old value before it's written

  def _update_state(self):
    t = time.monotonic()
    if t - self._read_t > PARAM_POLL_S:
      self._read_t = t
      self.armed = ui_state.params.get_bool("PoliceRecording")
      self._stop_at = ui_state.params.get("PoliceRecordingStopAt", return_default=True) or 0.

  def _render(self, _):
    if not self.armed and not self._tappable:
      return

    r = self.rect
    rl.draw_rectangle_rounded(r, 1.0, 16, REC_RED if self.armed else IDLE_GRAY)

    # blinking dot while armed
    dot_on = not self.armed or int(rl.get_time() * 2) % 2 == 0
    if dot_on:
      rl.draw_circle(int(r.x + r.height / 2), int(r.y + r.height / 2), r.height * 0.18, rl.WHITE)

    text = "REC"
    left = self._stop_at - time.monotonic() if self.armed and self._stop_at > 0 else None
    if left is not None:
      text = f"{int(max(left, 0) // 60):02d}:{int(max(left, 0) % 60):02d}"
    text_rect = rl.Rectangle(r.x + r.height * 0.75, r.y, r.width - r.height * 0.75 - 12, r.height)
    gui_label(text_rect, text, font_size=fit_font_size(text, text_rect.width, int(r.height * 0.6)), font_weight=FontWeight.BOLD,
              alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.MIDDLE)
