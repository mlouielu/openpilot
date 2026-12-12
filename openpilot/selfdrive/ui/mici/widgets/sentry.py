import datetime
import time

import raylib_nb as rl
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment, TextAlignmentVertical
from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton
from openpilot.selfdrive.ui.ui_state import ui_state

PARAM_POLL_S = 1.
SENTRY_AMBER = rl.Color(255, 170, 0, 255)


class SentryEventsDialog(NavScroller):
  """The newest sentry clips first. The routes play in comma connect or with the clip tool"""
  def __init__(self, events: list[dict]):
    super().__init__()
    cards = []
    for event in reversed(events):
      when = datetime.datetime.fromtimestamp(event.get("time", 0)).strftime("%b %d %H:%M")
      cards.append(GreyBigButton(when, event.get("route", "") or "no route"))
    if not cards:
      cards.append(GreyBigButton("no sentry clips", ""))
    self._scroller.add_widgets(cards)


class SentryPill(Widget):
  """New sentry clips since the list was last opened. Tap to see them"""
  def __init__(self, size: tuple[int, int] = (124, 52)):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, *size))
    self.unseen = 0
    self._read_t = 0.
    self.set_click_callback(self._open)

  def _open(self):
    self.unseen = 0
    ui_state.params.put("SentryUnseen", 0)
    gui_app.push_widget(SentryEventsDialog(ui_state.params.get("SentryEvents") or []))

  def _update_state(self):
    t = time.monotonic()
    if t - self._read_t > PARAM_POLL_S:
      self._read_t = t
      self.unseen = ui_state.params.get("SentryUnseen", return_default=True) or 0
    self.set_visible(self.unseen > 0)

  def _render(self, _):
    r = self.rect
    rl.draw_rectangle_rounded(r, 1.0, 16, SENTRY_AMBER)
    gui_label(r, f"sentry {self.unseen}", font_size=int(r.height * 0.5), font_weight=FontWeight.BOLD, color=rl.BLACK,
              alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.MIDDLE)
