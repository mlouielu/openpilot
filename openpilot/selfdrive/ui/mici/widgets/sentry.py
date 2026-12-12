import datetime
import time

import raylib_nb as rl
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment, TextAlignmentVertical
from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.police_rec import fit_font_size
from openpilot.selfdrive.ui.ui_state import ui_state

PARAM_POLL_S = 1.
SENTRY_AMBER = rl.Color(255, 170, 0, 255)
IDLE_GRAY = rl.Color(255, 255, 255, 40)


class SentryEventsDialog(NavScroller):
  """The newest sentry clips first. The routes play in comma connect or with the clip tool"""
  def __init__(self, events: list[dict]):
    super().__init__()
    cards = []
    for event in reversed(events):
      when = datetime.datetime.fromtimestamp(event.get("time", 0)).strftime("%b %d %H:%M")
      detail = event.get("route", "") or "no route"
      if "peak" in event:
        # the jolt that started it, so a firm bump stands out from wind
        detail += f"\njolt {event['peak']:.2f} m/s2 in {event['window_s']:.1f} s"
      cards.append(GreyBigButton(when, detail))
    if not cards:
      cards.append(GreyBigButton("no sentry clips", ""))
    self._scroller.add_widgets(cards)


class SentryPill(Widget):
  """What sentryd is doing (SentryState), or the new clips since the list was last opened. Tap to see the clips"""
  def __init__(self, size: tuple[int, int] = (140, 52)):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, *size))
    self.unseen = 0
    self.state = "off"
    self._arms_at: float | None = None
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
      sentry_state = ui_state.params.get("SentryState") or {}
      self.state = sentry_state.get("state", "off")
      self._arms_at = sentry_state.get("arms_at")
    self.set_visible(self.unseen > 0 or self.state != "off")

  def _label(self) -> tuple[str, bool]:
    """the text, and whether the pill is filled amber"""
    if self.state == "recording":
      return "sentry rec", True
    if self.unseen > 0:
      return f"sentry {self.unseen}", True
    if self.state == "arming" and self._arms_at is not None:
      left = max(0, int(self._arms_at - time.monotonic()))
      return (f"sentry {left}s" if left < 60 else f"sentry {left // 60}m"), False
    if self.state == "no sensor":
      return "sentry ?", False
    return "sentry", False

  def _render(self, _):
    r = self.rect
    text, filled = self._label()
    font_size = fit_font_size(text, r.width - 20, int(r.height * 0.46))
    if filled:
      rl.draw_rectangle_rounded(r, 1.0, 16, SENTRY_AMBER)
      color = rl.BLACK
    elif self.state == "armed":
      # watching: outlined, so it reads as on but quiet
      rl.draw_rectangle_rounded_lines_ex(r, 1.0, 16, 3, SENTRY_AMBER)
      color = SENTRY_AMBER
    else:
      rl.draw_rectangle_rounded(r, 1.0, 16, IDLE_GRAY)
      color = rl.WHITE
    gui_label(r, text, font_size=font_size, font_weight=FontWeight.BOLD, color=color,
              alignment=TextAlignment.CENTER, alignment_vertical=TextAlignmentVertical.MIDDLE)
