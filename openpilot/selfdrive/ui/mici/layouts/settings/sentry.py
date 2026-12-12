from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.mici.widgets.sentry import SentryEventsDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.sentryd import ARM_DELAYS_S, CLIP_LENGTHS_S, CLIPS_PER_HOUR


def _duration(s: float) -> str:
  return f"{int(s)} s" if s < 120 else f"{int(s // 60)} min"


class SentryLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._sentry_mode = BigParamControl("sentry mode", "SentryMode",
                                        description="Record a clip when someone bumps or rocks the parked car.\n" +
                                                    "Clips start a second or two after the motion, while the cameras start up.")
    self._multi_toggles = [
      BigMultiParamToggle("clip length", "SentryClipLength", [_duration(s) for s in CLIP_LENGTHS_S],
                          description="How long each clip records."),
      BigMultiParamToggle("sensitivity", "SentrySensitivity", ["low", "medium", "high"],
                          description="How small a bump starts a clip.\n" +
                                      "Lower it if wind, rain or passing trucks start clips."),
      BigMultiParamToggle("arming delay", "SentryArmDelay", [_duration(s) for s in ARM_DELAYS_S],
                          description="How long after the engine goes off sentry starts watching, " +
                                      "so getting out and closing the doors doesn't start a clip."),
      BigMultiParamToggle("clips per hour", "SentryClipsPerHour", [str(n) for n in CLIPS_PER_HOUR],
                          description="At most this many clips an hour, so a windy night doesn't drain the battery."),
    ]

    self._clips_btn = BigButton("sentry clips", "")
    self._clips_btn.set_click_callback(self._show_clips)
    clear_btn = BigButton("clear clips", "")
    clear_btn.set_click_callback(self._confirm_clear)

    self._scroller.add_widgets([self._sentry_mode, *self._multi_toggles, self._clips_btn, clear_btn])

  def _show_clips(self):
    ui_state.params.put("SentryUnseen", 0)
    gui_app.push_widget(SentryEventsDialog(ui_state.params.get("SentryEvents") or []))

  def _confirm_clear(self):
    icon = gui_app.texture("icons_mici/settings/device/uninstall.png", 64, 64)
    gui_app.push_widget(BigConfirmationDialog("slide to\nclear", icon, self._clear, red=True))

  def _clear(self):
    # only the list, the routes stay until the deleter needs the space
    ui_state.params.put("SentryEvents", [])
    ui_state.params.put("SentryUnseen", 0)
    self._clips_btn.set_value("0")

  def show_event(self):
    super().show_event()
    self._sentry_mode.set_checked(ui_state.params.get_bool("SentryMode"))
    for toggle in self._multi_toggles:
      toggle.refresh()
    self._clips_btn.set_value(str(len(ui_state.params.get("SentryEvents") or [])))
