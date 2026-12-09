from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.ui_state import ui_state


class PrivacyLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._recording_audio = ui_state.params.get_bool("RecordAudio")

    block_cabin_upload = BigParamControl("block cabin upload", "BlockCabinUpload",
                                         description="Never upload cabin camera video in the background, even when it's recorded.")
    block_cabin_request = BigParamControl("block cabin requests", "BlockCabinRequest",
                                          description="Refuse remote requests for cabin camera video, including uploads and clips from comma connect.")
    record_mic_local = BigParamControl("keep mic audio on device", "RecordAudioLocalOnly",
                                       description_icon=gui_app.texture("icons_mici/microphone.png", 64, 64),
                                       toggle_callback=restart_needed_callback,
                                       description="Save recorded mic audio in its own file that's never uploaded.\n" +
                                                   "Dashcam videos in comma connect will have no sound.\n" +
                                                   "Needs \"record & upload mic audio\" on.")
    # only does something while the mic is recorded
    record_mic_local.set_enabled(lambda: self._recording_audio and not ui_state.engaged)

    self._scroller.add_widgets([
      block_cabin_upload,
      block_cabin_request,
      record_mic_local,
    ])

    self._refresh_toggles = (
      ("BlockCabinUpload", block_cabin_upload),
      ("BlockCabinRequest", block_cabin_request),
      ("RecordAudioLocalOnly", record_mic_local),
    )

  def show_event(self):
    super().show_event()
    self._recording_audio = ui_state.params.get_bool("RecordAudio")
    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
