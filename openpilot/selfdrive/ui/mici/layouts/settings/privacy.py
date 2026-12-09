from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state


class PrivacyLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    block_cabin_upload = BigParamControl("block cabin upload", "BlockCabinUpload",
                                         description="Never upload cabin camera video in the background, even when it's recorded.")
    block_cabin_request = BigParamControl("block cabin requests", "BlockCabinRequest",
                                          description="Refuse remote requests for cabin camera video, including uploads and clips from comma connect.")

    self._scroller.add_widgets([
      block_cabin_upload,
      block_cabin_request,
    ])

    self._refresh_toggles = (
      ("BlockCabinUpload", block_cabin_upload),
      ("BlockCabinRequest", block_cabin_request),
    )

  def show_event(self):
    super().show_event()
    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
