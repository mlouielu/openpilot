from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state


class DisplayLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    show_speed = BigParamControl("show vehicle speed", "ShowVehicleSpeed", description="Display the current vehicle speed while driving.")
    accel_bar = BigParamControl("show accel bar", "ShowAccelBar",
                                description="A line under the steering bar while openpilot is engaged.\n" +
                                            "Green when speeding up, red when slowing down, longer is harder.")
    brake_lights = BigParamControl("show brake lights", "ShowBrakeLights",
                                   description="Glow red along the bottom while the brake lights are on, " +
                                               "from your pedal or the car braking by itself.")
    clean_view = BigParamControl("clean view when disengaged", "CleanDisengagedView",
                                 description="Hide the bottom shade and the confidence ball while openpilot isn't engaged.")
    eco_dial = BigParamControl("eco bar", "ShowEcoDial",
                               description="Instant mpg as a bar on the left edge, green while beating your trip A " +
                                           "average (the number and the tick). Mazda only.")
    mazda_debug = BigParamControl("mazda debug overlay", "MazdaDebugOverlay",
                                  description="Show raw Mazda CAN readings under investigation: gear, fuel, " +
                                              "range and radar tracks. For debugging only.")

    self._scroller.add_widgets([
      show_speed,
      accel_bar,
      brake_lights,
      clean_view,
      eco_dial,
      mazda_debug,
    ])

    self._refresh_toggles = (
      ("ShowVehicleSpeed", show_speed),
      ("ShowAccelBar", accel_bar),
      ("ShowBrakeLights", brake_lights),
      ("CleanDisengagedView", clean_view),
      ("ShowEcoDial", eco_dial),
      ("MazdaDebugOverlay", mazda_debug),
    )

  def show_event(self):
    super().show_event()
    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
