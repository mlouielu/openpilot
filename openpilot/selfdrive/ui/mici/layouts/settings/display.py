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
    stopped_mpg = BigParamControl("show mpg when stopped", "ShowStoppedMpg",
                                  description="While stopped, the speed shows your trip A average mpg instead of 0.")
    stopped_mpg.set_visible(lambda: ui_state.CP is not None and ui_state.CP.brand == "mazda")
    stock_acc_lead = BigParamControl("show stock ACC lead", "ShowStockAccLead",
                                     description="With the car's own cruise control, a white bar shows on the road ahead " +
                                                 "while it follows a car.")
    stock_acc_lead.set_visible(lambda: ui_state.CP is not None and ui_state.CP.brand == "mazda" and not ui_state.has_longitudinal_control)

    self._scroller.add_widgets([
      show_speed,
      accel_bar,
      brake_lights,
      clean_view,
      stopped_mpg,
      stock_acc_lead,
    ])

    self._refresh_toggles = (
      ("ShowVehicleSpeed", show_speed),
      ("ShowAccelBar", accel_bar),
      ("ShowBrakeLights", brake_lights),
      ("CleanDisengagedView", clean_view),
      ("ShowStoppedMpg", stopped_mpg),
      ("ShowStockAccLead", stock_acc_lead),
    )

  def show_event(self):
    super().show_event()
    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
