#!/usr/bin/env python3
"""Keep recording after the engine goes off, e.g. when pulled over and asked to turn the car off.

Armed by holding the distance button (gapAdjustCruise) or from the home screen; disarmed the same way,
when the engine comes back on, or ENGINE_OFF_LIMIT_S after it went off. While armed, the manager keeps
camerad, encoderd, loggerd and micd running (process_config.police_recording), so the drive's route just continues.
"""
import time

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params

ButtonType = car.CarState.ButtonEvent.Type

LONG_PRESS_S = 1.5
ENGINE_OFF_LIMIT_S = 60 * 60
PARAM_POLL_S = 0.5


class PoliceRecording:
  def __init__(self, armed: bool = False):
    self.armed = armed
    self.stop_at: float | None = None  # monotonic, set while armed with the engine off
    self.engine_off_while_armed = False  # set on the update the engine goes off while armed
    self._held_since: float | None = None
    self._long_press_done = False
    self._ignition: bool | None = None

  def set_armed(self, armed: bool, t: float, ignition: bool) -> None:
    self.armed = armed
    self.stop_at = t + ENGINE_OFF_LIMIT_S if armed and not ignition else None

  def button(self, pressed: bool, t: float) -> None:
    if not pressed:
      self._held_since = None
    elif self._held_since is None:
      self._held_since = t
      self._long_press_done = False

  def update(self, t: float, ignition: bool) -> bool:
    # fire while still held, so the onroad REC pill answers the press
    if self._held_since is not None and not self._long_press_done and t - self._held_since >= LONG_PRESS_S:
      self._long_press_done = True
      self.set_armed(not self.armed, t, ignition)

    self.engine_off_while_armed = False
    if ignition != self._ignition:
      if not ignition and self.armed:
        self.stop_at = t + ENGINE_OFF_LIMIT_S
        self.engine_off_while_armed = self._ignition is not None
      elif ignition and self.stop_at is not None:
        # driving off after the stop, the normal drive recording takes over
        self.set_armed(False, t, ignition)
    self._ignition = ignition

    if self.stop_at is not None and t >= self.stop_at:
      self.set_armed(False, t, ignition)
    return self.armed


def main():
  params = Params()
  pm = messaging.PubMaster(['userBookmark'])
  sm = messaging.SubMaster(['pandaStates'])
  car_state_sock = messaging.sub_sock('carState', timeout=100)

  rec = PoliceRecording(params.get_bool("PoliceRecording"))
  stop_at_prev = None
  param_read_t = 0.

  while True:
    # every carState, so no gapAdjustCruise press or release is missed
    for msg in messaging.drain_sock(car_state_sock, wait_for_one=True):
      for be in msg.carState.buttonEvents:
        if be.type == ButtonType.gapAdjustCruise:
          rec.button(be.pressed, time.monotonic())
    sm.update(0)

    t = time.monotonic()
    ignition = any(ps.ignitionLine or ps.ignitionCan for ps in sm['pandaStates'])

    # the home screen arms and disarms through the param
    if t - param_read_t > PARAM_POLL_S:
      param_read_t = t
      armed = params.get_bool("PoliceRecording")
      if armed != rec.armed:
        rec.set_armed(armed, t, ignition)

    armed_prev = rec.armed
    armed = rec.update(t, ignition)
    if armed != armed_prev:
      params.put_bool("PoliceRecording", armed)
    if (armed and not armed_prev) or rec.engine_off_while_armed:
      # keeps the deleter off these segments
      pm.send('userBookmark', messaging.new_message('userBookmark'))

    if rec.stop_at != stop_at_prev:
      params.put("PoliceRecordingStopAt", rec.stop_at or 0.)
      stop_at_prev = rec.stop_at


if __name__ == "__main__":
  main()
